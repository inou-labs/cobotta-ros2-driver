#include "cobotta_controllers/cobotta_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <type_traits>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/version.h"

namespace cobotta_controllers
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using cobotta_msgs::msg::HandResult;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kLargestSeq = 9007199254740991.0;

template<typename Interface>
bool put(Interface & interface, double value)
{
  if constexpr (std::is_same_v<decltype(interface.set_value(value)), bool>) {
    return interface.set_value(value);
  } else {
    interface.set_value(value);
    return true;
  }
}

enum Command : std::size_t
{
  kHoldRequest, kResumeRequest, kResumeStart1,  // .. kResumeStart1 + 5
  kSeq = kResumeStart1 + 6, kKind, kWidth, kSpeed, kForce, kStopSeq,
};
enum State : std::size_t
{
  kHeld, kArmFaulted, kHoldDone, kDone, kResult, kResultWidth, kStopDone, kStopResult, kWidthMm, kMoving,
  kStatus, kHandFaulted, kReadingSeq, kStopWidth,
};

double usable(double v)
{
  return std::isfinite(v) && v >= 0.0 && v <= kLargestSeq && std::floor(v) == v ? v : 0.0;
}
}  // namespace

std::string meaning_of(std::uint8_t code)
{
  switch (code) {
    case HandResult::NONE: return "none";
    case HandResult::DONE: return "done";
    case HandResult::BUSY: return "another hand request was running; this one was not started";
    case HandResult::INVALID: return "invalid: an unknown kind, a value outside the limits, or under 1 % / 1 N";
    case HandResult::ARM_NOT_HELD: return "the arm is not held (it is in slave mode, or entering it)";
    case HandResult::NOT_READY: return "the hand is not known to be still, or is blocked";
    case HandResult::GRIP_NOT_ALLOWED: return "the pendant's grip speed is not in the settings, or is above the speed limit";
    case HandResult::REFUSED: return "the controller refused it";
    case HandResult::BLOCKED: return "the hand came to rest short of the width: blocked until a person looks and the driver is started again";
    case HandResult::GRIPPED: return "came to rest before closing to the end (an observation: whether it holds the right thing is not said)";
    case HandResult::EMPTY: return "closed to the end: nothing is held";
    case HandResult::NO_ANSWER: return "an answer was lost: the driver stopped; a person power-cycles the controller and starts it again";
    case HandResult::TIMED_OUT: return "not still in time: blocked until a person looks";
    case HandResult::STOPPED: return "a stop came during it; it is at rest where it stopped";
    case HandResult::CANCELLED: return "not finished: the hand was deactivated, a stop came before it started (it was not started), or a hold cancelled a resume";
    case HandResult::NOT_ANSWERED_BY_HARDWARE: return "the hardware did not answer in time (or this controller is not active); whether it ran is unknown";
  }
  return "unknown code " + std::to_string(code);
}

CallbackReturn CobottaController::on_init()
{
  try {
    auto_declare<std::string>("arm", "arm");
    auto_declare<std::string>("hand", "hand");
    auto_declare<double>("answer_timeout_s", 0.0);
    auto_declare<double>("hold_timeout_s", 0.0);
    auto_declare<double>("state_rate_hz", 0.0);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration CobottaController::command_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  c.names = {arm_ + "/hold_request", arm_ + "/resume_request"};
  for (int i = 1; i <= 6; ++i) {c.names.push_back(arm_ + "/resume_start_" + std::to_string(i));}
  for (const char * n : {"request_seq", "request_kind", "request_width_mm", "request_speed_mm_s",
      "request_force_n", "stop_seq"})
  {
    c.names.push_back(hand_ + "/" + n);
  }
  return c;
}

InterfaceConfiguration CobottaController::state_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  c.names = {arm_ + "/held", arm_ + "/faulted", arm_ + "/hold_done"};
  for (const char * n : {"request_done", "request_result", "request_width_mm", "stop_done",
      "stop_result", "width_mm", "moving", "status", "faulted", "reading_seq", "stop_width_mm"})
  {
    c.names.push_back(hand_ + "/" + n);
  }
  return c;
}

CallbackReturn CobottaController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  const std::string name = node->get_name();
  const std::string suffix = "_controller";
  if (name.size() <= suffix.size() ||
    name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0)
  {
    RCLCPP_ERROR(
      node->get_logger(), "Refusing the name '%s': it must end in '_controller', the names "
      "SROS2 closes to all but the supervisor", name.c_str());
    return CallbackReturn::ERROR;
  }
  arm_ = node->get_parameter("arm").as_string();
  hand_ = node->get_parameter("hand").as_string();
  const double answer_s = node->get_parameter("answer_timeout_s").as_double();
  const double hold_s = node->get_parameter("hold_timeout_s").as_double();
  const double rate_hz = node->get_parameter("state_rate_hz").as_double();
  if (arm_.empty() || hand_.empty() || !(answer_s > 0.0 && answer_s <= 120.0) ||
    !(hold_s > 0.0 && hold_s <= 60.0) || !(rate_hz > 0.0 && rate_hz <= 100.0))
  {
    RCLCPP_ERROR(
      node->get_logger(), "answer_timeout_s (0, 120] (longer than the hand's "
      "hand_motion_timeout_ms), hold_timeout_s (0, 60] and state_rate_hz (0, 100] are required "
      "and have no default");
    return CallbackReturn::ERROR;
  }
  answer_timeout_ = std::chrono::milliseconds(static_cast<int>(answer_s * 1000.0));
  hold_timeout_ = std::chrono::milliseconds(static_cast<int>(hold_s * 1000.0));
  publish_period_s_ = 1.0 / rate_hz;

#if RCLCPP_VERSION_MAJOR >= 28
  const auto qos = rclcpp::ServicesQoS();
#else
  const auto qos = rmw_qos_profile_services_default;
#endif
  using namespace cobotta_msgs::srv;  // NOLINT
  services_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  move_ = node->create_service<HandMove>(
    "~/hand/move", [this](const std::shared_ptr<HandMove::Request> rq,
    std::shared_ptr<HandMove::Response> rs) {
      rs->result = ask_hand(1, rq->width_mm, rq->speed_mm_s);
    }, qos, services_group_);
  grip_ = node->create_service<HandGrip>(
    "~/hand/grip", [this](const std::shared_ptr<HandGrip::Request> rq,
    std::shared_ptr<HandGrip::Response> rs) {
      rs->result = ask_hand(2, rq->force_n, 0.0);
    }, qos, services_group_);
  stop_ = node->create_service<HandStop>(
    "~/hand/stop", [this](const std::shared_ptr<HandStop::Request>,
    std::shared_ptr<HandStop::Response> rs) {
      rs->result = ask_stop();
    }, qos, services_group_);
  hold_ = node->create_service<ArmHold>(
    "~/arm/hold", [this](const std::shared_ptr<ArmHold::Request>,
    std::shared_ptr<ArmHold::Response> rs) {
      rs->held = ask_arm(1, {}, &rs->message);
    }, qos, services_group_);
  resume_ = node->create_service<ArmResume>(
    "~/arm/resume", [this](const std::shared_ptr<ArmResume::Request> rq,
    std::shared_ptr<ArmResume::Response> rs) {
      std::array<double, 6> start{};
      std::copy(rq->start_rad.begin(), rq->start_rad.end(), start.begin());
      rs->written = ask_arm(2, start, &rs->message);
    }, qos, services_group_);

  state_publisher_ = node->create_publisher<cobotta_msgs::msg::HandState>(
    "~/hand/state", rclcpp::SystemDefaultsQoS());
  state_rt_ = std::make_unique<realtime_tools::RealtimePublisher<cobotta_msgs::msg::HandState>>(
    state_publisher_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaController::on_activate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Counters continue from what the hardware holds: an old number is never sent as new.
  next_seq_ = std::max(usable(state(kDone)), usable(command_interfaces_[kSeq].get_value())) + 1.0;
  next_stop_ =
    std::max(usable(state(kStopDone)), usable(command_interfaces_[kStopSeq].get_value())) + 1.0;
  next_hold_ = usable(command_interfaces_[kHoldRequest].get_value()) + 1.0;
  next_resume_ = usable(command_interfaces_[kResumeRequest].get_value()) + 1.0;
  hand_slot_ = Slot{};
  stop_slot_ = Slot{};
  hold_slot_ = Slot{};
  resume_slot_ = Slot{};
  ++activation_;
  published_once_ = false;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaController::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (Slot * s : {&hand_slot_, &stop_slot_, &hold_slot_, &resume_slot_}) {
      if (s->taken && !s->answered) {
        s->answered = true;
        s->result.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
        s->result.width_mm = kNan;
      }
    }
  }
  answered_.notify_all();
  return CallbackReturn::SUCCESS;
}

double CobottaController::state(std::size_t index) const
{
  return state_interfaces_[index].get_value();
}

bool CobottaController::wait(
  Slot & slot, std::uint64_t activation, std::chrono::milliseconds timeout,
  std::unique_lock<std::mutex> & lock, HandResult * result, bool keep_until_answered)
{
  auto mine = [&] {return slot.taken && slot.activation == activation;};
  answered_.wait_for(lock, timeout, [&] {return !mine() || slot.answered;});
  const bool answered = mine() && slot.answered;
  if (answered && result) {*result = slot.result;}
  if (mine()) {
    if (!answered && keep_until_answered && slot.written) {
      slot.abandoned = true;
    } else {
      slot = Slot{};
    }
  }
  return answered;
}

HandResult CobottaController::ask_hand(int kind, double a, double b)
{
  HandResult out;
  out.width_mm = kNan;
  std::unique_lock<std::mutex> lock(mutex_);
  if (!active_) {
    out.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
  } else if (hand_slot_.taken) {
    out.code = HandResult::BUSY;
  } else if (next_seq_ > kLargestSeq) {
    out.code = HandResult::INVALID;
  } else {
    hand_slot_ = Slot{};
    hand_slot_.taken = true;
    hand_slot_.activation = activation_;
    hand_slot_.seq = next_seq_;
    next_seq_ += 1.0;
    hand_slot_.kind = kind;
    hand_slot_.a = a;
    hand_slot_.b = b;
    const double seq = hand_slot_.seq;
    if (!wait(hand_slot_, activation_, answer_timeout_, lock, &out, true)) {
      out.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
      out.width_mm = kNan;
    }
    RCLCPP_INFO(get_node()->get_logger(), "Hand request %.0f (kind %d): %s", seq, kind,
      meaning_of(out.code).c_str());
  }
  out.meaning = meaning_of(out.code);
  return out;
}

HandResult CobottaController::ask_stop()
{
  HandResult out;
  out.width_mm = kNan;
  std::unique_lock<std::mutex> lock(mutex_);
  if (!active_) {
    out.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
  } else if (stop_slot_.taken) {
    // A stop already on its way: this one is not sent again.
    out.code = HandResult::BUSY;
  } else {
    stop_slot_ = Slot{};
    stop_slot_.taken = true;
    stop_slot_.activation = activation_;
    stop_slot_.seq = next_stop_;
    next_stop_ += 1.0;
    if (!wait(stop_slot_, activation_, answer_timeout_, lock, &out, true)) {
      out.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
      out.width_mm = kNan;
    }
  }
  out.meaning = meaning_of(out.code);
  return out;
}

bool CobottaController::ask_arm(
  int kind, const std::array<double, 6> & start_rad, std::string * why)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (!active_) {
    *why = "this controller is not active";
    return false;
  }
  Slot & slot = kind == 1 ? hold_slot_ : resume_slot_;
  if (slot.taken) {
    *why = kind == 1 ? "another hold is on its way" : "another resume is on its way";
    return false;
  }
  if (kind == 2 && hold_slot_.taken) {
    *why = "a hold is on its way";
    return false;
  }
  if (kind == 2) {
    for (double v : start_rad) {
      if (!std::isfinite(v)) {
        *why = "the start is not finite";
        return false;
      }
    }
  }
  slot = Slot{};
  slot.taken = true;
  slot.activation = activation_;
  slot.kind = kind;
  slot.start_rad = start_rad;
  if (kind == 1) {
    slot.seq = next_hold_;
    next_hold_ += 1.0;
  } else {
    slot.seq = next_resume_;
    next_resume_ += 1.0;
  }
  HandResult result;
  const bool answered = wait(slot, activation_, kind == 1 ? hold_timeout_ : answer_timeout_,
      lock, &result, false);
  // Answered by a deactivation is not done.
  if (!answered || result.code != HandResult::DONE) {
    *why = kind == 1 ? "the arm did not say it is held in time" :
      answered && result.code == HandResult::CANCELLED ? "cancelled by a hold" :
      "not written in time";
    return false;
  }
  *why = kind == 1 ? "held" : "written (the arm enters only when a trajectory from this start comes)";
  return true;
}

controller_interface::return_type CobottaController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  bool notify = false;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (lock.owns_lock()) {
    // The hand request.
    if (hand_slot_.taken && !hand_slot_.answered) {
      if (!hand_slot_.written) {
        const bool move = hand_slot_.kind == 1;
        if (put(command_interfaces_[kKind], hand_slot_.kind) &&
          put(command_interfaces_[kWidth], move ? hand_slot_.a : kNan) &&
          put(command_interfaces_[kSpeed], move ? hand_slot_.b : kNan) &&
          put(command_interfaces_[kForce], move ? kNan : hand_slot_.a) &&
          put(command_interfaces_[kSeq], hand_slot_.seq))
        {
          hand_slot_.written = true;
        }
      } else if (state(kDone) == hand_slot_.seq) {
        const double code = state(kResult);
        hand_slot_.result.code = std::isfinite(code) && code >= 0 && code < 100 ?
          static_cast<std::uint8_t>(code) : HandResult::NOT_ANSWERED_BY_HARDWARE;
        hand_slot_.result.width_mm = state(kResultWidth);
        hand_slot_.answered = true;
        notify = true;
        if (hand_slot_.abandoned) {hand_slot_ = Slot{};}
      }
    }
    // The stop.
    if (stop_slot_.taken && !stop_slot_.answered) {
      if (!stop_slot_.written) {
        stop_slot_.written = put(command_interfaces_[kStopSeq], stop_slot_.seq);
      } else if (state(kStopDone) == stop_slot_.seq) {
        const double code = state(kStopResult);
        stop_slot_.result.code = std::isfinite(code) && code >= 0 && code < 100 ?
          static_cast<std::uint8_t>(code) : HandResult::NOT_ANSWERED_BY_HARDWARE;
        stop_slot_.result.width_mm = state(kStopWidth);  // the stop's own (NaN if not still)
        stop_slot_.answered = true;
        notify = true;
        if (stop_slot_.abandoned) {stop_slot_ = Slot{};}
      }
    }
    // The arm's hold: before the resume, and a resume not yet written is cancelled by it.
    if (hold_slot_.taken && !hold_slot_.answered) {
      if (!hold_slot_.written) {
        hold_slot_.written = put(command_interfaces_[kHoldRequest], hold_slot_.seq);
        if (resume_slot_.taken && !resume_slot_.written && !resume_slot_.answered) {
          resume_slot_.answered = true;
          resume_slot_.result.code = HandResult::CANCELLED;
          notify = true;
        }
      } else if (state(kHoldDone) == hold_slot_.seq && state(kHeld) == 1.0 &&
        state(kArmFaulted) == 0.0)
      {
        hold_slot_.answered = true;
        hold_slot_.result.code = HandResult::DONE;
        notify = true;
      }
    }
    // The resume: the start first (the driver reads it when it sees the new resume_request); it
    // is answered by being written.
    if (resume_slot_.taken && !resume_slot_.answered && !resume_slot_.written) {
      bool ok = true;
      for (std::size_t i = 0; i < 6; ++i) {
        ok = ok && put(command_interfaces_[kResumeStart1 + i], resume_slot_.start_rad[i]);
      }
      ok = ok && put(command_interfaces_[kResumeRequest], resume_slot_.seq);
      if (ok) {
        resume_slot_.written = true;
        resume_slot_.answered = true;
        resume_slot_.result.code = HandResult::DONE;
        notify = true;
      }
    }
    lock.unlock();
  }
  if (notify) {answered_.notify_all();}

  if (!published_once_ || time < last_published_ ||
    (time - last_published_).seconds() >= publish_period_s_)
  {
    if (state_rt_ && state_rt_->trylock()) {
      auto & m = state_rt_->msg_;
      m.stamp = time;
      m.reading_seq = static_cast<std::uint64_t>(usable(state(kReadingSeq)));
      m.width_mm = state(kWidthMm);
      m.moving = state(kMoving) != 0.0;
      const double status = state(kStatus);
      m.status = std::isfinite(status) && status >= 0 && status <= 2 ?
        static_cast<std::uint8_t>(status) : cobotta_msgs::msg::HandState::UNKNOWN;
      m.faulted = state(kHandFaulted) != 0.0 || state(kArmFaulted) != 0.0;
      m.arm_held = state(kHeld) == 1.0;
      state_rt_->unlockAndPublish();
      last_published_ = time;
      published_once_ = true;
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace cobotta_controllers

PLUGINLIB_EXPORT_CLASS(cobotta_controllers::CobottaController, controller_interface::ControllerInterface)
