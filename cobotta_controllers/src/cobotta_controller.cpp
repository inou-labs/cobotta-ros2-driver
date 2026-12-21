#include "cobotta_controllers/cobotta_controller.hpp"

#include <algorithm>
#include <thread>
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
  kHeld, kArmFaulted, kHoldDone, kStillHeld, kDone, kResult, kResultWidth, kStopDone, kStopResult, kWidthMm, kMoving,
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
    case HandResult::BLOCKED: return "the hand came to rest short of the width, or closed during a move (a move only opens) and was stopped: blocked until a person looks and the driver is started again";
    case HandResult::GRIPPED: return "came to rest before closing to the end (an observation: whether it holds the right thing is not said)";
    case HandResult::EMPTY: return "closed to the end: nothing is held";
    case HandResult::NO_ANSWER: return "an answer was lost: the driver stopped; a person power-cycles the controller and starts it again";
    case HandResult::TIMED_OUT: return "not still in time: blocked until a person looks";
    case HandResult::STOPPED: return "a stop came during it; it is at rest where it stopped";
    case HandResult::WOULD_CLOSE: return "not sent: narrower than the width read right before sending (a move takes no force ceiling, so it only opens; close with a grip)";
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
  c.names = {arm_ + "/held", arm_ + "/faulted", arm_ + "/hold_done", arm_ + "/still_held"};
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
  // Deferred responses: a callback takes the request and returns at once; the responder thread
  // answers it later. No executor thread is held while a hand moves, so a stop is always taken.
  services_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  move_ = node->create_service<HandMove>(
    "~/hand/move", [this](std::shared_ptr<rmw_request_id_t> h,
    const std::shared_ptr<HandMove::Request> rq) {
      take(Which::kMove, h, rq->width_mm, rq->speed_mm_s, {});
    }, qos, services_group_);
  grip_ = node->create_service<HandGrip>(
    "~/hand/grip", [this](std::shared_ptr<rmw_request_id_t> h,
    const std::shared_ptr<HandGrip::Request> rq) {
      take(Which::kGrip, h, rq->force_n, 0.0, {});
    }, qos, services_group_);
  stop_ = node->create_service<HandStop>(
    "~/hand/stop", [this](std::shared_ptr<rmw_request_id_t> h,
    const std::shared_ptr<HandStop::Request>) {
      take(Which::kStop, h, 0.0, 0.0, {});
    }, qos, services_group_);
  hold_ = node->create_service<ArmHold>(
    "~/arm/hold", [this](std::shared_ptr<rmw_request_id_t> h,
    const std::shared_ptr<ArmHold::Request>) {
      take(Which::kHold, h, 0.0, 0.0, {});
    }, qos, services_group_);
  resume_ = node->create_service<ArmResume>(
    "~/arm/resume", [this](std::shared_ptr<rmw_request_id_t> h,
    const std::shared_ptr<ArmResume::Request> rq) {
      std::array<double, 6> start{};
      std::copy(rq->start_rad.begin(), rq->start_rad.end(), start.begin());
      take(Which::kResume, h, 0.0, 0.0, start);
    }, qos, services_group_);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    responder_running_ = true;
  }
  responder_ = std::thread([this] {respond_loop();});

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
  // Slots whose answer is still to be sent are left to the responder.
  for (Slot * slot : {&hand_slot_, &stop_slot_, &hold_slot_, &resume_slot_}) {
    const bool kept = (slot == &stop_slot_ || slot == &hold_slot_) && slot->taken &&
      !slot->written;
    if (!slot->header && !kept) {*slot = Slot{};}
  }
  // A kept stop or hold (taken while active, not written before the deactivation) goes out with
  // a number new to the hardware.
  if (stop_slot_.taken && !stop_slot_.written) {
    stop_slot_.seq = next_stop_;
    next_stop_ += 1.0;
  }
  if (hold_slot_.taken && !hold_slot_.written) {
    hold_slot_.seq = next_hold_;
    next_hold_ += 1.0;
  }
  // A hand request or stop written before and not answered by the hardware is still running
  // there: tracked as abandoned, so no new move or grip goes out until it ends.
  auto outstanding = [&](Slot & slot, std::size_t command, std::size_t done) {
      const double written = usable(command_interfaces_[command].get_value());
      if (!slot.taken && written > usable(state(done))) {
        slot.taken = slot.written = slot.abandoned = true;
        slot.seq = written;
      }
    };
  outstanding(hand_slot_, kSeq, kDone);
  hand_in_hardware_ = usable(command_interfaces_[kSeq].get_value()) > usable(state(kDone));
  stop_in_hardware_ =
    usable(command_interfaces_[kStopSeq].get_value()) > usable(state(kStopDone));
  outstanding(stop_slot_, kStopSeq, kStopDone);
  ++activation_;
  published_once_ = false;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaController::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  bool handed_over = true;  // every stop and hold that had to be written was written
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // A stop or hold not written yet is written now (the arm's trajectory controller runs on
    // without this one); its caller is answered "not answered by the hardware".
    if (stop_slot_.taken && !stop_slot_.written && !stop_in_hardware_) {
      stop_slot_.written = put(command_interfaces_[kStopSeq], stop_slot_.seq);
      handed_over = handed_over && stop_slot_.written;
    }
    if (hold_slot_.taken && !hold_slot_.written) {
      hold_slot_.written = put(command_interfaces_[kHoldRequest], hold_slot_.seq);
      handed_over = handed_over && hold_slot_.written;
    }
    // A hand request still running in the hardware is told to stop before the interfaces are
    // let go (nobody could stop it through this controller afterwards).
    const bool running =
      usable(command_interfaces_[kSeq].get_value()) > usable(state(kDone)) ||
      (hand_slot_.taken && hand_slot_.written && !hand_slot_.answered);
    if (running && !stop_in_hardware_ && !(stop_slot_.taken && stop_slot_.written)) {
      const double stop = std::max(next_stop_,
          usable(command_interfaces_[kStopSeq].get_value()) + 1.0);
      if (put(command_interfaces_[kStopSeq], stop)) {
        next_stop_ = stop + 1.0;
        RCLCPP_WARN(get_node()->get_logger(), "Deactivated during a hand request: stop %.0f sent",
          stop);
      } else {
        handed_over = false;
      }
    }
    for (Slot * s : {&hand_slot_, &stop_slot_, &hold_slot_, &resume_slot_}) {
      if (!s->taken || s->answered) {continue;}
      if ((s == &stop_slot_ || s == &hold_slot_) && !s->written) {
        // Still wanted: the caller is answered now (deadline passed), the request is kept and
        // written once active again (respond_loop keeps it).
        s->deadline = std::chrono::steady_clock::now();
        continue;
      }
      s->answered = true;
      s->result.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
      s->result.width_mm = kNan;
    }
  }
  answered_.notify_all();
  if (!handed_over) {
    // Not a clean deactivation: a stop or hold that had to go out did not.
    RCLCPP_ERROR(get_node()->get_logger(), "A stop or hold could not be written on deactivating");
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

double CobottaController::state(std::size_t index) const
{
  return state_interfaces_[index].get_value();
}

CobottaController::~CobottaController()
{
  end_responder();
}

CallbackReturn CobottaController::on_cleanup(const rclcpp_lifecycle::State &)
{
  end_responder();
  // Whoever still waits is answered now (not by services made by a later configure), and the
  // slots start empty.
  struct Left
  {
    Which which;
    std::shared_ptr<rmw_request_id_t> header;
  };
  std::vector<Left> left;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (Slot * slot : {&hand_slot_, &stop_slot_, &hold_slot_, &resume_slot_}) {
      if (slot->header) {left.push_back({slot->which, slot->header});}
      *slot = Slot{};
    }
  }
  HandResult none;
  none.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
  none.width_mm = kNan;
  for (const auto & l : left) {
    try {
      send(l.which, l.header, none, "cleaned up");
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_node()->get_logger(), "Could not answer a service call: %s", e.what());
    }
  }
  return CallbackReturn::SUCCESS;
}

void CobottaController::end_responder()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    responder_running_ = false;
  }
  answered_.notify_all();
  if (responder_.joinable()) {responder_.join();}
}

CobottaController::Slot & CobottaController::slot_of(Which which)
{
  switch (which) {
    case Which::kMove:
    case Which::kGrip: return hand_slot_;
    case Which::kStop: return stop_slot_;
    case Which::kHold: return hold_slot_;
    case Which::kResume: break;
  }
  return resume_slot_;
}

void CobottaController::take(
  Which which, std::shared_ptr<rmw_request_id_t> header, double a, double b,
  const std::array<double, 6> & start_rad)
{
  HandResult refused;
  refused.width_mm = kNan;
  std::string why;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    Slot & slot = slot_of(which);
    if (!active_) {
      refused.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
      why = "this controller is not active";
    } else if (slot.taken) {
      // One at a time (a stop already on its way is not sent twice; a request the service gave
      // up on is still running in the hardware).
      refused.code = HandResult::BUSY;
      why = "another one is on its way";
    } else if (which == Which::kStop && stop_in_hardware_) {
      refused.code = HandResult::BUSY;
      why = "a stop is on its way";
    } else if ((which == Which::kMove || which == Which::kGrip) &&
      (stop_slot_.taken || stop_in_hardware_))
    {
      refused.code = HandResult::BUSY;
      why = "a stop is on its way";
    } else if ((which == Which::kMove || which == Which::kGrip) && hand_in_hardware_) {
      // A request written before (by an earlier activation, say) is still running there.
      refused.code = HandResult::BUSY;
      why = "the hardware has not answered the previous request yet";
    } else if (which == Which::kResume && hold_slot_.taken) {
      refused.code = HandResult::BUSY;
      why = "a hold is on its way";
    } else if (which == Which::kResume &&
      std::any_of(start_rad.begin(), start_rad.end(), [](double v) {return !std::isfinite(v);}))
    {
      refused.code = HandResult::INVALID;
      why = "the start is not finite";
    } else {
      double & next = which == Which::kStop ? next_stop_ : which == Which::kHold ? next_hold_ :
        which == Which::kResume ? next_resume_ : next_seq_;
      if (next > kLargestSeq) {
        refused.code = HandResult::INVALID;
        why = "request numbers are used up; recreate the hardware and this controller";
      } else {
        slot = Slot{};
        slot.taken = true;
        slot.which = which;
        slot.header = header;
        slot.seq = next;
        next += 1.0;
        slot.kind = which == Which::kGrip ? 2 : 1;
        slot.a = a;
        slot.b = b;
        slot.start_rad = start_rad;
        slot.deadline = std::chrono::steady_clock::now() +
          (which == Which::kHold ? hold_timeout_ : answer_timeout_);
        return;
      }
    }
  }
  send(which, header, refused, why);
}

void CobottaController::send(
  Which which, const std::shared_ptr<rmw_request_id_t> & header, HandResult result,
  const std::string & why)
{
  using namespace cobotta_msgs::srv;  // NOLINT
  result.meaning = meaning_of(result.code);
  switch (which) {
    case Which::kMove: {
        HandMove::Response r;
        r.result = result;
        move_->send_response(*header, r);
        break;
      }
    case Which::kGrip: {
        HandGrip::Response r;
        r.result = result;
        grip_->send_response(*header, r);
        break;
      }
    case Which::kStop: {
        HandStop::Response r;
        r.result = result;
        stop_->send_response(*header, r);
        break;
      }
    case Which::kHold: {
        ArmHold::Response r;
        r.held = result.code == HandResult::DONE;
        r.message = r.held ? "held" : why.empty() ? "the arm did not say it is held in time" : why;
        hold_->send_response(*header, r);
        break;
      }
    case Which::kResume: {
        ArmResume::Response r;
        r.written = result.code == HandResult::DONE;
        r.message = r.written ?
          "written (the arm enters only when a trajectory from this start comes)" :
          !why.empty() ? why :
          result.code == HandResult::CANCELLED ? "cancelled by a hold" : "not written in time";
        resume_->send_response(*header, r);
        break;
      }
  }
  if (which == Which::kMove || which == Which::kGrip) {
    RCLCPP_INFO(get_node()->get_logger(), "Hand request (%s): %s",
      which == Which::kMove ? "move" : "grip", result.meaning.c_str());
  }
}

void CobottaController::respond_loop()
{
  struct Answer
  {
    Which which;
    std::shared_ptr<rmw_request_id_t> header;
    HandResult result;
  };
  std::unique_lock<std::mutex> lock(mutex_);
  while (responder_running_) {
    answered_.wait_for(lock, std::chrono::milliseconds(10));
    std::vector<Answer> answers;
    const auto now = std::chrono::steady_clock::now();
    for (Slot * slot : {&hand_slot_, &stop_slot_, &hold_slot_, &resume_slot_}) {
      if (!slot->taken || !slot->header) {continue;}
      if (slot->answered) {
        answers.push_back({slot->which, slot->header, slot->result});
        *slot = Slot{};
      } else if (now >= slot->deadline) {
        HandResult late;
        late.code = HandResult::NOT_ANSWERED_BY_HARDWARE;
        late.width_mm = kNan;
        answers.push_back({slot->which, slot->header, late});
        // Kept (abandoned) and carried on: a stop or a hold, written or not (it is still wanted
        // when the loop comes back), and a move or grip already written (still running in the
        // hardware). A move or grip not yet written is not started late; a resume neither.
        // (A hold already written needs nothing more: the driver acts on it.)
        const bool keep = slot == &stop_slot_ || (slot == &hold_slot_ && !slot->written) ||
          (slot == &hand_slot_ && slot->written);
        if (keep) {
          slot->abandoned = true;
          slot->header.reset();
        } else {
          *slot = Slot{};
        }
      }
    }
    if (answers.empty()) {continue;}
    lock.unlock();
    for (const auto & answer : answers) {
      try {
        send(answer.which, answer.header, answer.result, "");
      } catch (const std::exception & e) {
        // The caller is not answered; nothing is sent to the hardware again for it.
        RCLCPP_ERROR(get_node()->get_logger(), "Could not answer a service call: %s", e.what());
      }
    }
    lock.lock();
  }
}

controller_interface::return_type CobottaController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  bool notify = false;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (lock.owns_lock()) {
    // The hand request.
    // Followed apart from the slots (which a service answer may clear): a hand request the
    // hardware has not answered yet.
    hand_in_hardware_ = usable(command_interfaces_[kSeq].get_value()) > usable(state(kDone));
    stop_in_hardware_ =
      usable(command_interfaces_[kStopSeq].get_value()) > usable(state(kStopDone));
    // Past its deadline and not written: never written late (the responder answers it).
    const auto now = std::chrono::steady_clock::now();
    auto late = [&](const Slot & slot) {return !slot.written && now >= slot.deadline;};
    if (hand_slot_.taken && !hand_slot_.answered && !late(hand_slot_)) {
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
        if (hold_slot_.written && hold_slot_.abandoned) {
          // Nobody waits for its answer any more: written is all it still needed.
          hold_slot_ = Slot{};
        }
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
    if (resume_slot_.taken && !resume_slot_.answered && !resume_slot_.written &&
      !late(resume_slot_))
    {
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
      // What the hand goes by: held and read still (arm/held alone is 1 right after leaving).
      m.arm_held = state(kStillHeld) == 1.0;
      state_rt_->unlockAndPublish();
      last_published_ = time;
      published_once_ = true;
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace cobotta_controllers

PLUGINLIB_EXPORT_CLASS(cobotta_controllers::CobottaController, controller_interface::ControllerInterface)
