#include "cobotta_driver/cobotta_hand.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

#include "pluginlib/class_list_macros.hpp"

namespace cobotta_driver
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr const char * kGpio = "hand";
constexpr int kMove = 1;
constexpr int kGrip = 2;
// HandMoveA's and HandMoveH's third argument: return as soon as the motion starts. Without it they
// answer only when the fingers stop, far past any call timeout (2026-11-02, manual ID 7172, 7174).
// Where the fingers ended is judged here, from HandBusyState and HandCurPos.
constexpr const char * kReturnAtOnce = "Next";
constexpr double kLargestSeq = 9007199254740991.0;

bool new_seq(double value, double last)
{
  return std::isfinite(value) && value == std::floor(value) && value > last &&
         value <= kLargestSeq;
}

std::optional<double> one_number(const bcap::Reply & reply)
{
  if (reply.values.size() != 1 || reply.values[0].array) {return std::nullopt;}
  auto n = bcap::numbers_of(reply.values[0]);
  if (!n || n->size() != 1 || !std::isfinite((*n)[0])) {return std::nullopt;}
  return (*n)[0];
}
}  // namespace

int hand_speed_percent(double speed_mm_s, double speed_at_full_mm_s)
{
  if (!std::isfinite(speed_mm_s) || !(speed_at_full_mm_s > 0.0)) {return 0;}
  const double percent = std::min(100.0, speed_mm_s / speed_at_full_mm_s * 100.0);
  return percent >= 1.0 ? static_cast<int>(std::floor(percent)) : 0;
}

CobottaHand::~CobottaHand()
{
  end_worker();
  link_.close();
  // Gone: the arm of the same COBOTTA must not take this hand for still any more.
  if (board_) {board_->hand_unsettled = true;}
}

CallbackReturn CobottaHand::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger("CobottaHand." + info.name);
  std::string why;
  auto parsed = parse_hand_config(info, &why);
  if (!parsed) {
    RCLCPP_FATAL(logger_, "Refusing to load: %s", why.c_str());
    return CallbackReturn::ERROR;
  }
  config_ = *parsed;
  bool gpio = false;
  for (const auto & g : info.gpios) {gpio = gpio || g.name == kGpio;}
  if (!gpio || !info.joints.empty()) {
    RCLCPP_FATAL(logger_, "Refusing to load: the description needs <gpio name=\"hand\"> and no "
      "joints");
    return CallbackReturn::ERROR;
  }
  width_state_ = kNan;
  result_width_state_ = kNan;
  stop_width_state_ = kNan;
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> CobottaHand::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  out.emplace_back(kGpio, "request_done", &done_state_);
  out.emplace_back(kGpio, "request_result", &result_state_);
  out.emplace_back(kGpio, "request_width_mm", &result_width_state_);
  out.emplace_back(kGpio, "stop_done", &stop_done_state_);
  out.emplace_back(kGpio, "stop_result", &stop_result_state_);
  out.emplace_back(kGpio, "width_mm", &width_state_);
  out.emplace_back(kGpio, "moving", &moving_state_);
  out.emplace_back(kGpio, "status", &status_state_);
  out.emplace_back(kGpio, "faulted", &faulted_state_);
  out.emplace_back(kGpio, "reading_seq", &reading_state_);
  out.emplace_back(kGpio, "stop_width_mm", &stop_width_state_);
  return out;
}

std::vector<hardware_interface::CommandInterface> CobottaHand::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  out.emplace_back(kGpio, "request_seq", &seq_command_);
  out.emplace_back(kGpio, "request_kind", &kind_command_);
  out.emplace_back(kGpio, "request_width_mm", &width_command_);
  out.emplace_back(kGpio, "request_speed_mm_s", &speed_command_);
  out.emplace_back(kGpio, "request_force_n", &force_command_);
  out.emplace_back(kGpio, "stop_seq", &stop_command_);
  return out;
}

CallbackReturn CobottaHand::on_configure(const rclcpp_lifecycle::State &)
{
  if (faulted_) {
    RCLCPP_ERROR(logger_, "This hand faulted (%s): start the driver again", fault_.c_str());
    return CallbackReturn::FAILURE;
  }
  // The board first: from here on the arm of the same COBOTTA does not enter slave mode until
  // this hand is known to be still (whatever order the components are activated in), and a lost
  // answer while configuring reaches it too.
  board_ = board_for(config_.robot_ip, config_.port);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    settle_board();
  }
  board_->hand_registered = true;
  std::string why;
  if (!link_.connect(config_.robot_ip, config_.port, config_.connect_timeout_ms, &why)) {
    RCLCPP_ERROR(logger_, "b-CAP %s:%u: %s", config_.robot_ip.c_str(), config_.port, why.c_str());
    return CallbackReturn::FAILURE;
  }
  bcap::Reply r;
  auto call = [&](std::int32_t func, const std::vector<bcap::Value> & args) {
      if (!link_.call(func, args, config_.call_timeout_ms, &r, &why)) {return false;}
      if (bcap::failed(r.hresult)) {
        why = "the controller answered " + bcap::hresult_text(r.hresult);
        return false;
      }
      return true;
    };
  auto fail = [&](const std::string & what) {
      if (!link_.is_open()) {
        // An answer lost after something was sent: latched, like everywhere else.
        lose("configuring: " + what);
        return CallbackReturn::ERROR;
      }
      RCLCPP_ERROR(logger_, "%s", what.c_str());
      link_.close();
      return CallbackReturn::FAILURE;
    };
  auto handle = [&]() -> std::optional<std::uint32_t> {
      if (r.values.size() != 1 || r.values[0].array ||
        (r.values[0].vt != bcap::kI4 && r.values[0].vt != bcap::kUi4))
      {
        return std::nullopt;
      }
      auto n = one_number(r);
      if (!n || *n < 0 || *n > 4294967295.0 || *n != std::floor(*n)) {return std::nullopt;}
      return static_cast<std::uint32_t>(*n);
    };
  if (!call(bcap::kServiceStart, {bcap::bstr("")})) {return fail("Service_Start: " + why);}
  if (!call(bcap::kControllerConnect, {bcap::bstr(""), bcap::bstr(config_.provider),
      bcap::bstr(config_.machine), bcap::bstr(config_.option)}))
  {
    return fail("Controller_Connect: " + why);
  }
  auto controller = handle();
  if (!controller) {return fail("Controller_Connect returned no handle");}
  controller_handle_ = *controller;
  // What it says it is, the same way the arm asks (the model only; design §4).
  if (!call(bcap::kControllerGetRobot, {bcap::ui4(controller_handle_),
      bcap::bstr(config_.robot_name), bcap::bstr("")}))
  {
    return fail("Controller_GetRobot: " + why);
  }
  auto robot = handle();
  if (!robot) {return fail("Controller_GetRobot returned no handle");}
  if (!call(bcap::kRobotExecute, {bcap::ui4(*robot), bcap::bstr("GetRobotTypeName"),
      bcap::empty()}))
  {
    return fail("GetRobotTypeName: " + why);
  }
  if (r.values.size() != 1 || r.values[0].vt != bcap::kBstr || r.values[0].array ||
    r.values[0].strings.size() != 1 || r.values[0].strings[0] != config_.robot_type_name)
  {
    return fail("The controller is not \"" + config_.robot_type_name + "\". Not driving its hand.");
  }
  if (!call(bcap::kRobotRelease, {bcap::ui4(*robot)})) {return fail("Robot_Release: " + why);}
  RCLCPP_INFO(logger_, "Hand connected: %s", config_.robot_type_name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaHand::on_activate(const rclcpp_lifecycle::State &)
{
  if (faulted_ || !link_.is_open() || !board_) {
    RCLCPP_ERROR(logger_, "Not activating the hand: %s", faulted_ ? fault_.c_str() :
      "not connected");
    return CallbackReturn::FAILURE;
  }
  last_seq_seen_ = std::max(seq_command_, done_state_);
  last_stop_seen_ = std::max(stop_command_, stop_done_state_);
  if (!std::isfinite(last_seq_seen_)) {last_seq_seen_ = 0.0;}
  if (!std::isfinite(last_stop_seen_)) {last_stop_seen_ = 0.0;}
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // A request or stop written while inactive is skipped, and answered as never started, so
    // whoever wrote it is not left waiting for a number that will never come.
    if (std::isfinite(seq_command_) && seq_command_ > done_seq_) {
      done_seq_ = seq_command_;
      done_ = Outcome{HandResult::kCancelled, kNan};
    }
    if (std::isfinite(stop_command_) && stop_command_ > stop_done_seq_) {
      stop_done_seq_ = stop_command_;
      stop_done_ = Outcome{HandResult::kCancelled, kNan};
    }
    // Not known until two reads say the fingers are still (design §5).
    status_ = status_ == HandStatus::kBlocked ? HandStatus::kBlocked : HandStatus::kUnknown;
    pending_.reset();
    stop_pending_.reset();
    running_ = true;
    settle_board();
  }
  worker_ = std::thread([this] {worker_loop();});
  return CallbackReturn::SUCCESS;
}

void CobottaHand::end_worker()
{
  {
    std::lock_guard<std::mutex> sending(send_mutex_);  // not in the middle of sending a move
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
  }
  wake_.notify_all();
  if (worker_.joinable()) {worker_.join();}
}

CallbackReturn CobottaHand::on_deactivate(const rclcpp_lifecycle::State &)
{
  end_worker();
  bool unresolved = false;
  std::optional<double> stop_asked;
  {
    // What was taken and not started is answered (never started), so whoever waits for it
    // is not left waiting for a number that will never come.
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_) {
      done_seq_ = pending_->seq;
      done_ = Outcome{HandResult::kCancelled, kNan};
      pending_.reset();
    }
    stop_asked = stop_pending_;
    stop_pending_.reset();
    unresolved = status_ != HandStatus::kReady || stop_asked.has_value() ||
      steady_ns() >= board_->hand_fresh_until_ns;
  }
  if (unresolved && !faulted_ && link_.is_open()) {
    // Not known to be still (blocked after a timeout, reads stale, or a stop asked): told to stop
    // on the way out. Whether it stopped is not read; the next start reads it before anything
    // moves.
    HandResult failure = HandResult::kNone;
    if (command("HandStop", bcap::empty(), &failure)) {
      closing_stop_taken_ = true;  // the worker has ended: this thread owns it now
    } else {
      RCLCPP_WARN(logger_, "HandStop on deactivating was not taken");
    }
  }
  if (closed_during_move_ && !closing_stop_taken_ && !faulted_) {
    // It closed during a move and no HandStop was ever taken (this one neither): whether the
    // fingers still close is not known.
    lose("the hand closed during a move and no HandStop was accepted");
  }
  closed_during_move_ = false;
  if (stop_asked) {
    // Sent (if it could be), but not seen to stop: not done (NO_ANSWER only for a lost answer).
    std::lock_guard<std::mutex> lock(mutex_);
    stop_done_seq_ = *stop_asked;
    stop_done_ = Outcome{faulted_ ? HandResult::kNoAnswer : HandResult::kCancelled, kNan};
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (status_ == HandStatus::kReady) {status_ = HandStatus::kUnknown;}
  if (board_) {board_->hand_unsettled = true;}
  return faulted_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
}

CallbackReturn CobottaHand::on_cleanup(const rclcpp_lifecycle::State &)
{
  end_worker();
  if (!faulted_ && link_.is_open()) {
    bcap::Reply r;
    std::string why;
    if (!link_.call(bcap::kControllerDisconnect, {bcap::ui4(controller_handle_)},
      config_.call_timeout_ms, &r, &why) ||
      !link_.call(bcap::kServiceStop, {}, config_.call_timeout_ms, &r, &why))
    {
      lose("cleaning up: " + why);
    }
  }
  link_.close();
  return faulted_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
}

CallbackReturn CobottaHand::on_shutdown(const rclcpp_lifecycle::State & s)
{
  const auto deactivated = on_deactivate(s);
  const auto cleaned = on_cleanup(s);
  return deactivated == CallbackReturn::SUCCESS ? cleaned : deactivated;
}

CallbackReturn CobottaHand::on_error(const rclcpp_lifecycle::State &)
{
  end_worker();
  link_.close();
  if (board_) {board_->hand_unsettled = true;}
  return CallbackReturn::SUCCESS;
}

void CobottaHand::lose(const std::string & why)
{
  RCLCPP_ERROR(logger_, "FAULT: %s: whether a hand command is still queued in the controller is "
    "unknown. A person looks, power-cycles the controller and starts the driver again.",
    why.c_str());
  link_.close();
  std::lock_guard<std::mutex> lock(mutex_);
  faulted_ = true;
  if (fault_.empty()) {fault_ = why;}
  status_ = HandStatus::kUnknown;
  width_mm_ = kNan;
  if (board_) {board_->fault_hand(why);}
  settle_board();
}

void CobottaHand::settle_board()
{
  if (!board_) {return;}
  board_->hand_unsettled = faulted_ || request_running_ || status_ != HandStatus::kReady;
}

hardware_interface::return_type CobottaHand::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  done_state_ = done_seq_;
  result_state_ = static_cast<double>(done_.result);
  result_width_state_ = done_.width_mm;
  stop_done_state_ = stop_done_seq_;
  stop_result_state_ = static_cast<double>(stop_done_.result);
  stop_width_state_ = stop_done_.width_mm;
  width_state_ = width_mm_;
  moving_state_ = moving_ ? 1.0 : 0.0;
  // READY only while the reads are current (a stalled reader says nothing).
  const bool stale = !board_ || steady_ns() >= board_->hand_fresh_until_ns;
  // Nor while a request or stop is on its way (it may be moving).
  const bool busy = request_running_ || pending_.has_value() || stop_pending_.has_value();
  status_state_ = status_ == HandStatus::kReady && (stale || busy) ? 0.0 :
    static_cast<double>(status_);
  faulted_state_ = faulted_ ? 1.0 : 0.0;
  reading_state_ = readings_;
  return faulted_ ? return_type::ERROR : return_type::OK;
}

hardware_interface::return_type CobottaHand::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  bool wake = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    bool stopping = false;
    if (new_seq(stop_command_, last_stop_seen_)) {
      last_stop_seen_ = stop_command_;
      stop_pending_ = stop_command_;
      stopping = true;
      wake = true;
      if (pending_) {
        // Not started yet: a stop means it is not started at all.
        done_seq_ = pending_->seq;
        done_ = Outcome{HandResult::kCancelled, kNan};
        pending_.reset();
      }
    }
    if (new_seq(seq_command_, last_seq_seen_)) {
      last_seq_seen_ = seq_command_;
      // Exactly 1 or 2 (1.9 is no kind); anything else is answered INVALID by run().
      const int kind = kind_command_ == 1.0 ? kMove : kind_command_ == 2.0 ? kGrip : 0;
      Request r{seq_command_, kind, width_command_, speed_command_, force_command_};
      if (stopping) {
        // A stop in the same cycle: this request is not started.
        done_seq_ = r.seq;
        done_ = Outcome{HandResult::kCancelled, kNan};
      } else if (faulted_) {
        // Nothing is sent after a lost answer.
        done_seq_ = r.seq;
        done_ = Outcome{HandResult::kNoAnswer, kNan};
      } else if (request_running_ || pending_ || stop_pending_) {
        // One at a time: this one is answered BUSY and never started.
        done_seq_ = r.seq;
        done_ = Outcome{HandResult::kBusy, kNan};
      } else {
        pending_ = r;
        wake = true;
      }
    }
    if (faulted_) {return return_type::ERROR;}
  }
  if (wake) {wake_.notify_all();}
  return return_type::OK;
}

bool CobottaHand::take_stop()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stop_pending_.has_value();
}

bool CobottaHand::settled(std::optional<Reading> & since, const Reading & r) const
{
  if (r.moving) {
    since.reset();
    return false;
  }
  if (!since || std::fabs(r.width_mm - since->width_mm) > config_.still_width_mm ||
    r.at - since->run_last > max_read_gap())
  {
    // A new run: the first read, a moved width, or a gap too long to say it stayed still.
    since = r;
    since->run_last = r.at;
    return false;
  }
  since->run_last = r.at;
  return r.at - since->at >= std::chrono::milliseconds(config_.still_min_ms) &&
         r.at > since->at;  // two reads at least
}

void CobottaHand::publish(const Reading & r)
{
  std::lock_guard<std::mutex> lock(mutex_);
  width_mm_ = r.width_mm;
  moving_ = r.moving;
  readings_ += 1.0;
  last_read_at_ = r.at;
}

std::optional<CobottaHand::Reading> CobottaHand::read_hand()
{
  if (!link_.is_open()) {return std::nullopt;}
  bcap::Reply r;
  std::string why;
  auto ask = [&](const char * name) -> bool {
      if (!link_.call(bcap::kControllerExecute,
        {bcap::ui4(controller_handle_), bcap::bstr(name), bcap::empty()},
        config_.call_timeout_ms, &r, &why))
      {
        lose(std::string(name) + ": " + why);
        return false;
      }
      if (bcap::failed(r.hresult)) {
        // The hand cannot be read: where it is, and whether it moves, are not known.
        lose(std::string(name) + " was refused: " + bcap::hresult_text(r.hresult));
        return false;
      }
      return true;
    };
  Reading out;
  if (!ask("HandCurPos")) {return std::nullopt;}
  auto width = one_number(r);
  if (!width || r.values[0].vt == bcap::kBool) {
    lose("HandCurPos did not answer one width");
    return std::nullopt;
  }
  out.width_mm = *width;
  out.at = Clock::now();  // when the width was read (HandBusyState may answer later)
  if (out.width_mm < config_.min_width_mm - config_.width_tolerance_mm ||
    out.width_mm > config_.max_width_mm + config_.width_tolerance_mm)
  {
    // Not a width this hand can have: nothing read from it is believed.
    lose("HandCurPos answered " + std::to_string(out.width_mm) + " mm, outside the hand's range");
    return std::nullopt;
  }
  if (!ask("HandBusyState")) {return std::nullopt;}
  auto busy = one_number(r);
  if (!busy) {
    lose("HandBusyState did not answer one yes or no");
    return std::nullopt;
  }
  out.moving = *busy != 0.0;
  publish(out);
  return out;
}

bool CobottaHand::command(const std::string & name, const bcap::Value & args, HandResult * failure)
{
  bcap::Reply r;
  std::string why;
  if (!link_.is_open()) {
    *failure = HandResult::kNoAnswer;
    return false;
  }
  if (!link_.call(bcap::kControllerExecute,
    {bcap::ui4(controller_handle_), bcap::bstr(name), args}, config_.command_timeout_ms, &r, &why))
  {
    lose(name + ": " + why);
    *failure = HandResult::kNoAnswer;
    return false;
  }
  if (bcap::failed(r.hresult)) {
    RCLCPP_WARN(logger_, "%s was refused: %s", name.c_str(), bcap::hresult_text(r.hresult).c_str());
    *failure = HandResult::kRefused;
    return false;
  }
  return true;
}

void CobottaHand::answer_stop(const Outcome & outcome)
{
  if (!stop_unanswered_) {return;}
  std::lock_guard<std::mutex> lock(mutex_);
  stop_done_seq_ = *stop_unanswered_;
  stop_done_ = outcome;
  stop_unanswered_.reset();
}

std::optional<CobottaHand::Reading> CobottaHand::wait_still(
  Clock::time_point not_before, bool * stopped, bool * timed_out)
{
  auto r = wait_still_reading(not_before, stopped, timed_out);
  // A stop is answered DONE only once the hand is read still after it.
  if (r) {
    answer_stop(Outcome{HandResult::kDone, r->width_mm});
  } else {
    bool faulted = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      faulted = faulted_;
    }
    answer_stop(Outcome{faulted ? HandResult::kNoAnswer :
      *timed_out ? HandResult::kTimedOut : HandResult::kCancelled, kNan});
  }
  return r;
}

std::optional<CobottaHand::Reading> CobottaHand::wait_still_reading(
  Clock::time_point not_before, bool * stopped, bool * timed_out)
{
  const auto deadline = Clock::now() + std::chrono::milliseconds(config_.motion_timeout_ms);
  std::optional<Reading> previous;
  bool arm_stop_sent = false;
  while (true) {
    std::optional<double> stop_seq;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, std::chrono::milliseconds(config_.poll_ms),
        [&] {return !running_ || stop_pending_.has_value();});
      if (!running_) {
        lock.unlock();
        // Deactivated mid-motion: the fingers are told to stop, and nothing more.
        HandResult ignored;
        if (link_.is_open() && !faulted_ && command("HandStop", bcap::empty(), &ignored)) {
          closing_stop_taken_ = true;  // any HandStop taken stops a closing too
        }
        return std::nullopt;
      }
      if (stop_pending_) {
        stop_seq = stop_pending_;
        stop_pending_.reset();
      }
    }
    if (stop_seq) {
      // An earlier stop not answered yet is answered with this one (the controller sends one at
      // a time; only the newest number is shown).
      stop_unanswered_ = *stop_seq;
      HandResult failure = HandResult::kNone;
      if (!command("HandStop", bcap::empty(), &failure)) {
        answer_stop(Outcome{failure, kNan});
        if (failure == HandResult::kNoAnswer) {return std::nullopt;}
      } else {
        *stopped = true;
        closing_stop_taken_ = true;
      }
      not_before = Clock::now();
      previous.reset();
    }
    if (!arm_stop_sent &&
      (!board_->arm_held || steady_ns() >= board_->arm_held_until_ns))
    {
      // The arm no longer vouched for (faulted, deactivated, its loop stalled): the fingers are
      // told to stop, and the request ends STOPPED once read still.
      arm_stop_sent = true;
      RCLCPP_WARN(logger_, "The arm is no longer held: stopping the hand");
      HandResult failure = HandResult::kNone;
      if (!command("HandStop", bcap::empty(), &failure)) {
        if (failure == HandResult::kNoAnswer) {return std::nullopt;}
      } else {
        *stopped = true;
        closing_stop_taken_ = true;
      }
      not_before = Clock::now();
      previous.reset();
    }
    auto r = read_hand();
    if (!r) {return std::nullopt;}
    bool closing_stop_sent_now = false;
    if (std::isfinite(move_widest_mm_)) {
      if (!closed_during_move_ && r->width_mm < move_widest_mm_ - config_.still_width_mm) {
        // A move only opens: narrower than the widest read since it was sent is a closing nobody
        // asked for (HandMoveA has no force ceiling). Blocked at once, whatever follows (a
        // deactivation keeps it blocked); the move ends blocked.
        closed_during_move_ = true;
        RCLCPP_ERROR(logger_, "The hand closed to %.2f mm during a move (widest read %.2f mm): "
          "stopping, blocked", r->width_mm, move_widest_mm_);
        std::lock_guard<std::mutex> lock(mutex_);
        status_ = HandStatus::kBlocked;
        settle_board();
      }
      move_widest_mm_ = std::max(move_widest_mm_, r->width_mm);
      if (closed_during_move_ && !closing_stop_taken_) {
        // Sent on every read until the controller takes it (a refused HandStop is sent again).
        HandResult failure = HandResult::kNone;
        if (command("HandStop", bcap::empty(), &failure)) {
          closing_stop_taken_ = true;
        } else if (failure == HandResult::kNoAnswer) {
          return std::nullopt;
        } else {
          RCLCPP_ERROR(logger_, "HandStop after a closing during a move was refused: sent again");
        }
        // Stillness is judged from reads after the HandStop only (this read came before it).
        closing_stop_sent_now = true;
        not_before = Clock::now();
        previous.reset();
      }
    }
    const auto now = Clock::now();
    // Past the deadline is a timeout, even if this late read says still.
    if (now > deadline) {
      *timed_out = true;
      return std::nullopt;
    }
    if (closing_stop_sent_now) {continue;}
    if (settled(previous, *r) && now >= not_before) {return r;}
  }
}

void CobottaHand::stop_now(double seq)
{
  {
    // Something may be moving (why else a stop): not known, and the arm kept out, until read
    // still after it.
    std::lock_guard<std::mutex> lock(mutex_);
    request_running_ = true;
    if (status_ == HandStatus::kReady) {status_ = HandStatus::kUnknown;}
    settle_board();
  }
  struct Done
  {
    CobottaHand * self;
    ~Done()
    {
      std::lock_guard<std::mutex> lock(self->mutex_);
      self->request_running_ = false;
      self->settle_board();
    }
  } done{this};
  stop_unanswered_ = seq;
  HandResult failure = HandResult::kNone;
  if (!command("HandStop", bcap::empty(), &failure)) {
    answer_stop(Outcome{failure, kNan});
    return;
  }
  bool stopped = false, timed_out = false;
  auto r = wait_still(Clock::now(), &stopped, &timed_out);
  std::lock_guard<std::mutex> lock(mutex_);
  if (!r) {
    if (timed_out) {status_ = HandStatus::kBlocked;}
  } else {
    if (status_ == HandStatus::kUnknown) {status_ = HandStatus::kReady;}
    // The read that said it stopped is a current read too.
    board_->hand_fresh_until_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      (r->at + max_read_gap()).time_since_epoch()).count();
  }
  settle_board();
}

CobottaHand::Outcome CobottaHand::run(const Request & request)
{
  const auto invalid = Outcome{HandResult::kInvalid, kNan};
  bcap::Value args;
  std::string name;
  if (request.kind == kMove) {
    if (!std::isfinite(request.width_mm) || request.width_mm < config_.min_width_mm ||
      request.width_mm > config_.max_width_mm || !std::isfinite(request.speed_mm_s) ||
      !(request.speed_mm_s > 0.0) || request.speed_mm_s > config_.max_speed_mm_s)
    {
      return invalid;
    }
    const int percent = hand_speed_percent(request.speed_mm_s, config_.speed_at_full_mm_s);
    if (percent < 1) {return invalid;}  // never sent as 0
    name = "HandMoveA";
    args = bcap::variant_array({bcap::r8(request.width_mm), bcap::i4(percent),
        bcap::bstr(kReturnAtOnce)});
  } else if (request.kind == kGrip) {
    // The grip speed is the pendant's (no command sets or reads it): written in the settings, and
    // above the ceiling or unwritten, no grip (design §5).
    if (!(config_.grip_speed_on_pendant_mm_s > 0.0) ||
      config_.grip_speed_on_pendant_mm_s > config_.max_speed_mm_s)
    {
      return Outcome{HandResult::kGripNotAllowed, kNan};
    }
    if (!std::isfinite(request.force_n) || !(request.force_n > 0.0) ||
      request.force_n > config_.max_force_n)
    {
      return invalid;
    }
    // Whole newtons, truncated (HandMoveH takes an integer): never harder than asked.
    const double newtons = std::floor(request.force_n);
    if (newtons < 1.0) {return invalid;}
    name = "HandMoveH";
    args = bcap::variant_array({bcap::i4(static_cast<std::int32_t>(newtons)),
        bcap::boolean(true),  // closing (manual ID 7174)
        bcap::bstr(kReturnAtOnce)});
  } else {
    return invalid;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (status_ != HandStatus::kReady) {return Outcome{HandResult::kNotReady, kNan};}
    // A stop taken before the move is sent: the move is never sent.
    if (stop_pending_) {return Outcome{HandResult::kCancelled, kNan};}
    if (steady_ns() >= board_->hand_fresh_until_ns) {
      // Not read for too long (the worker stalled): it may have been moved meanwhile.
      status_ = HandStatus::kUnknown;
      settle_board();
      return Outcome{HandResult::kNotReady, kNan};
    }
  }
  std::optional<Reading> now_read;
  send_step_still_.reset();
  send_step_read_ = false;
  double width_before_mm = kNan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    width_before_mm = width_mm_;  // read_hand publishes each read into width_mm_
  }
  if (request.kind == kMove) {
    // Refused at once when it could not be sent anyway (the arm not held, a stop taken): the
    // reads below take hand_still_min_ms, during which the hand counts as busy and the arm cannot
    // enter. Looked at again after the reads, right before sending.
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!running_ || stop_pending_) {return Outcome{HandResult::kCancelled, kNan};}
      const std::int64_t now_ns = steady_ns();
      if (!board_->arm_present || !board_->arm_held || now_ns >= board_->arm_held_until_ns ||
        board_->io_faulted())
      {
        return Outcome{HandResult::kArmNotHeld, kNan};
      }
    }
    // A move only opens (HandMoveA takes no force ceiling). The width that decides it is read
    // right before sending, and read still (two reads hand_still_min_ms apart, as the end of a
    // move is judged), so neither an older read nor one taken while the fingers drift decides
    // the direction. It is read before send_mutex_ is taken (a deactivation waits on that lock);
    // the stop, the running state, the arm and the freshness are all looked at again after it.
    const auto until = Clock::now() + std::chrono::milliseconds(config_.still_min_ms) +
      2 * max_read_gap();
    std::optional<Reading> since;
    send_step_read_ = true;
    while (true) {
      auto r = read_hand();  // also published
      if (!r) {return Outcome{HandResult::kNoAnswer, kNan};}
      const bool late = r->at > until;
      if (!late && settled(since, *r)) {
        now_read = r;
        send_step_still_ = r;
        send_step_still_->run_last = r->at;
        // This thread does not poll while it runs a request: the still read is a current read.
        std::lock_guard<std::mutex> lock(mutex_);
        board_->hand_fresh_until_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
          (r->at + max_read_gap()).time_since_epoch()).count();
        break;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        // What the read says goes into the state first, so a stop or a deactivation taken now does
        // not leave READY on a hand seen moving (and the deactivation then stops it).
        const bool moved = r->moving || !std::isfinite(width_before_mm) ||
          std::fabs(r->width_mm - width_before_mm) > config_.still_width_mm;
        if (moved && status_ == HandStatus::kReady) {
          status_ = HandStatus::kUnknown;
          settle_board();
        }
        if (!running_ || stop_pending_) {return Outcome{HandResult::kCancelled, kNan};}
        if (r->moving || late) {
          status_ = HandStatus::kUnknown;
          return Outcome{HandResult::kNotReady, kNan};
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(config_.poll_ms));
    }
  }
  // Said first, then the arm looked at (the arm does the same the other way round): the hand does
  // not start while the arm enters slave mode.
  board_->hand_unsettled = true;
  HandResult failure = HandResult::kNone;
  {
    // Sending is one step with the last look: a deactivation (end_worker) or a stop taken before
    // it means the move is never sent; one after it finds the fingers moving and stops them. The
    // arm and this hand's reads are looked at here too, right before sending.
    std::lock_guard<std::mutex> sending(send_mutex_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!running_ || stop_pending_) {return Outcome{HandResult::kCancelled, kNan};}
      const std::int64_t now_ns = steady_ns();
      if (!board_->arm_present || !board_->arm_held || now_ns >= board_->arm_held_until_ns ||
        board_->io_faulted())
      {
        return Outcome{HandResult::kArmNotHeld, kNan};
      }
      if (now_ns >= board_->hand_fresh_until_ns) {
        status_ = HandStatus::kUnknown;
        return Outcome{HandResult::kNotReady, kNan};
      }
    }
    if (now_read) {
      // Within the tolerance it is already there: nothing is sent.
      if (std::fabs(now_read->width_mm - request.width_mm) <= config_.width_tolerance_mm) {
        return Outcome{HandResult::kDone, now_read->width_mm};
      }
      if (request.width_mm < now_read->width_mm) {
        RCLCPP_WARN(logger_, "Hand request %.0f: %.2f mm is narrower than %.2f mm read now: not sent",
          request.seq, request.width_mm, now_read->width_mm);
        return Outcome{HandResult::kWouldClose, now_read->width_mm};
      }
    }
    RCLCPP_INFO(logger_, "Hand request %.0f: sending %s %s", request.seq, name.c_str(),
      request.kind == kMove ?
      ("width " + std::to_string(request.width_mm) + " mm at " +
      std::to_string(hand_speed_percent(request.speed_mm_s, config_.speed_at_full_mm_s)) +
      " %").c_str() :
      (std::to_string(static_cast<int>(std::floor(request.force_n))) + " N").c_str());
    sent_ = true;
    if (now_read) {move_widest_mm_ = now_read->width_mm;}
    closed_during_move_ = false;
    closing_stop_taken_ = false;
    if (!command(name, args, &failure)) {
      move_widest_mm_ = kNan;
      return Outcome{failure, kNan};
    }
  }
  bool stopped = false, timed_out = false;
  auto r = wait_still(Clock::now() + std::chrono::milliseconds(config_.settle_ms), &stopped,
      &timed_out);
  move_widest_mm_ = kNan;
  if (!r && timed_out && link_.is_open() && !faulted_) {
    // Still moving past its deadline: told to stop (it stays BLOCKED whatever follows).
    HandResult ignored;
    if (command("HandStop", bcap::empty(), &ignored)) {
      closing_stop_taken_ = true;
    } else {
      RCLCPP_ERROR(logger_, "HandStop after a timed-out request was not accepted");
    }
  }
  if (timed_out && closed_during_move_ && !closing_stop_taken_ && !faulted_) {
    // It closed during a move and the controller never took a HandStop by the deadline: whether
    // the fingers still close is not known. The hand (and with it the arm) faults; a person
    // recovers it. (Ended by a deactivation instead, the deactivation's HandStop decides.)
    lose("the hand closed during a move and no HandStop was accepted");
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!r) {
    if (faulted_) {return Outcome{HandResult::kNoAnswer, kNan};}
    if (timed_out) {
      status_ = HandStatus::kBlocked;
      return Outcome{HandResult::kTimedOut, kNan};
    }
    // Not finished (deactivated, say). Blocked stays blocked (a closing during the move).
    if (status_ != HandStatus::kBlocked) {status_ = HandStatus::kUnknown;}
    return Outcome{HandResult::kCancelled, kNan};
  }
  // The read that ended the request is a current read too.
  board_->hand_fresh_until_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
    (r->at + max_read_gap()).time_since_epoch()).count();
  if (closed_during_move_) {
    // It closed during a move (stopped at once): not moved again, nor the arm entered, until a
    // person has looked.
    status_ = HandStatus::kBlocked;
    return Outcome{HandResult::kBlocked, r->width_mm};
  }
  if (stopped) {return Outcome{HandResult::kStopped, r->width_mm};}
  if (request.kind == kMove) {
    if (std::fabs(r->width_mm - request.width_mm) <= config_.width_tolerance_mm) {
      return Outcome{HandResult::kDone, r->width_mm};
    }
    // Came to rest short of the width: something is in the way. Not moved again, and the arm not
    // entered, until a person has looked (design §5).
    status_ = HandStatus::kBlocked;
    RCLCPP_ERROR(logger_, "The hand stopped at %.2f mm, asked %.2f mm: blocked", r->width_mm,
      request.width_mm);
    return Outcome{HandResult::kBlocked, r->width_mm};
  }
  return Outcome{r->width_mm <= config_.min_width_mm + config_.width_tolerance_mm ?
    HandResult::kEmpty : HandResult::kGripped, r->width_mm};
}

void CobottaHand::worker_loop()
{
  std::optional<Reading> idle_since;
  std::unique_lock<std::mutex> lock(mutex_);
  while (running_) {
    wake_.wait_for(lock, std::chrono::milliseconds(config_.poll_ms),
      [&] {return !running_ || pending_.has_value() || stop_pending_.has_value();});
    if (!running_) {break;}
    if (faulted_) {
      // Nothing more is sent: what is waiting is answered, and this thread ends.
      if (pending_) {
        done_seq_ = pending_->seq;
        done_ = Outcome{HandResult::kNoAnswer, kNan};
        pending_.reset();
      }
      if (stop_pending_) {
        stop_done_seq_ = *stop_pending_;
        stop_done_ = Outcome{HandResult::kNoAnswer, kNan};
        stop_pending_.reset();
      }
      break;
    }
    if (stop_pending_) {
      const double seq = *stop_pending_;
      stop_pending_.reset();
      request_running_ = true;  // in the same step: no move is taken between the two
      if (status_ == HandStatus::kReady) {status_ = HandStatus::kUnknown;}
      settle_board();
      lock.unlock();
      stop_now(seq);
      lock.lock();
      idle_since.reset();
      continue;
    }
    if (pending_) {
      const Request request = *pending_;
      pending_.reset();
      request_running_ = true;
      settle_board();
      lock.unlock();
      sent_ = false;
      const Outcome o = run(request);
      lock.lock();
      request_running_ = false;
      // Never back to an older number (a request answered BUSY meanwhile keeps its answer).
      if (request.seq > done_seq_) {
        done_seq_ = request.seq;
        done_ = o;
      }
      RCLCPP_INFO(logger_, "Hand request %.0f: result %d, width %.2f mm", request.seq,
        static_cast<int>(o.result), o.width_mm);
      settle_board();
      // A request never sent leaves the still run as it was (nothing of ours moved). A move's
      // sending step read the hand: the still read it ended on goes on as the run (a change after
      // it is then seen); with none, the hand is not known still until read still again.
      if (sent_) {
        idle_since.reset();
      } else if (send_step_read_) {
        idle_since = send_step_still_;
        if (!idle_since && status_ == HandStatus::kReady) {status_ = HandStatus::kUnknown;}
        settle_board();
      }
      continue;
    }
    // Idle: read, and once two reads say still, the hand is known (design §5).
    const Clock::time_point read_before = last_read_at_;
    lock.unlock();
    auto r = read_hand();
    lock.lock();
    if (!r) {continue;}
    // Moved: said moving, or the still run started over (a width away from where the run began,
    // even a little at a time, or not read for too long).
    const std::optional<Clock::time_point> run_began =
      idle_since ? std::optional<Clock::time_point>(idle_since->at) : std::nullopt;
    const bool still_now = settled(idle_since, *r);
    const bool moved = r->moving || (run_began && idle_since->at != *run_began) ||
      (read_before != Clock::time_point{} && r->at - read_before > max_read_gap());
    if (status_ == HandStatus::kReady && moved) {
      // Moving without a request of ours (the pendant, say): not known again until two reads
      // say still, and the arm does not enter meanwhile.
      RCLCPP_WARN(logger_, "The hand moved without a request: not ready until it is still");
      status_ = HandStatus::kUnknown;
      settle_board();
    } else if (status_ == HandStatus::kUnknown && still_now) {
      status_ = HandStatus::kReady;
      settle_board();
    }
    // Current only now, after this read has been judged (and the board updated from it).
    board_->hand_fresh_until_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      (r->at + max_read_gap()).time_since_epoch()).count();
  }
}

}  // namespace cobotta_driver

PLUGINLIB_EXPORT_CLASS(cobotta_driver::CobottaHand, hardware_interface::SystemInterface)
