#include "cobotta_driver/cobotta_io.hpp"

#include <algorithm>
#include <cmath>

#include "pluginlib/class_list_macros.hpp"

namespace cobotta_driver
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr const char * kGpio = "io";
constexpr int kRead = 1;
constexpr int kWrite = 2;
constexpr int kEnable = 3;
constexpr int kDisable = 4;
constexpr int kClearError = 5;
constexpr double kLargestSeq = 9007199254740991.0;
constexpr const char * kErrorInfoCommand = "GetCurErrorInfo";
constexpr const char * kErrorDescriptionCommand = "GetErrorDescription";

bool new_seq(double value, double last)
{
  return std::isfinite(value) && value == std::floor(value) && value > last &&
         value <= kLargestSeq;
}

// One whole number of an integer type (a BOOL or a float where an integer belongs is a wrong
// answer), within 32 bits.
std::optional<double> one_whole(const bcap::Reply & reply)
{
  if (reply.values.size() != 1 || reply.values[0].array) {return std::nullopt;}
  const auto vt = reply.values[0].vt;
  if (vt != bcap::kI2 && vt != bcap::kI4 && vt != bcap::kUi1 && vt != bcap::kUi2 &&
    vt != bcap::kUi4)
  {
    return std::nullopt;
  }
  auto n = bcap::numbers_of(reply.values[0]);
  if (!n || n->size() != 1 || !std::isfinite((*n)[0]) || (*n)[0] != std::floor((*n)[0])) {
    return std::nullopt;
  }
  return (*n)[0];
}

std::optional<std::uint32_t> handle_of(const bcap::Reply & reply)
{
  if (reply.values.size() != 1 || reply.values[0].array ||
    (reply.values[0].vt != bcap::kI4 && reply.values[0].vt != bcap::kUi4))
  {
    return std::nullopt;
  }
  auto n = one_whole(reply);
  if (!n || *n < 0 || *n > 4294967295.0) {return std::nullopt;}
  return static_cast<std::uint32_t>(*n);
}

// The first number in GetCurErrorInfo's answer (an array whose first element is the error's
// number, as quantumbeam/cobotta-by-python reads it).
std::optional<double> first_number(const bcap::Reply & reply)
{
  if (reply.values.size() != 1) {return std::nullopt;}
  const auto & v = reply.values[0];
  const bcap::Value * first = &v;
  if (v.vt == bcap::kVariant && v.array) {
    if (v.variants.empty()) {return std::nullopt;}
    first = &v.variants[0];
  }
  if (first->array || (first->vt != bcap::kI2 && first->vt != bcap::kI4 &&
    first->vt != bcap::kUi2 && first->vt != bcap::kUi4))
  {
    return std::nullopt;
  }
  auto n = bcap::numbers_of(*first);
  if (!n || n->size() != 1 || !std::isfinite((*n)[0]) || (*n)[0] != std::floor((*n)[0]) ||
    (*n)[0] < -2147483648.0 || (*n)[0] > 4294967295.0)
  {
    return std::nullopt;
  }
  return (*n)[0];
}
}  // namespace

CobottaIo::~CobottaIo()
{
  end_worker();
  link_.close();
  if (board_ && owns_io_) {
    board_->io_busy = false;
    board_->io_registered = false;
  }
}

CallbackReturn CobottaIo::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger("CobottaIo." + info.name);
  std::string why;
  auto parsed = parse_io_config(info, &why);
  if (!parsed) {
    RCLCPP_FATAL(logger_, "Refusing to load: %s", why.c_str());
    return CallbackReturn::ERROR;
  }
  config_ = *parsed;
  bool gpio = false;
  for (const auto & g : info.gpios) {gpio = gpio || g.name == kGpio;}
  if (!gpio || !info.joints.empty()) {
    RCLCPP_FATAL(logger_, "Refusing to load: the description needs <gpio name=\"io\"> and no "
      "joints");
    return CallbackReturn::ERROR;
  }
  value_state_ = motor_state_ = error_count_state_ = error_code_state_ = kNan;
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> CobottaIo::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  out.emplace_back(kGpio, "request_done", &done_state_);
  out.emplace_back(kGpio, "request_result", &result_state_);
  out.emplace_back(kGpio, "request_value", &value_state_);
  out.emplace_back(kGpio, "motor_on", &motor_state_);
  out.emplace_back(kGpio, "error_count", &error_count_state_);
  out.emplace_back(kGpio, "error_code", &error_code_state_);
  out.emplace_back(kGpio, "reading_seq", &reading_state_);
  out.emplace_back(kGpio, "faulted", &faulted_state_);
  return out;
}

std::vector<hardware_interface::CommandInterface> CobottaIo::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  out.emplace_back(kGpio, "request_seq", &seq_command_);
  out.emplace_back(kGpio, "request_kind", &kind_command_);
  out.emplace_back(kGpio, "request_number", &number_command_);
  out.emplace_back(kGpio, "request_value", &value_command_);
  return out;
}

bool CobottaIo::call(
  std::int32_t func, const std::vector<bcap::Value> & args, bcap::Reply * reply,
  IoResult * failure, int timeout_ms)
{
  std::string why;
  if (!link_.call(func, args, timeout_ms > 0 ? timeout_ms : config_.call_timeout_ms, reply, &why)) {
    lose("b-CAP function " + std::to_string(func) + ": " + why);
    *failure = IoResult::kNoAnswer;
    return false;
  }
  if (bcap::failed(reply->hresult)) {
    RCLCPP_WARN(logger_, "b-CAP function %d was refused: %s", func,
      bcap::hresult_text(reply->hresult).c_str());
    *failure = IoResult::kRefused;
    return false;
  }
  return true;
}

CallbackReturn CobottaIo::on_configure(const rclcpp_lifecycle::State &)
{
  if (faulted_) {
    RCLCPP_ERROR(logger_, "This IO faulted (%s): start the driver again", fault_.c_str());
    return CallbackReturn::FAILURE;
  }
  board_ = board_for(config_.robot_ip, config_.port);
  if (!owns_io_) {
    // One IO component per COBOTTA: io_busy has one owner.
    // Unsettled before registered: an arm that sees it registered sees it unsettled too. (Another
    // owner's settle() puts it back at its next state read.)
    board_->io_unsettled = true;
    if (board_->io_registered.exchange(true)) {
      RCLCPP_ERROR(logger_, "Another IO component already drives %s:%u", config_.robot_ip.c_str(),
        config_.port);
      return CallbackReturn::FAILURE;
    }
    owns_io_ = true;
  }
  std::string why;
  if (!link_.connect(config_.robot_ip, config_.port, config_.connect_timeout_ms, &why)) {
    RCLCPP_ERROR(logger_, "b-CAP %s:%u: %s", config_.robot_ip.c_str(), config_.port, why.c_str());
    return CallbackReturn::FAILURE;
  }
  bcap::Reply r;
  IoResult failure = IoResult::kNone;
  auto fail = [&](const std::string & what) {
      if (faulted_) {return CallbackReturn::ERROR;}
      RCLCPP_ERROR(logger_, "%s", what.c_str());
      link_.close();
      return CallbackReturn::FAILURE;
    };
  if (!call(bcap::kServiceStart, {bcap::bstr("")}, &r, &failure)) {return fail("Service_Start");}
  if (!call(bcap::kControllerConnect, {bcap::bstr(""), bcap::bstr(config_.provider),
      bcap::bstr(config_.machine), bcap::bstr(config_.option)}, &r, &failure))
  {
    return fail("Controller_Connect");
  }
  auto controller = handle_of(r);
  if (!controller) {return fail("Controller_Connect returned no handle");}
  controller_handle_ = *controller;
  if (!call(bcap::kControllerGetRobot, {bcap::ui4(controller_handle_),
      bcap::bstr(config_.robot_name), bcap::bstr("")}, &r, &failure))
  {
    return fail("Controller_GetRobot");
  }
  auto robot = handle_of(r);
  if (!robot) {return fail("Controller_GetRobot returned no handle");}
  if (!call(bcap::kRobotExecute, {bcap::ui4(*robot), bcap::bstr("GetRobotTypeName"),
      bcap::empty()}, &r, &failure))
  {
    return fail("GetRobotTypeName");
  }
  if (r.values.size() != 1 || r.values[0].vt != bcap::kBstr || r.values[0].array ||
    r.values[0].strings.size() != 1 || r.values[0].strings[0] != config_.robot_type_name)
  {
    return fail("The controller is not \"" + config_.robot_type_name + "\". Not using its IO.");
  }
  // Kept for the power requests (TakeArm, Motor, MotionPreparation), released at cleanup.
  robot_handle_ = *robot;
  robot_handle_held_ = true;
  RCLCPP_INFO(logger_, "IO connected: %s", config_.robot_type_name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaIo::on_activate(const rclcpp_lifecycle::State &)
{
  if (faulted_ || !link_.is_open() || !board_) {
    RCLCPP_ERROR(logger_, "Not activating the IO: %s", faulted_ ? fault_.c_str() :
      "not connected");
    return CallbackReturn::FAILURE;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // A request written while inactive is skipped, and answered as never started.
    if (std::isfinite(seq_command_) && seq_command_ > done_seq_) {
      done_seq_ = seq_command_;
      done_ = Outcome{IoResult::kCancelled, kNan};
    }
    pending_.reset();
    running_ = true;
    motor_on_ = error_count_ = error_code_ = kNan;  // read again before it is said
  }
  // The outputs are read again before the arm may enter (the worker's first state read).
  // An output that read back different stays so until it is written right.
  outputs_checked_ = false;
  board_->io_unsettled = true;
  last_seq_seen_ = std::max(seq_command_, done_state_);
  if (!std::isfinite(last_seq_seen_)) {last_seq_seen_ = 0.0;}
  worker_ = std::thread([this] {worker_loop();});
  return CallbackReturn::SUCCESS;
}

void CobottaIo::end_worker()
{
  {
    std::lock_guard<std::mutex> sending(send_mutex_);  // not in the middle of writing an output
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
    // Unknown from the moment it stops (settle() looks at running_ under the same lock).
    if (board_ && owns_io_) {board_->io_unsettled = true;}
  }
  wake_.notify_all();
  if (worker_.joinable()) {worker_.join();}
}

CallbackReturn CobottaIo::on_deactivate(const rclcpp_lifecycle::State &)
{
  end_worker();
  // Not read while inactive: the outputs and the state are not known until read again.
  if (board_ && owns_io_) {board_->io_unsettled = true;}
  std::lock_guard<std::mutex> lock(mutex_);
  motor_on_ = error_count_ = error_code_ = kNan;
  if (pending_) {
    done_seq_ = pending_->seq;
    done_ = Outcome{IoResult::kCancelled, kNan};
    pending_.reset();
  }
  return faulted_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
}

CallbackReturn CobottaIo::on_cleanup(const rclcpp_lifecycle::State &)
{
  end_worker();
  if (!faulted_ && link_.is_open()) {
    bcap::Reply r;
    IoResult failure = IoResult::kNone;
    if (robot_handle_held_ && call(bcap::kRobotRelease, {bcap::ui4(robot_handle_)}, &r, &failure)) {
      robot_handle_held_ = false;
    }
    if (!faulted_ && call(bcap::kControllerDisconnect, {bcap::ui4(controller_handle_)}, &r, &failure)) {
      call(bcap::kServiceStop, {}, &r, &failure);
    }
  }
  link_.close();
  return faulted_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
}

CallbackReturn CobottaIo::on_shutdown(const rclcpp_lifecycle::State & s)
{
  const auto deactivated = on_deactivate(s);
  const auto cleaned = on_cleanup(s);
  return deactivated == CallbackReturn::SUCCESS ? cleaned : deactivated;
}

CallbackReturn CobottaIo::on_error(const rclcpp_lifecycle::State &)
{
  end_worker();
  link_.close();
  if (board_ && owns_io_) {board_->io_busy = false;}
  return CallbackReturn::SUCCESS;
}

void CobottaIo::lose(const std::string & why)
{
  // The board's fault first of all (before logging and closing): the arm and the hand stop sending
  // as soon as they look.
  if (board_) {board_->fault_io(why);}
  RCLCPP_ERROR(logger_, "FAULT: %s: whether an IO command is still queued in the controller is "
    "unknown. A person looks, power-cycles the controller and starts the driver again.",
    why.c_str());
  link_.close();
  faulted_ = true;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fault_.empty()) {fault_ = why;}
    // What was read before is not the state any more.
    motor_on_ = error_count_ = error_code_ = kNan;
  }
}

return_type CobottaIo::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  done_state_ = done_seq_;
  result_state_ = static_cast<double>(done_.result);
  value_state_ = done_.value;
  motor_state_ = motor_on_;
  error_count_state_ = error_count_;
  error_code_state_ = error_code_;
  reading_state_ = readings_;
  faulted_state_ = faulted_ ? 1.0 : 0.0;
  return faulted_ ? return_type::ERROR : return_type::OK;
}

return_type CobottaIo::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!new_seq(seq_command_, last_seq_seen_)) {return return_type::OK;}
  last_seq_seen_ = seq_command_;
  // Exactly 1 to 5 (2.5 is not a write; NaN and the like are not cast).
  int kind = 0;
  for (int k : {kRead, kWrite, kEnable, kDisable, kClearError}) {
    if (kind_command_ == static_cast<double>(k)) {kind = k;}
  }
  Request r{seq_command_, kind, number_command_, value_command_};
  bool wake = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (faulted_) {
      done_seq_ = r.seq;
      done_ = Outcome{IoResult::kNoAnswer, kNan};
    } else if (request_running_ || pending_) {
      done_seq_ = r.seq;
      done_ = Outcome{IoResult::kBusy, kNan};
    } else {
      pending_ = r;
      wake = true;
    }
  }
  if (wake) {wake_.notify_all();}
  return faulted_ ? return_type::ERROR : return_type::OK;
}

std::optional<bool> CobottaIo::get_io(int number, IoResult * failure)
{
  // The variable's name is made here from a checked whole number: no other name is ever asked.
  bcap::Reply r;
  if (!call(bcap::kControllerGetVariable, {bcap::ui4(controller_handle_),
      bcap::bstr("IO" + std::to_string(number)), bcap::bstr("")}, &r, failure))
  {
    return std::nullopt;
  }
  auto variable = handle_of(r);
  if (!variable) {
    *failure = IoResult::kRefused;
    return std::nullopt;
  }
  std::optional<bool> value;
  if (call(bcap::kVariableGetValue, {bcap::ui4(*variable)}, &r, failure)) {
    if (r.values.size() == 1 && !r.values[0].array && r.values[0].vt == bcap::kBool &&
      r.values[0].numbers.size() == 1)
    {
      value = r.values[0].numbers[0] != 0.0;
    } else {
      *failure = IoResult::kRefused;  // not one BOOL
    }
  }
  if (!faulted_) {
    IoResult ignored = IoResult::kNone;
    call(bcap::kVariableRelease, {bcap::ui4(*variable)}, &r, &ignored);
  }
  if (faulted_) {
    *failure = IoResult::kNoAnswer;
    return std::nullopt;
  }
  return value;
}

CobottaIo::Outcome CobottaIo::run_power(const Request & request)
{
  if (config_.power_timeout_ms <= 0) {return Outcome{IoResult::kNotAllowed, kNan};}
  // Said first, then the arm looked at (the arm does the same the other way round before TakeArm):
  // nothing here is sent while the arm component holds, or is taking, the controller's arm.
  board_->power_busy = true;
  struct NotBusy
  {
    Board * board;
    ~NotBusy() {board->power_busy = false;}
  } not_busy{board_.get()};
  if (board_->arm_taken) {return Outcome{IoResult::kArmTaken, kNan};}
  if (!robot_handle_held_) {return Outcome{IoResult::kRefused, kNan};}
  // NOT WHILE THE HAND MAY BE MOVING (Codex, PR #7 round 1): a registered hand only while its reads
  // keep coming, it says it is settled, and it has not faulted. MotionPreparation and Motor may move
  // the arm; the hand's own request is not raced.
  if (board_->hand_registered &&
    (board_->hand_unsettled || board_->hand_faulted() || steady_ns() >= board_->hand_fresh_until_ns))
  {
    return Outcome{IoResult::kBusy, kNan};
  }
  const int timeout = config_.power_timeout_ms;
  bcap::Reply r;
  IoResult failure = IoResult::kNone;
  auto robot = [&](const char * command, const bcap::Value & arg) {
      RCLCPP_INFO(logger_, "power request %.0f: %s", request.seq, command);
      return call(bcap::kRobotExecute, {bcap::ui4(robot_handle_), bcap::bstr(command), arg}, &r,
               &failure, timeout);
    };
  auto controller = [&](const char * command) {
      RCLCPP_INFO(logger_, "power request %.0f: %s", request.seq, command);
      return call(bcap::kControllerExecute, {bcap::ui4(controller_handle_), bcap::bstr(command),
          bcap::bstr("")}, &r, &failure, timeout);
    };
  bool sent = true;
  {
    // One step with the last look: a deactivation (end_worker) before it means nothing is sent.
    std::lock_guard<std::mutex> sending(send_mutex_);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!running_) {return Outcome{IoResult::kCancelled, kNan};}
    }
    if (board_->arm_taken) {return Outcome{IoResult::kArmTaken, kNan};}
    if (request.kind == kClearError) {
      sent = controller("ManualResetPreparation") && controller("ClearError");
    } else {
      const bool on = request.kind == kEnable;
      if (on) {
        // As quantumbeam/cobotta-by-python's motion_preparation (before TakeArm, as its
        // auto_calibration does).
        sent = robot("ManualResetPreparation", bcap::bstr("")) &&
          robot("MotionPreparation", bcap::bstr(""));
      }
      // THE HAND LOOKED AT AGAIN before the arm is taken (Codex, PR #7 round 3): MotionPreparation
      // may take seconds, and the hand's reads may stop or fault meanwhile. Nothing more is sent.
      const bool hand_ok = !board_->hand_registered ||
        (!board_->hand_unsettled && !board_->hand_faulted() &&
        steady_ns() < board_->hand_fresh_until_ns);
      if (sent && !hand_ok) {
        sent = false;
        failure = IoResult::kRefused;
        RCLCPP_WARN(logger_, "power request %.0f: the hand is not settled, read or healthy after "
          "MotionPreparation; TakeArm and Motor are not sent", request.seq);
      }
      if (sent && robot("TakeArm", bcap::i4_array({0, 1}))) {
        sent = robot("Motor", bcap::i4_array({on ? 1 : 0, 0}));
        const IoResult motor_failure = failure;
        // Given back whatever Motor answered (unless the link is gone): the arm takes it next.
        if (!faulted_ && !robot("GiveArm", bcap::empty())) {
          // LATCHED (Codex, PR #7 round 1): the IO still holds the controller's arm, and nothing
          // here says when it lets go. The driver stops; a person looks and starts it again.
          lose("power request: GiveArm was refused after Motor: the controller's arm is still "
            "held by the IO's connection");
          sent = false;
        } else if (!sent) {
          failure = motor_failure;
        }
      } else {
        sent = false;
      }
    }
  }
  if (faulted_) {return Outcome{IoResult::kNoAnswer, kNan};}
  if (!sent) {return Outcome{failure == IoResult::kNone ? IoResult::kRefused : failure, kNan};}
  // Said from the controller's state read after, not from the answers.
  read_state();
  if (faulted_) {return Outcome{IoResult::kNoAnswer, kNan};}
  double motor, count;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    motor = motor_on_;
    count = error_count_;
  }
  bool shown = false;
  double value = kNan;
  if (request.kind == kEnable) {
    shown = motor == 1.0 && count == 0.0;
    value = motor;
  } else if (request.kind == kDisable) {
    shown = motor == 0.0;
    value = motor;
  } else {
    shown = count == 0.0;
    value = count;
  }
  RCLCPP_INFO(logger_, "power request %.0f: read after: motor_on %.0f, error_count %.0f",
    request.seq, motor, count);
  return Outcome{shown ? IoResult::kDone : IoResult::kNotConfirmed, value};
}

CobottaIo::Outcome CobottaIo::run(const Request & request)
{
  if (request.kind == kEnable || request.kind == kDisable || request.kind == kClearError) {
    return run_power(request);
  }
  const Outcome invalid{IoResult::kInvalid, kNan};
  if (!std::isfinite(request.number) || request.number != std::floor(request.number) ||
    request.number < 0 || request.number > kLargestIoNumber)
  {
    return invalid;
  }
  const int number = static_cast<int>(request.number);
  IoResult failure = IoResult::kNone;
  if (request.kind == kRead) {
    auto v = get_io(number, &failure);
    if (!v) {return Outcome{failure, kNan};}
    return Outcome{IoResult::kDone, *v ? 1.0 : 0.0};
  }
  if (request.kind != kWrite) {return invalid;}
  if (request.value != 0.0 && request.value != 1.0) {return invalid;}
  if (std::find(config_.writable_outputs.begin(), config_.writable_outputs.end(), number) ==
    config_.writable_outputs.end())
  {
    return Outcome{IoResult::kNotAllowed, kNan};
  }
  // Said first, then the arm looked at (the arm does the same the other way round): the arm does
  // not enter slave mode while this output is written and read back.
  if (!outputs_checked_) {return Outcome{IoResult::kNotReady, kNan};}
  board_->io_busy = true;
  struct NotBusy
  {
    Board * board;
    ~NotBusy() {board->io_busy = false;}
  } not_busy{board_.get()};
  if (!board_->arm_present || !board_->arm_held || steady_ns() >= board_->arm_held_until_ns) {
    return Outcome{IoResult::kArmNotHeld, kNan};
  }
  bcap::Reply r;
  if (!call(bcap::kControllerGetVariable, {bcap::ui4(controller_handle_),
      bcap::bstr("IO" + std::to_string(number)), bcap::bstr("")}, &r, &failure))
  {
    return Outcome{failure, kNan};
  }
  auto variable = handle_of(r);
  if (!variable) {return Outcome{IoResult::kRefused, kNan};}
  const bool want = request.value == 1.0;
  auto release = [&]() {
      if (faulted_) {return;}
      IoResult ignored = IoResult::kNone;
      call(bcap::kVariableRelease, {bcap::ui4(*variable)}, &r, &ignored);
    };
  // The arm looked at again right before writing (it may have faulted or stopped vouching while
  // the variable was asked for).
  bool put = false;
  {
    // Writing is one step with the last look: a deactivation (end_worker) before it means the
    // output is never written.
    std::lock_guard<std::mutex> sending(send_mutex_);
    bool running;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      running = running_;
    }
    if (!running) {
      release();
      return Outcome{IoResult::kCancelled, kNan};
    }
    if (!board_->arm_present || !board_->arm_held || steady_ns() >= board_->arm_held_until_ns ||
      board_->hand_faulted())
    {
      release();
      return Outcome{IoResult::kArmNotHeld, kNan};
    }
    RCLCPP_INFO(logger_, "IO request %.0f: writing IO%d = %d", request.seq, number, want ? 1 : 0);
    put = call(bcap::kVariablePutValue, {bcap::ui4(*variable), bcap::boolean(want)}, &r, &failure);
  }
  if (!put) {
    release();
    if (faulted_) {return Outcome{IoResult::kNoAnswer, kNan};}
    return Outcome{failure, kNan};
  }
  Outcome out{IoResult::kUnconfirmed, kNan};
  if (call(bcap::kVariableGetValue, {bcap::ui4(*variable)}, &r, &failure) &&
    r.values.size() == 1 && !r.values[0].array && r.values[0].vt == bcap::kBool &&
    r.values[0].numbers.size() == 1)
  {
    const bool read_back = r.values[0].numbers[0] != 0.0;
    out = Outcome{read_back == want ? IoResult::kDone : IoResult::kMismatch,
      read_back ? 1.0 : 0.0};
  } else if (!faulted_) {
    // Written, and what the output is now is not known: latched like a lost answer (the arm does
    // not enter slave mode on an output nobody read back).
    lose("IO" + std::to_string(number) + " was written but could not be read back");
  }
  release();
  if (faulted_ && out.result != IoResult::kUnconfirmed) {return Outcome{IoResult::kNoAnswer, kNan};}
  // A different read back keeps the arm out until this output is written and read back right.
  {
    std::lock_guard<std::mutex> lock(board_->io_mutex);
    if (out.result == IoResult::kMismatch) {board_->io_mismatched.insert(number);}
    if (out.result == IoResult::kDone) {board_->io_mismatched.erase(number);}
  }
  settle();  // before io_busy comes down
  RCLCPP_INFO(logger_, "IO request %.0f: result %d, read back %.0f", request.seq,
    static_cast<int>(out.result), out.value);
  return out;
}

void CobottaIo::settle()
{
  std::lock_guard<std::mutex> running(mutex_);
  std::lock_guard<std::mutex> lock(board_->io_mutex);
  board_->io_unsettled = !running_ || !outputs_checked_ || !board_->io_mismatched.empty();
}

void CobottaIo::read_state()
{
  if (!outputs_checked_) {
    // Every writable output read once (what a write before this process left is not known).
    bool all = true;
    for (int number : config_.writable_outputs) {
      IoResult failure = IoResult::kNone;
      auto v = get_io(number, &failure);
      if (faulted_) {return;}
      if (!v) {
        all = false;
        break;
      }
      RCLCPP_INFO(logger_, "IO%d reads %d at activation", number, *v ? 1 : 0);
    }
    outputs_checked_ = all;
  }
  settle();
  bcap::Reply r;
  IoResult failure = IoResult::kNone;
  double motor = kNan, count = kNan, code = kNan;
  if (call(bcap::kControllerExecute, {bcap::ui4(controller_handle_),
      bcap::bstr(kMotorStateCommand), bcap::empty()}, &r, &failure))
  {
    if (auto word = one_whole(r)) {
      motor = ((static_cast<std::int64_t>(*word) >> kMotorStateBit) & 1) ? 1.0 : 0.0;
    }
  }
  if (faulted_) {return;}
  if (call(bcap::kControllerExecute, {bcap::ui4(controller_handle_),
      bcap::bstr(kErrorCountCommand), bcap::empty()}, &r, &failure))
  {
    if (auto n = one_whole(r); n && *n >= 0) {count = *n;}
  }
  if (faulted_) {return;}
  if (count == 0.0) {
    code = 0.0;
  } else if (count > 0.0 &&
    call(bcap::kControllerExecute, {bcap::ui4(controller_handle_), bcap::bstr(kErrorInfoCommand),
      bcap::i4(0)}, &r, &failure))
  {
    if (auto n = first_number(r)) {code = *n;}
  }
  if (faulted_) {return;}
  double previous_code;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    previous_code = error_code_;
    motor_on_ = motor;
    error_count_ = count;
    error_code_ = code;
    readings_ += 1.0;
  }
  // A new error: its text in the log (the number goes out on the GPIO; text cannot).
  if (std::isfinite(code) && code != 0.0 && code != previous_code) {
    std::string text = "(no description)";
    if (call(bcap::kControllerExecute, {bcap::ui4(controller_handle_),
        bcap::bstr(kErrorDescriptionCommand),
        bcap::i4(static_cast<std::int32_t>(static_cast<std::uint32_t>(static_cast<std::int64_t>(code))))}, &r,
        &failure) && r.values.size() == 1 && r.values[0].vt == bcap::kBstr &&
      !r.values[0].strings.empty())
    {
      text = r.values[0].strings[0];
    }
    RCLCPP_WARN(logger_, "Controller error %s: %s",
      bcap::hresult_text(static_cast<std::int32_t>(static_cast<std::uint32_t>(
        static_cast<std::int64_t>(code)))).c_str(), text.c_str());
  }
}

void CobottaIo::worker_loop()
{
  auto next_state = Clock::now();
  std::unique_lock<std::mutex> lock(mutex_);
  while (running_ && !faulted_) {
    wake_.wait_until(lock, next_state, [&] {return !running_ || pending_.has_value();});
    if (!running_) {break;}
    // A due state read comes before the next request (requests one after another do not starve it).
    if (pending_ && Clock::now() < next_state) {
      const Request request = *pending_;
      pending_.reset();
      request_running_ = true;
      lock.unlock();
      const Outcome o = run(request);
      lock.lock();
      request_running_ = false;
      if (request.seq > done_seq_) {
        done_seq_ = request.seq;
        done_ = o;
      }
      continue;
    }
    if (Clock::now() < next_state) {continue;}
    lock.unlock();
    read_state();
    if (!faulted_) {
      // The arm believes the IO while its reads keep coming (three periods and some).
      board_->io_fresh_until_ns = steady_ns() +
        (3LL * config_.state_period_ms + 500LL) * 1000000LL;
    }
    lock.lock();
    next_state = Clock::now() + std::chrono::milliseconds(config_.state_period_ms);
  }
  // Faulted or deactivated: what waits is answered (never started), and this thread ends.
  if (pending_) {
    done_seq_ = pending_->seq;
    done_ = Outcome{faulted_ ? IoResult::kNoAnswer : IoResult::kCancelled, kNan};
    pending_.reset();
  }
}

}  // namespace cobotta_driver

PLUGINLIB_EXPORT_CLASS(cobotta_driver::CobottaIo, hardware_interface::SystemInterface)
