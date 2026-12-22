#include "cobotta_driver/cobotta_system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace cobotta_driver
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
constexpr double kPi = 3.14159265358979323846;
double deg_to_rad(double deg) {return deg * kPi / 180.0;}
double rad_to_deg(double rad) {return rad * 180.0 / kPi;}
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

// slave mode: synchronous, wait for the cycle, joint commands (DensoRobot::SLVMODE_*).
constexpr std::int32_t kSlaveModeSyncJoint = 0x0202;
constexpr std::int32_t kSlaveModeOff = 0;
constexpr std::int32_t kSendFormatNone = 0;
constexpr std::int32_t kRecvFormatJoint = 0x0002;
constexpr const char * kGpio = "arm";

// One finite whole number in [lowest, highest] from a reply, or nullopt. Checked before any
// conversion to an integer (a NaN or an infinity converted is undefined).
std::optional<double> one_whole(const bcap::Reply & reply, double lowest, double highest)
{
  if (reply.values.size() != 1) {return std::nullopt;}
  // An integer scalar only: a BOOL FALSE or a real is not taken for a count, a word or a handle.
  const auto & value = reply.values[0];
  if (value.array || (value.vt != bcap::kI2 && value.vt != bcap::kI4 && value.vt != bcap::kUi1 &&
    value.vt != bcap::kUi2 && value.vt != bcap::kUi4))
  {
    return std::nullopt;
  }
  auto n = bcap::numbers_of(reply.values[0]);
  if (!n || n->size() != 1) {return std::nullopt;}
  const double v = (*n)[0];
  if (!std::isfinite(v) || v != std::floor(v) || v < lowest || v > highest) {return std::nullopt;}
  return v;
}
}  // namespace

CobottaSystem::~CobottaSystem()
{
  // Gone: the hand of the same COBOTTA must not take this arm for held any more.
  if (board_) {
    board_->arm_held = false;
    board_->arm_present = false;
  }
  if (connected_ && !faulted_) {
    std::string ignored;
    finish_in_flight_blocking(&ignored);
    if (mode_ == Mode::kSlave || mode_ == Mode::kLeaving || mode_ == Mode::kEntering) {
      bcap::Reply r;
      std::string why;
      robot_execute("slvChangeMode", bcap::i4(kSlaveModeOff), &r, &why);
    }
  }
  link_.close();
}

bool CobottaSystem::call(
  std::int32_t func, const std::vector<bcap::Value> & args, bcap::Reply * reply,
  std::string * why)
{
  if (!link_.call(func, args, config_.call_timeout_ms, reply, why)) {return false;}
  if (bcap::failed(reply->hresult)) {
    *why = "the controller answered " + bcap::hresult_text(reply->hresult);
    return false;
  }
  return true;
}

bool CobottaSystem::robot_execute(
  const std::string & command, const bcap::Value & arg, bcap::Reply * reply, std::string * why)
{
  if (!call(bcap::kRobotExecute, {bcap::ui4(robot_handle_), bcap::bstr(command), arg}, reply,
    why))
  {
    *why = command + ": " + *why;
    return false;
  }
  return true;
}

bool CobottaSystem::controller_execute(
  const std::string & command, bcap::Reply * reply, std::string * why)
{
  if (!call(bcap::kControllerExecute,
    {bcap::ui4(controller_handle_), bcap::bstr(command), bcap::empty()}, reply, why))
  {
    *why = command + ": " + *why;
    return false;
  }
  return true;
}

std::optional<Joints> CobottaSystem::joints_of(const bcap::Reply & reply, std::string * why)
{
  if (reply.values.size() != 1) {
    *why = "the joint answer has " + std::to_string(reply.values.size()) + " values";
    return std::nullopt;
  }
  // Joint angles come as an array of doubles (or floats): a BOOL or integer array of the right
  // length is not taken for angles.
  const auto & v = reply.values[0];
  if (!v.array || (v.vt != bcap::kR8 && v.vt != bcap::kR4)) {
    *why = "the joint answer is not an array of reals (VARIANT type " + std::to_string(v.vt) +
      ")";
    return std::nullopt;
  }
  auto numbers = bcap::numbers_of(v);
  if (!numbers || numbers->size() != config_.joint_values) {
    *why = "the joint answer does not carry " + std::to_string(config_.joint_values) +
      " numbers";
    return std::nullopt;
  }
  Joints out{};
  for (std::size_t i = 0; i < kArmJoints; ++i) {out[i] = deg_to_rad((*numbers)[i]);}
  for (double v : *numbers) {
    if (!std::isfinite(v)) {
      *why = "the joint answer is not finite";
      return std::nullopt;
    }
  }
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    if (out[i] < config_.min_rad[i] || out[i] > config_.max_rad[i]) {
      *why = "joint " + std::to_string(i + 1) + " reads " + std::to_string(out[i]) +
        " rad, outside its limits";
      return std::nullopt;
    }
  }
  extra_values_.assign(numbers->begin() + kArmJoints, numbers->end());
  return out;
}

bool CobottaSystem::motors_on(const bcap::Reply & reply, std::string * why) const
{
  auto n = one_whole(reply, -2147483648.0, 4294967295.0);
  if (!n) {
    *why = std::string(kMotorStateCommand) + " did not answer one 32-bit whole number";
    return false;
  }
  const auto word = static_cast<std::int64_t>(*n);
  if (((word >> kMotorStateBit) & 1) == 0) {
    *why = "the motors are off: turn them on at the pendant";
    return false;
  }
  return true;
}

std::optional<double> CobottaSystem::error_count(const bcap::Reply & reply, std::string * why)
const
{
  auto n = one_whole(reply, 0.0, 1e9);
  if (!n) {
    *why = std::string(kErrorCountCommand) + " did not answer a count";
    return std::nullopt;
  }
  return n;
}

CallbackReturn CobottaSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger("CobottaSystem." + info.name);
  std::string why;
  auto parsed = parse_config(info, &why);
  if (!parsed) {
    RCLCPP_FATAL(logger_, "Refusing to load: %s", why.c_str());
    return CallbackReturn::ERROR;
  }
  config_ = *parsed;
  bool gpio = false;
  for (const auto & g : info.gpios) {gpio = gpio || g.name == kGpio;}
  if (!gpio) {
    RCLCPP_FATAL(logger_, "Refusing to load: the description has no <gpio name=\"arm\">");
    return CallbackReturn::ERROR;
  }
  position_states_rad_.fill(kNan);
  position_commands_rad_.fill(kNan);
  resume_start_rad_.fill(kNan);
  RCLCPP_INFO(logger_, "COBOTTA at %s:%u", config_.robot_ip.c_str(), config_.port);
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> CobottaSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_states_rad_[i]);
  }
  out.emplace_back(kGpio, "held", &held_state_);
  out.emplace_back(kGpio, "faulted", &faulted_state_);
  out.emplace_back(kGpio, "hold_done", &hold_done_state_);
  out.emplace_back(kGpio, "still_held", &still_held_state_);
  return out;
}

std::vector<hardware_interface::CommandInterface> CobottaSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_commands_rad_[i]);
  }
  out.emplace_back(kGpio, "hold_request", &hold_request_);
  out.emplace_back(kGpio, "resume_request", &resume_request_);
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    out.emplace_back(kGpio, "resume_start_" + std::to_string(i + 1), &resume_start_rad_[i]);
  }
  return out;
}

CallbackReturn CobottaSystem::on_configure(const rclcpp_lifecycle::State &)
{
  if (faulted_) {
    RCLCPP_ERROR(logger_, "This driver faulted (%s): start it again", fault_.c_str());
    return CallbackReturn::FAILURE;
  }
  std::string why;
  if (!link_.connect(config_.robot_ip, config_.port, config_.connect_timeout_ms, &why)) {
    RCLCPP_ERROR(logger_, "b-CAP %s:%u: %s", config_.robot_ip.c_str(), config_.port,
      why.c_str());
    return CallbackReturn::FAILURE;
  }
  bcap::Reply r;
  auto fail = [&](const std::string & what) {
      // An answer lost after something was sent (the link is gone): latched, like in the cycle.
      if (!link_.is_open()) {
        raise_fault("configuring: " + what);
        return CallbackReturn::ERROR;
      }
      RCLCPP_ERROR(logger_, "%s", what.c_str());
      link_.close();
      return CallbackReturn::FAILURE;
    };
  if (!call(bcap::kServiceStart, {bcap::bstr("")}, &r, &why)) {
    return fail("Service_Start: " + why);
  }
  if (!call(bcap::kControllerConnect, {bcap::bstr(""), bcap::bstr(config_.provider),
      bcap::bstr(config_.machine), bcap::bstr(config_.option)}, &r, &why))
  {
    return fail("Controller_Connect: " + why);
  }
  auto handle = one_whole(r, 0.0, 4294967295.0);
  if (!handle) {return fail("Controller_Connect returned no handle");}
  controller_handle_ = static_cast<std::uint32_t>(*handle);
  if (!call(bcap::kControllerGetRobot, {bcap::ui4(controller_handle_),
      bcap::bstr(config_.robot_name), bcap::bstr("")}, &r, &why))
  {
    return fail("Controller_GetRobot: " + why);
  }
  handle = one_whole(r, 0.0, 4294967295.0);
  if (!handle) {return fail("Controller_GetRobot returned no handle");}
  robot_handle_ = static_cast<std::uint32_t>(*handle);
  connected_ = true;
  // What it says it is: the model only (design §4: the unit and the firmware are not read).
  if (!robot_execute("GetRobotTypeName", bcap::empty(), &r, &why)) {return fail(why);}
  if (r.values.size() != 1 || r.values[0].vt != bcap::kBstr || r.values[0].strings.size() != 1) {
    return fail("GetRobotTypeName did not answer one string");
  }
  if (r.values[0].strings[0] != config_.robot_type_name) {
    return fail("The controller says it is \"" + r.values[0].strings[0] + "\", not \"" +
             config_.robot_type_name + "\". Not driving it.");
  }
  board_ = board_for(config_.robot_ip, config_.port);
  board_->arm_held = false;  // not before it is active, held and read still
  board_->arm_present = true;
  RCLCPP_INFO(logger_, "Connected: %s", config_.robot_type_name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (!faulted_ && connected_ && link_.is_open()) {
    bcap::Reply r;
    std::string why;
    if (!call(bcap::kRobotRelease, {bcap::ui4(robot_handle_)}, &r, &why) ||
      !call(bcap::kControllerDisconnect, {bcap::ui4(controller_handle_)}, &r, &why) ||
      !call(bcap::kServiceStop, {}, &r, &why))
    {
      raise_fault("cleaning up: " + why);
    }
  }
  if (board_) {
    board_->arm_present = false;
    board_->arm_held = false;
  }
  connected_ = false;
  link_.close();
  position_states_rad_.fill(kNan);
  return faulted_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
}

CallbackReturn CobottaSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (faulted_ || !connected_ || !link_.is_open()) {
    RCLCPP_ERROR(logger_, "Not activating: %s", faulted_ ? fault_.c_str() : "not connected");
    return CallbackReturn::FAILURE;
  }
  bcap::Reply r;
  std::string why;
  auto refuse = [&](const std::string & what) {
      // An answer lost on the way (the link is gone): whether TakeArm or slvChangeMode took
      // effect is unknown. A fault, latched, like one in the cycle. A plain refusal otherwise.
      if (!link_.is_open()) {
        raise_fault("activating: " + what + ": whether the controller acted on it is unknown");
        return CallbackReturn::ERROR;
      }
      RCLCPP_ERROR(logger_, "Not activating: %s", what.c_str());
      // The arm taken already is given back; if that is not confirmed, a fault.
      if (arm_taken_) {
        bcap::Reply g;
        std::string gwhy;
        if (!robot_execute("GiveArm", bcap::empty(), &g, &gwhy)) {
          raise_fault("activating failed and the arm was not given back: " + gwhy);
          return CallbackReturn::ERROR;
        }
        arm_taken_ = false;
      }
      // Not holding the controller's arm: the IO's power requests may run again.
      if (board_) {board_->arm_taken = false;}
      return CallbackReturn::FAILURE;
    };
  // Said first, then the IO looked at (CobottaIo does the same the other way round): no power
  // request (Motor, MotionPreparation, ClearError) runs while this arm takes and holds the arm.
  // Before the motors and errors are read (Codex, PR #7 round 1): a power request that ended
  // between that read and TakeArm would otherwise go unseen.
  if (board_) {
    board_->arm_taken = true;
    if (board_->power_busy) {
      return refuse("a power request (motors, error clearing) is running on the IO's connection");
    }
    // An IO or a hand that lost an answer (a power request's among them) is not started over.
    if (board_->io_faulted() || board_->hand_faulted()) {
      return refuse("the IO or the hand of this COBOTTA has faulted: " +
               (board_->io_faulted() ? board_->io_fault() : board_->hand_fault()));
    }
  }
  // Read, never switched or cleared (design §2, §4).
  if (!controller_execute(kMotorStateCommand, &r, &why)) {return refuse(why);}
  if (!motors_on(r, &why)) {return refuse(why);}
  if (!controller_execute(kErrorCountCommand, &r, &why)) {return refuse(why);}
  auto errors = error_count(r, &why);
  if (!errors) {return refuse(why);}
  if (*errors > 0) {
    return refuse("the controller holds an error: clear it at the pendant (it is not cleared "
             "from here)");
  }
  if (!robot_execute("TakeArm", bcap::i4_array({0, 1}), &r, &why)) {return refuse(why);}
  arm_taken_ = true;
  if (!robot_execute("CurJnt", bcap::empty(), &r, &why)) {return refuse(why);}
  auto reading = joints_of(r, &why);
  if (!reading) {return refuse("CurJnt: " + why);}
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    if ((*reading)[i] < config_.min_rad[i] || (*reading)[i] > config_.max_rad[i]) {
      return refuse("joint " + std::to_string(i + 1) + " is outside its limits now");
    }
  }
  // Activated again (after a deactivate, which left slave mode): it starts held, and enters
  // only by the resume path, like after any stop. Only the first activation enters directly.
  // The hand moving, or not yet known to be still: it starts held too (board.hpp).
  const bool may_enter = !activated_before_ && hand_lets_enter();
  if (!robot_execute("slvSendFormat", bcap::i4(kSendFormatNone), &r, &why) ||
    !robot_execute("slvRecvFormat", bcap::i4(kRecvFormatJoint), &r, &why))
  {
    return refuse(why);
  }
  // Looked at again right before entering: the hand may have changed while the formats went out.
  const bool enter_now = may_enter && hand_lets_enter();
  if (enter_now && !robot_execute("slvChangeMode", bcap::i4(kSlaveModeSyncJoint), &r, &why)) {
    return refuse(why);
  }
  position_states_rad_ = *reading;
  position_commands_rad_ = *reading;
  last_sent_rad_ = *reading;
  last_reading_rad_ = *reading;
  last_reading_at_ = Clock::now();
  hold_request_seen_ = hold_request_;
  resume_request_seen_ = resume_request_;
  stop_inference_.reset();
  still_.reset();
  grant_.drop();
  hold_wanted_ = false;
  activated_before_ = true;
  held_command_rad_ = *reading;
  command_at_grant_rad_ = *reading;
  active_ = true;
  if (!enter_now) {
    become(Mode::kHeld);
    RCLCPP_INFO(logger_, "Activated again: held until the supervisor resumes");
    return CallbackReturn::SUCCESS;
  }
  become(Mode::kSlave);
  RCLCPP_INFO(logger_, "In slave mode");
  return CallbackReturn::SUCCESS;
}

bool CobottaSystem::finish_in_flight_blocking(std::string * why)
{
  if (!link_.in_flight()) {return true;}
  bcap::Reply r;
  const auto until = link_.sent_at() + std::chrono::milliseconds(config_.call_timeout_ms);
  const auto got = link_.poll(until, &r, why);
  const Ask ask = in_flight_;
  in_flight_ = Ask::kNone;
  if (got == BcapLink::Poll::kReply && Clock::now() <= until) {
    if (!bcap::failed(r.hresult)) {
      // A leave that completed here has left slave mode: not sent again.
      if (ask == Ask::kLeave) {become(Mode::kHeld);}
      return true;
    }
    *why = "it was refused: " + bcap::hresult_text(r.hresult);
    return false;
  }
  if (got == BcapLink::Poll::kReply) {*why = "the reply came after call_timeout_ms";}
  if (got == BcapLink::Poll::kWaiting) {*why = "no reply within call_timeout_ms";}
  link_.close();
  return false;
}

CallbackReturn CobottaSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  still_held_state_ = 0.0;
  if (board_) {board_->arm_held = false;}
  // Any failure on the way out is a fault like one in the cycle: latched, and this instance is
  // not configured or activated again (whether the arm left slave mode is not known).
  if (!faulted_ && link_.is_open()) {
    bcap::Reply r;
    std::string why;
    if (!finish_in_flight_blocking(&why)) {
      raise_fault("deactivating: the call in flight failed (" + why + ")");
    }
    if (!faulted_ && mode_ != Mode::kHeld && mode_ != Mode::kCheckMotor &&
      mode_ != Mode::kCheckErrors && mode_ != Mode::kCheckPosition)
    {
      if (!robot_execute("slvChangeMode", bcap::i4(kSlaveModeOff), &r, &why)) {
        raise_fault("deactivating: leaving slave mode failed: " + why);
      }
    }
    if (!faulted_ && arm_taken_) {
      if (!robot_execute("GiveArm", bcap::empty(), &r, &why)) {
        raise_fault("deactivating: " + why);
      }
    }
  }
  arm_taken_ = false;
  // Given back (or never taken): power requests may run. Faulted: whether it was given back is not
  // known, and the board keeps saying it is taken.
  if (board_ && !faulted_) {board_->arm_taken = false;}
  if (!faulted_) {become(Mode::kHeld);}
  position_states_rad_.fill(kNan);
  return faulted_ ? CallbackReturn::ERROR : CallbackReturn::SUCCESS;
}

CallbackReturn CobottaSystem::on_shutdown(const rclcpp_lifecycle::State & s)
{
  const auto deactivated = on_deactivate(s);
  const auto cleaned = on_cleanup(s);
  return deactivated == CallbackReturn::SUCCESS ? cleaned : deactivated;
}

CallbackReturn CobottaSystem::on_error(const rclcpp_lifecycle::State &)
{
  active_ = false;
  still_held_state_ = 0.0;
  if (board_) {board_->arm_held = false;}
  // The connection is already gone (raise_fault closed it). Nothing more is sent.
  link_.close();
  connected_ = false;
  position_states_rad_.fill(kNan);
  return CallbackReturn::SUCCESS;
}

void CobottaSystem::raise_fault(const std::string & why)
{
  if (!faulted_) {RCLCPP_ERROR(logger_, "FAULT: %s", why.c_str());}
  faulted_ = true;
  faulted_state_ = 1.0;
  held_state_ = 0.0;  // not known
  still_held_state_ = 0.0;
  if (board_) {board_->arm_held = false;}
  if (fault_.empty()) {fault_ = why;}
  link_.close();
  in_flight_ = Ask::kNone;
  position_states_rad_.fill(kNan);
}

void CobottaSystem::become(Mode mode)
{
  // Back to held, from anywhere (a refused motor, error or entry check, a hold, a stop): the
  // resume is used up. Entering again needs a new one from the supervisor.
  if (mode == Mode::kHeld) {grant_.drop();}
  mode_ = mode;
  sent_for_mode_ = false;
  // The hand may move only while the arm is held and nothing toward entering has started.
  // Never true here: post_held() says so once a fresh reading finds the held arm still.
  if (mode != Mode::kHeld) {
    still_held_state_ = 0.0;
    if (board_) {board_->arm_held = false;}
  }
  // 1 only where slave mode is known to be off: not while leaving or entering is in flight.
  held_state_ = mode == Mode::kHeld || mode == Mode::kCheckMotor || mode == Mode::kCheckErrors ||
    mode == Mode::kCheckPosition ? 1.0 : 0.0;
}

bool CobottaSystem::send(Ask ask)
{
  std::vector<bcap::Value> args;
  const auto rob = bcap::ui4(robot_handle_);
  const auto ctrl = bcap::ui4(controller_handle_);
  std::int32_t func = bcap::kRobotExecute;
  switch (ask) {
    case Ask::kSlvMove: {
        std::vector<double> deg;
        for (double v : position_commands_rad_) {deg.push_back(rad_to_deg(v));}
        deg.insert(deg.end(), extra_values_.begin(), extra_values_.end());
        args = {rob, bcap::bstr("slvMove"), bcap::r8_array(deg)};
        break;
      }
    case Ask::kCurJnt: args = {rob, bcap::bstr("CurJnt"), bcap::empty()}; break;
    case Ask::kLeave: args = {rob, bcap::bstr("slvChangeMode"), bcap::i4(kSlaveModeOff)}; break;
    case Ask::kEnter:
      args = {rob, bcap::bstr("slvChangeMode"), bcap::i4(kSlaveModeSyncJoint)};
      break;
    case Ask::kMotor:
      func = bcap::kControllerExecute;
      args = {ctrl, bcap::bstr(kMotorStateCommand), bcap::empty()};
      break;
    case Ask::kErrors:
      func = bcap::kControllerExecute;
      args = {ctrl, bcap::bstr(kErrorCountCommand), bcap::empty()};
      break;
    case Ask::kNone: return false;
  }
  std::string why;
  // In the cycle, sending may take at most the cycle's wait: a stalled send is a fault, not a
  // cycle that blocks for the whole communication deadline.
  if (!link_.send(func, args, std::max(1, config_.read_wait_ms), &why)) {
    raise_fault("sending: " + why);
    return false;
  }
  in_flight_ = ask;
  missed_cycle_ = false;
  return true;
}

void CobottaSystem::deliver(const Joints & reading)
{
  position_states_rad_ = reading;
  last_reading_rad_ = reading;
  last_reading_at_ = Clock::now();
  this_cycle_reading_ = reading;
  still_.add(last_reading_at_, reading);
}

void CobottaSystem::handle(const bcap::Reply & reply, bool * delivered)
{
  const Ask ask = in_flight_;
  in_flight_ = Ask::kNone;
  std::string why;
  switch (ask) {
    case Ask::kSlvMove:
    case Ask::kCurJnt: {
        if (bcap::failed(reply.hresult)) {
          raise_fault(std::string(ask == Ask::kSlvMove ? "slvMove" : "CurJnt") + " failed: " +
            bcap::hresult_text(reply.hresult) + " (the error is not cleared from here)");
          return;
        }
        auto reading = joints_of(reply, &why);
        if (!reading) {
          raise_fault(why);
          return;
        }
        // A slvMove sent before the stop began measures the arm from before it: not handed
        // out. What is handed out after a stop starts with the CurJnt read outside slave mode.
        if (ask == Ask::kSlvMove && mode_ != Mode::kSlave) {return;}
        // A reply that missed the cycle it was asked in is old by the time it is read: it
        // completes the call but is not handed out (design §4: fresh or NaN).
        if (missed_cycle_) {return;}
        deliver(*reading);
        *delivered = true;
        return;
      }
    case Ask::kLeave:
      if (bcap::failed(reply.hresult)) {
        raise_fault("leaving slave mode failed: " + bcap::hresult_text(reply.hresult));
        return;
      }
      become(Mode::kHeld);
      return;
    case Ask::kMotor:
      if (bcap::failed(reply.hresult) || !motors_on(reply, &why)) {
        RCLCPP_WARN(logger_, "Not entering slave mode: %s",
          why.empty() ? bcap::hresult_text(reply.hresult).c_str() : why.c_str());
        become(Mode::kHeld);
        return;
      }
      become(hold_wanted_ ? Mode::kHeld : Mode::kCheckErrors);
      return;
    case Ask::kErrors: {
        auto n = bcap::failed(reply.hresult) ? std::nullopt : error_count(reply, &why);
        if (!n || *n > 0) {
          RCLCPP_WARN(logger_, "Not entering slave mode: %s",
            n ? "the controller holds an error" : why.c_str());
          become(Mode::kHeld);
          return;
        }
        become(hold_wanted_ ? Mode::kHeld : Mode::kCheckPosition);
        return;
      }
    case Ask::kEnter:
      if (bcap::failed(reply.hresult)) {
        RCLCPP_WARN(logger_, "The controller refused slave mode: %s",
          bcap::hresult_text(reply.hresult).c_str());
        become(Mode::kHeld);
        return;
      }
      // Entered. Its first command is judged against where the arm is, and must still be the
      // granted start (write() checks before sending it).
      if (last_reading_rad_) {last_sent_rad_ = *last_reading_rad_;}
      stop_inference_.reset();
      if (hold_wanted_) {
        begin_leaving(position_commands_rad_);
      } else {
        become(Mode::kSlave);
        first_move_pending_ = true;
      }
      return;
    case Ask::kNone:
      return;
  }
}

return_type CobottaSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  this_cycle_reading_.reset();
  if (faulted_) {return return_type::ERROR;}
  if (board_ && board_->hand_faulted()) {
    // design §5: a lost hand answer stops the whole driver, the arm included.
    raise_fault("the hand lost an answer (" + board_->hand_fault() + ")");
    return return_type::ERROR;
  }
  if (board_ && board_->io_faulted()) {
    raise_fault("the IO lost an answer (" + board_->io_fault() + ")");
    return return_type::ERROR;
  }
  const auto now = Clock::now();
  bool delivered = false;
  if (!link_.in_flight() && mode_ == Mode::kHeld) {send(Ask::kCurJnt);}
  if (!faulted_ && link_.in_flight()) {
    bcap::Reply reply;
    std::string why;
    const auto call_deadline =
      link_.sent_at() + std::chrono::milliseconds(config_.call_timeout_ms);
    const auto until = std::min(now + std::chrono::milliseconds(config_.read_wait_ms),
        call_deadline);
    switch (link_.poll(until, &reply, &why)) {
      case BcapLink::Poll::kReply:
        // Taken after the cycle's deadline (the thread was late): completes the call, is not
        // handed out.
        if (Clock::now() > now + std::chrono::milliseconds(config_.read_wait_ms)) {
          missed_cycle_ = true;
        }
        // Past the communication deadline, a reply is not taken: the call already counts as
        // lost, whatever came back.
        if (Clock::now() > call_deadline) {
          raise_fault("the reply came after call_timeout_ms (" +
            std::to_string(config_.call_timeout_ms) + " ms): not taken");
          break;
        }
        handle(reply, &delivered);
        break;
      case BcapLink::Poll::kWaiting:
        missed_cycle_ = true;
        if (Clock::now() >= call_deadline) {
          raise_fault("no reply within call_timeout_ms (" + std::to_string(config_.call_timeout_ms) +
            " ms): whether the last command reached the arm is unknown");
        }
        break;
      case BcapLink::Poll::kFailed:
        raise_fault(why + ": whether the last command reached the arm is unknown");
        break;
    }
  }
  if (!delivered) {
    // The same measurement is never handed out twice (design §4).
    position_states_rad_.fill(kNan);
    still_.miss();
  }
  return faulted_ ? return_type::ERROR : return_type::OK;
}

void CobottaSystem::take_gpio_requests()
{
  if (hold_request_ != hold_request_seen_) {
    // A hold wins: a resume that changed in the same cycle is taken and thrown away. Only a
    // later resume can enter again.
    hold_request_seen_ = hold_request_;
    resume_request_seen_ = resume_request_;
    hold_wanted_ = true;
    if (std::isfinite(hold_request_)) {
      hold_pending_ = hold_request_;
      hold_taken_at_ = Clock::now();
    }
    grant_.drop();
    return;
  }
  if (!std::isfinite(resume_request_) || resume_request_ != std::floor(resume_request_)) {
    // Not a counter: no request, and any grant is gone (a NaN differs from itself and would
    // otherwise grant every cycle).
    if (grant_.granted()) {RCLCPP_WARN(logger_, "resume_request is not a whole number: ignored");}
    grant_.drop();
    return;
  }
  if (resume_request_ != resume_request_seen_) {
    resume_request_seen_ = resume_request_;
    grant_.drop();  // a new request replaces the old one, even when it is not valid itself
    if (all_finite(resume_start_rad_)) {
      grant_.grant(resume_start_rad_, Clock::now());
      // The command when the resume came: the new trajectory must change it (an old command
      // left in JTC does not start the arm).
      command_at_grant_rad_ = position_commands_rad_;
    } else {
      RCLCPP_WARN(logger_, "A resume without a finite start: ignored");
    }
  }
}

bool CobottaSystem::hand_lets_enter()
{
  if (!board_) {return !config_.with_hand && !config_.with_io;}
  auto hand_ok = [&] {
      if (config_.with_hand && !board_->hand_registered) {return false;}  // not configured yet
      if (config_.with_io && (!board_->io_registered || steady_ns() >= board_->io_fresh_until_ns)) {
        return false;  // not there, or its reads stopped coming
      }
      // A registered hand is believed only while its reads keep coming.
      if (board_->hand_registered && steady_ns() >= board_->hand_fresh_until_ns) {return false;}
      // Nor while an output is written and read back, nor after the IO lost an answer.
      return !board_->hand_faulted() && !board_->hand_unsettled && !board_->io_busy && !board_->io_unsettled &&
             !board_->io_faulted();
    };
  // A hand already busy or not known: refused without touching arm_held (a running hand reads
  // arm_held to know it may go on).
  if (!hand_ok()) {return false;}
  // Said first, then looked again (the hand does the same the other way round; seq_cst
  // atomics): the hand cannot start a move while this goes on to enter.
  board_->arm_held = false;
  return hand_ok();
}

void CobottaSystem::post_held(Clock::time_point now)
{
  const bool held_and_still = active_ && !faulted_ && mode_ == Mode::kHeld &&
    this_cycle_reading_.has_value() && still_.still(config_, now);
  if (board_) {
    if (held_and_still) {
      board_->arm_held_until_ns = steady_ns() + std::int64_t{config_.call_timeout_ms} * 1000000;
      board_->arm_held = true;
    } else {
      // Taken back before anything else; the time limit is renewed only for a held, still arm.
      board_->arm_held = false;
    }
  }
  still_held_state_ = held_and_still ? 1.0 : 0.0;
  // A hold is answered by a reading taken after it, with the arm held and still (not by the held
  // flag alone, and not by this cycle's reading, which came before the request was seen).
  if (hold_pending_ && held_and_still && last_reading_at_ > hold_taken_at_) {
    hold_done_state_ = *hold_pending_;
    hold_pending_.reset();
  }
}

bool CobottaSystem::command_new_since_resume(const Joints & command) const
{
  // Changed from the held command and from the command when the latest resume came (a resume
  // replacing another during the checks moves that point too).
  return largest_difference(command, held_command_rad_) > 1e-9 &&
         largest_difference(command, command_at_grant_rad_) > 1e-9;
}

void CobottaSystem::begin_leaving(const Joints & command)
{
  held_command_rad_ = command;
  grant_.drop();
  first_move_pending_ = false;
  // The still window is filled again from readings after the stop only.
  still_.reset();
  become(Mode::kLeaving);
}

return_type CobottaSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (faulted_) {return return_type::ERROR;}
  take_gpio_requests();
  const Joints command = position_commands_rad_;
  const auto now = Clock::now();
  switch (mode_) {
    case Mode::kSlave: {
        // No reading for longer than the communication deadline (every reply missing its
        // cycle): the arm is not driven blind. It stops, and needs a resume to go on.
        if (now - last_reading_at_ > std::chrono::milliseconds(config_.call_timeout_ms)) {
          RCLCPP_WARN(logger_, "No fresh reading for %d ms: stopping", config_.call_timeout_ms);
          begin_leaving(command);
          break;
        }
        // The first move after entering starts from the position read just before: it must
        // still be fresh (an entry answered late leaves it old).
        if (first_move_pending_ &&
          now - last_reading_at_ > std::chrono::duration<double>(config_.still_max_gap_s))
        {
          RCLCPP_WARN(logger_, "The position read before entering is no longer fresh: stopping");
          begin_leaving(command);
          break;
        }
        const bool inferred =
          stop_inference_.feed(command, this_cycle_reading_, config_.still_tolerance_rad);
        if (hold_wanted_ || inferred) {
          if (inferred) {RCLCPP_INFO(logger_, "The command holds the reading: stopping");}
          begin_leaving(command);
          break;
        }
        const std::string reason = judge_command(config_, command, last_sent_rad_);
        if (!reason.empty()) {
          raise_fault("not sending: " + reason);
          return return_type::ERROR;
        }
        // The reply to the last slvMove has not come within the cycle: this cycle is missed.
        if (link_.in_flight()) {break;}
        // The first move after entering: the grant is checked again here, at the moment the arm
        // would start (the command may have changed while the motors and errors were read).
        if (first_move_pending_ &&
          (!grant_.admits(config_, command, now) || !command_new_since_resume(command)))
        {
          RCLCPP_WARN(logger_, "The first command is not the granted start any more: stopping");
          begin_leaving(command);
          break;
        }
        if (board_ && (board_->hand_faulted() || board_->io_faulted())) {
          // Lost since read(): no further move (design §5).
          raise_fault(board_->hand_faulted() ? "the hand lost an answer (" + board_->hand_fault() + ")" :
            "the IO lost an answer (" + board_->io_fault() + ")");
          return return_type::ERROR;
        }
        if (send(Ask::kSlvMove)) {
          last_sent_rad_ = command;
          if (first_move_pending_) {
            first_move_pending_ = false;
            grant_.drop();  // used
          }
        }
        break;
      }
    case Mode::kHeld: {
        hold_wanted_ = false;
        const bool moved_from_hold = command_new_since_resume(command);
        if (!grant_.granted() || !moved_from_hold || !last_reading_rad_ || link_.in_flight()) {
          break;
        }
        if (!grant_.admits(config_, command, now)) {
          // Expired, or the command is not the start it was granted for.
          grant_.drop();
          break;
        }
        if (largest_difference(command, *last_reading_rad_) > config_.max_step_rad ||
          !still_.still(config_, now) || !this_cycle_reading_)
        {
          break;
        }
        // The grant is kept until the first slvMove, and checked again before entering and
        // before that move. Where the arm was still is kept: it must still be there when the
        // position is read again just before entering.
        still_at_rad_ = *this_cycle_reading_;
        if (!hand_lets_enter()) {
          break;  // the grant is kept: entering is tried again once the hand is settled
        }
        become(Mode::kCheckMotor);
        break;
      }
    case Mode::kCheckPosition: {
        // The position read once more, after the motors and errors: the arm must not have moved
        // since it was found still, and the command must be within a step of where it is.
        if (!sent_for_mode_ || link_.in_flight()) {break;}
        if (!this_cycle_reading_) {
          RCLCPP_WARN(logger_, "No fresh position before entering: not entering");
          grant_.drop();
          become(Mode::kHeld);
          break;
        }
        if (largest_difference(*this_cycle_reading_, still_at_rad_) > config_.still_tolerance_rad ||
          largest_difference(command, *this_cycle_reading_) > config_.max_step_rad ||
          !command_new_since_resume(command))
        {
          RCLCPP_WARN(logger_, "The arm moved while checking, or the command is too far: "
            "not entering");
          grant_.drop();
          become(Mode::kHeld);
          break;
        }
        become(Mode::kEntering);
        break;
      }
    case Mode::kLeaving:
    case Mode::kCheckMotor:
    case Mode::kCheckErrors:
    case Mode::kEntering:
      break;
  }
  if (faulted_) {return return_type::ERROR;}
  // The one request of a passing mode, once the link is free.
  if (!sent_for_mode_ && !link_.in_flight()) {
    Ask ask = Ask::kNone;
    if (mode_ == Mode::kLeaving) {ask = Ask::kLeave;}
    if (mode_ == Mode::kCheckMotor) {ask = Ask::kMotor;}
    if (mode_ == Mode::kCheckErrors) {ask = Ask::kErrors;}
    if (mode_ == Mode::kCheckPosition) {ask = Ask::kCurJnt;}
    if (mode_ == Mode::kEntering) {
      // Checked again just before entering: still granted, not expired, the same start.
      if (!hand_lets_enter()) {
        RCLCPP_WARN(logger_, "The hand is moving or not known to be still: not entering");
        grant_.drop();
        become(Mode::kHeld);
      } else if (grant_.admits(config_, command, now)) {
        ask = Ask::kEnter;
      } else {
        RCLCPP_WARN(logger_, "The resume expired or the command changed: not entering");
        grant_.drop();
        become(Mode::kHeld);
      }
    }
    if (ask != Ask::kNone && send(ask)) {sent_for_mode_ = true;}
  }
  // A hold while checking: back to held (an entry already sent is left by its reply's handler).
  if (hold_wanted_ &&
    (mode_ == Mode::kCheckMotor || mode_ == Mode::kCheckErrors ||
    mode_ == Mode::kCheckPosition) &&
    !link_.in_flight())
  {
    become(Mode::kHeld);
  }
  post_held(now);
  return faulted_ ? return_type::ERROR : return_type::OK;
}

}  // namespace cobotta_driver

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(cobotta_driver::CobottaSystem, hardware_interface::SystemInterface)
