#include "cobotta_driver/cobotta_system.hpp"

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
}  // namespace

CobottaSystem::~CobottaSystem()
{
  if (connected_) {
    finish_in_flight_blocking();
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
  auto numbers = bcap::numbers_of(reply.values[0]);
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
  extra_values_.assign(numbers->begin() + kArmJoints, numbers->end());
  return out;
}

bool CobottaSystem::motors_on(const bcap::Reply & reply, std::string * why) const
{
  std::optional<std::vector<double>> n;
  if (reply.values.size() == 1) {n = bcap::numbers_of(reply.values[0]);}
  if (!n || n->size() != 1 || (*n)[0] != std::floor((*n)[0])) {
    *why = config_.motor_state_command + " did not answer one whole number";
    return false;
  }
  const auto word = static_cast<std::int64_t>((*n)[0]);
  if (((word >> config_.motor_state_bit) & 1) == 0) {
    *why = "the motors are off: turn them on at the pendant";
    return false;
  }
  return true;
}

std::optional<double> CobottaSystem::error_count(const bcap::Reply & reply, std::string * why)
const
{
  std::optional<std::vector<double>> n;
  if (reply.values.size() == 1) {n = bcap::numbers_of(reply.values[0]);}
  if (!n || n->size() != 1 || !((*n)[0] >= 0)) {
    *why = config_.error_count_command + " did not answer a count";
    return std::nullopt;
  }
  return (*n)[0];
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
  std::optional<std::vector<double>> handle;
  if (r.values.size() == 1) {handle = bcap::numbers_of(r.values[0]);}
  if (!handle || handle->size() != 1) {return fail("Controller_Connect returned no handle");}
  controller_handle_ = static_cast<std::uint32_t>((*handle)[0]);
  if (!call(bcap::kControllerGetRobot, {bcap::ui4(controller_handle_),
      bcap::bstr(config_.robot_name), bcap::bstr("")}, &r, &why))
  {
    return fail("Controller_GetRobot: " + why);
  }
  handle.reset();
  if (r.values.size() == 1) {handle = bcap::numbers_of(r.values[0]);}
  if (!handle || handle->size() != 1) {return fail("Controller_GetRobot returned no handle");}
  robot_handle_ = static_cast<std::uint32_t>((*handle)[0]);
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
  RCLCPP_INFO(logger_, "Connected: %s", config_.robot_type_name.c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (connected_ && link_.is_open()) {
    bcap::Reply r;
    std::string why;
    call(bcap::kRobotRelease, {bcap::ui4(robot_handle_)}, &r, &why);
    call(bcap::kControllerDisconnect, {bcap::ui4(controller_handle_)}, &r, &why);
    call(bcap::kServiceStop, {}, &r, &why);
  }
  connected_ = false;
  link_.close();
  position_states_rad_.fill(kNan);
  return CallbackReturn::SUCCESS;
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
      RCLCPP_ERROR(logger_, "Not activating: %s", what.c_str());
      return CallbackReturn::FAILURE;
    };
  // Read, never switched or cleared (design §2, §4).
  if (!controller_execute(config_.motor_state_command, &r, &why)) {return refuse(why);}
  if (!motors_on(r, &why)) {return refuse(why);}
  if (!controller_execute(config_.error_count_command, &r, &why)) {return refuse(why);}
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
  if (!robot_execute("slvSendFormat", bcap::i4(kSendFormatNone), &r, &why) ||
    !robot_execute("slvRecvFormat", bcap::i4(kRecvFormatJoint), &r, &why) ||
    !robot_execute("slvChangeMode", bcap::i4(kSlaveModeSyncJoint), &r, &why))
  {
    return refuse(why);
  }
  position_states_rad_ = *reading;
  position_commands_rad_ = *reading;
  last_sent_rad_ = *reading;
  last_reading_rad_ = *reading;
  hold_request_seen_ = hold_request_;
  resume_request_seen_ = resume_request_;
  stop_inference_.reset();
  still_.reset();
  grant_.drop();
  hold_wanted_ = false;
  become(Mode::kSlave);
  RCLCPP_INFO(logger_, "In slave mode");
  return CallbackReturn::SUCCESS;
}

void CobottaSystem::finish_in_flight_blocking()
{
  if (!link_.in_flight()) {return;}
  bcap::Reply r;
  std::string why;
  const auto until = link_.sent_at() + std::chrono::milliseconds(config_.call_timeout_ms);
  if (link_.poll(until, &r, &why) != BcapLink::Poll::kReply) {link_.close();}
  in_flight_ = Ask::kNone;
}

CallbackReturn CobottaSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (link_.is_open()) {
    finish_in_flight_blocking();
    bcap::Reply r;
    std::string why;
    if (link_.is_open() && mode_ != Mode::kHeld && mode_ != Mode::kCheckMotor &&
      mode_ != Mode::kCheckErrors)
    {
      if (!robot_execute("slvChangeMode", bcap::i4(kSlaveModeOff), &r, &why)) {
        RCLCPP_ERROR(logger_, "Leaving slave mode: %s", why.c_str());
      }
    }
    if (link_.is_open() && arm_taken_) {
      if (!robot_execute("GiveArm", bcap::empty(), &r, &why)) {
        RCLCPP_ERROR(logger_, "%s", why.c_str());
      }
    }
  }
  arm_taken_ = false;
  become(Mode::kHeld);
  position_states_rad_.fill(kNan);
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaSystem::on_shutdown(const rclcpp_lifecycle::State & s)
{
  on_deactivate(s);
  return on_cleanup(s);
}

CallbackReturn CobottaSystem::on_error(const rclcpp_lifecycle::State &)
{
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
  if (fault_.empty()) {fault_ = why;}
  link_.close();
  in_flight_ = Ask::kNone;
  position_states_rad_.fill(kNan);
}

void CobottaSystem::become(Mode mode)
{
  mode_ = mode;
  sent_for_mode_ = false;
  held_state_ = mode == Mode::kSlave ? 0.0 : 1.0;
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
      args = {ctrl, bcap::bstr(config_.motor_state_command), bcap::empty()};
      break;
    case Ask::kErrors:
      func = bcap::kControllerExecute;
      args = {ctrl, bcap::bstr(config_.error_count_command), bcap::empty()};
      break;
    case Ask::kNone: return false;
  }
  std::string why;
  if (!link_.send(func, args, &why)) {
    raise_fault("sending: " + why);
    return false;
  }
  in_flight_ = ask;
  return true;
}

void CobottaSystem::deliver(const Joints & reading)
{
  position_states_rad_ = reading;
  last_reading_rad_ = reading;
  this_cycle_reading_ = reading;
  still_.add(Clock::now(), reading);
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
        become(hold_wanted_ ? Mode::kHeld : Mode::kEntering);
        return;
      }
    case Ask::kEnter:
      if (bcap::failed(reply.hresult)) {
        RCLCPP_WARN(logger_, "The controller refused slave mode: %s",
          bcap::hresult_text(reply.hresult).c_str());
        become(Mode::kHeld);
        return;
      }
      // Entered. Its first command is judged against where the arm is.
      if (last_reading_rad_) {last_sent_rad_ = *last_reading_rad_;}
      stop_inference_.reset();
      if (hold_wanted_) {
        held_command_rad_ = position_commands_rad_;
        become(Mode::kLeaving);
      } else {
        become(Mode::kSlave);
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
  const auto now = Clock::now();
  bool delivered = false;
  if (!link_.in_flight() && mode_ == Mode::kHeld) {send(Ask::kCurJnt);}
  if (!faulted_ && link_.in_flight()) {
    bcap::Reply reply;
    std::string why;
    switch (link_.poll(now + std::chrono::milliseconds(config_.read_wait_ms), &reply, &why)) {
      case BcapLink::Poll::kReply: handle(reply, &delivered); break;
      case BcapLink::Poll::kWaiting:
        if (Clock::now() - link_.sent_at() > std::chrono::milliseconds(config_.call_timeout_ms)) {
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
    hold_request_seen_ = hold_request_;
    hold_wanted_ = true;
    grant_.drop();
  }
  if (resume_request_ != resume_request_seen_) {
    resume_request_seen_ = resume_request_;
    if (all_finite(resume_start_rad_)) {
      grant_.grant(resume_start_rad_, Clock::now());
    } else {
      RCLCPP_WARN(logger_, "A resume without a finite start: ignored");
    }
  }
}

void CobottaSystem::begin_leaving(const Joints & command)
{
  held_command_rad_ = command;
  grant_.drop();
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
        if (send(Ask::kSlvMove)) {last_sent_rad_ = command;}
        break;
      }
    case Mode::kHeld: {
        hold_wanted_ = false;
        const bool moved_from_hold = largest_difference(command, held_command_rad_) > 1e-9;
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
        grant_.drop();
        become(Mode::kCheckMotor);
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
    if (mode_ == Mode::kEntering) {ask = Ask::kEnter;}
    if (ask != Ask::kNone && send(ask)) {sent_for_mode_ = true;}
  }
  // A hold while checking: back to held (an entry already sent is left by its reply's handler).
  if (hold_wanted_ && (mode_ == Mode::kCheckMotor || mode_ == Mode::kCheckErrors) &&
    !link_.in_flight())
  {
    become(Mode::kHeld);
  }
  return faulted_ ? return_type::ERROR : return_type::OK;
}

}  // namespace cobotta_driver
