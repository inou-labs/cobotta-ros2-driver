#include "cobotta_controllers/cobotta_io_controller.hpp"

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
using cobotta_msgs::msg::IoResult;

namespace
{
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

enum Command : std::size_t {kSeq, kKind, kNumber, kValue};
enum State : std::size_t
{
  kDone, kResult, kValueRead, kMotorOn, kErrorCount, kErrorCode, kReadingSeq, kFaulted,
};

double usable(double v)
{
  return std::isfinite(v) && v >= 0.0 && v <= kLargestSeq && std::floor(v) == v ? v : 0.0;
}
}  // namespace

std::string io_meaning_of(std::uint8_t code)
{
  switch (code) {
    case IoResult::NONE: return "none";
    case IoResult::DONE: return "done";
    case IoResult::BUSY: return "another IO request was running, or (a power request) the hand is moving or not known; this one was not started";
    case IoResult::INVALID: return "invalid: an unknown kind, a number out of range, or a value not 0 or 1";
    case IoResult::ARM_NOT_HELD: return "the arm is not held (it is in slave mode, or entering it)";
    case IoResult::NOT_ALLOWED: return "this output is not in io_writable_outputs, or (a power request) io.power_timeout_ms is 0";
    case IoResult::REFUSED: return "the controller refused it, or answered in the wrong shape";
    case IoResult::NOT_READY: return "the outputs are not read since activation yet";
    case IoResult::MISMATCH: return "written, but read back different";
    case IoResult::UNCONFIRMED: return "written, but not read back: the driver stopped; a person looks at the output";
    case IoResult::NO_ANSWER: return "an answer was lost: the driver stopped; a person power-cycles the controller and starts it again";
    case IoResult::CANCELLED: return "not started: the IO was deactivated";
    case IoResult::ARM_TAKEN: return "the arm hardware holds the arm (it is active): nothing was sent; deactivate it first";
    case IoResult::NOT_CONFIRMED: return "sent and answered, but the state read after does not show it";
    case IoResult::NOT_ANSWERED_BY_HARDWARE: return "the hardware did not answer in time (or this controller is not active); whether it ran is unknown";
  }
  return "unknown code " + std::to_string(code);
}

CobottaIoController::~CobottaIoController()
{
  end_responder();
}

CallbackReturn CobottaIoController::on_init()
{
  try {
    auto_declare<std::string>("io", "io");
    auto_declare<double>("answer_timeout_s", 0.0);
    auto_declare<double>("state_rate_hz", 0.0);
    auto_declare<double>("power_answer_timeout_s", 0.0);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration CobottaIoController::command_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const char * n : {"request_seq", "request_kind", "request_number", "request_value"}) {
    c.names.push_back(io_ + "/" + n);
  }
  return c;
}

InterfaceConfiguration CobottaIoController::state_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const char * n : {"request_done", "request_result", "request_value", "motor_on",
      "error_count", "error_code", "reading_seq", "faulted"})
  {
    c.names.push_back(io_ + "/" + n);
  }
  return c;
}

CallbackReturn CobottaIoController::on_configure(const rclcpp_lifecycle::State &)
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
  io_ = node->get_parameter("io").as_string();
  const double answer_s = node->get_parameter("answer_timeout_s").as_double();
  const double rate_hz = node->get_parameter("state_rate_hz").as_double();
  if (io_.empty() || !(answer_s > 0.0 && answer_s <= 60.0) ||
    !(rate_hz > 0.0 && rate_hz <= 100.0))
  {
    RCLCPP_ERROR(node->get_logger(), "answer_timeout_s (0, 60] and state_rate_hz (0, 100] are "
      "required and have no default");
    return CallbackReturn::ERROR;
  }
  answer_timeout_ = std::chrono::milliseconds(static_cast<int>(answer_s * 1000.0));
  const double power_s = node->get_parameter("power_answer_timeout_s").as_double();
  if (!(power_s >= 0.0 && power_s <= 300.0)) {
    RCLCPP_ERROR(node->get_logger(), "power_answer_timeout_s must be from 0 (no power services) "
      "to 300");
    return CallbackReturn::ERROR;
  }
  power_answer_timeout_ = std::chrono::milliseconds(static_cast<int>(power_s * 1000.0));
  publish_period_s_ = 1.0 / rate_hz;

#if RCLCPP_VERSION_MAJOR >= 28
  const auto qos = rclcpp::ServicesQoS();
#else
  const auto qos = rmw_qos_profile_services_default;
#endif
  using namespace cobotta_msgs::srv;  // NOLINT
  services_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  read_ = node->create_service<IoRead>(
    "~/io/read", [this](std::shared_ptr<rmw_request_id_t> h,
    const std::shared_ptr<IoRead::Request> rq) {
      take(1, h, rq->number, 0.0);
    }, qos, services_group_);
  write_ = node->create_service<IoWrite>(
    "~/io/write", [this](std::shared_ptr<rmw_request_id_t> h,
    const std::shared_ptr<IoWrite::Request> rq) {
      take(2, h, rq->number, rq->value ? 1.0 : 0.0);
    }, qos, services_group_);
  if (power_answer_timeout_.count() > 0) {
    auto power = [&](const char * name, int kind) {
        return node->create_service<Power>(
          name, [this, kind](std::shared_ptr<rmw_request_id_t> h,
          const std::shared_ptr<Power::Request>) {take(kind, h, 0.0, 0.0);}, qos, services_group_);
      };
    enable_ = power("~/power/enable", 3);
    disable_ = power("~/power/disable", 4);
    clear_error_ = power("~/power/clear_error", 5);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    responder_running_ = true;
  }
  responder_ = std::thread([this] {respond_loop();});

  state_publisher_ = node->create_publisher<cobotta_msgs::msg::CobottaState>(
    "~/state", rclcpp::SystemDefaultsQoS());
  state_rt_ = std::make_unique<realtime_tools::RealtimePublisher<cobotta_msgs::msg::CobottaState>>(
    state_publisher_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaIoController::on_activate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Numbers continue from what the hardware holds: an old number is never sent as new.
  next_seq_ = std::max(usable(state(kDone)), usable(command_interfaces_[kSeq].get_value())) + 1.0;
  in_hardware_ = usable(command_interfaces_[kSeq].get_value()) > usable(state(kDone));
  if (!slot_.header) {slot_ = Slot{};}
  published_once_ = false;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaIoController::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (slot_.taken && !slot_.answered) {
      slot_.answered = true;
      slot_.code = IoResult::NOT_ANSWERED_BY_HARDWARE;
    }
  }
  answered_.notify_all();
  return CallbackReturn::SUCCESS;
}

CallbackReturn CobottaIoController::on_cleanup(const rclcpp_lifecycle::State &)
{
  end_responder();
  std::shared_ptr<rmw_request_id_t> header;
  int kind = 1;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    header = slot_.header;
    kind = slot_.kind;
    slot_ = Slot{};
  }
  if (header) {
    try {
      send(kind, header, IoResult::NOT_ANSWERED_BY_HARDWARE,
        std::numeric_limits<double>::quiet_NaN());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_node()->get_logger(), "Could not answer a service call: %s", e.what());
    }
  }
  // A configure with power_answer_timeout_s 0 makes none: the old ones do not stay (Codex, PR #7
  // round 3).
  enable_.reset();
  disable_.reset();
  clear_error_.reset();
  return CallbackReturn::SUCCESS;
}

void CobottaIoController::end_responder()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    responder_running_ = false;
  }
  answered_.notify_all();
  if (responder_.joinable()) {responder_.join();}
}

double CobottaIoController::state(std::size_t index) const
{
  return state_interfaces_[index].get_value();
}

void CobottaIoController::take(
  int kind, std::shared_ptr<rmw_request_id_t> header, double number, double value)
{
  std::uint8_t refused = IoResult::NONE;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!active_) {
      refused = IoResult::NOT_ANSWERED_BY_HARDWARE;
    } else if (slot_.taken || in_hardware_) {
      refused = IoResult::BUSY;
    } else if (next_seq_ > kLargestSeq) {
      refused = IoResult::INVALID;
    } else {
      slot_ = Slot{};
      slot_.taken = true;
      slot_.kind = kind;
      slot_.header = header;
      slot_.seq = next_seq_;
      next_seq_ += 1.0;
      slot_.number = number;
      slot_.value = value;
      slot_.deadline = std::chrono::steady_clock::now() +
        (kind >= 3 ? power_answer_timeout_ : answer_timeout_);
      return;
    }
  }
  send(kind, header, refused, std::numeric_limits<double>::quiet_NaN());
}

void CobottaIoController::send(
  int kind, const std::shared_ptr<rmw_request_id_t> & header, std::uint8_t code,
  double value_read)
{
  IoResult result;
  result.code = code;
  result.meaning = io_meaning_of(code);
  if (kind >= 3) {
    cobotta_msgs::srv::Power::Response r;
    r.result = result;
    r.value_read = value_read;
    auto & service = kind == 3 ? enable_ : kind == 4 ? disable_ : clear_error_;
    service->send_response(*header, r);
    return;
  }
  const bool write = kind == 2;
  if (write) {
    cobotta_msgs::srv::IoWrite::Response r;
    r.result = result;
    r.value_read = value_read == 1.0;
    write_->send_response(*header, r);
  } else {
    cobotta_msgs::srv::IoRead::Response r;
    r.result = result;
    r.value = value_read == 1.0;
    read_->send_response(*header, r);
  }
}

void CobottaIoController::respond_loop()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (responder_running_) {
    answered_.wait_for(lock, std::chrono::milliseconds(10));
    if (!slot_.taken || !slot_.header) {continue;}
    std::uint8_t code = 0;
    double value_read = 0.0;
    if (slot_.answered) {
      code = slot_.code;
      value_read = slot_.value_read;
    } else if (std::chrono::steady_clock::now() >= slot_.deadline) {
      code = IoResult::NOT_ANSWERED_BY_HARDWARE;
      value_read = std::numeric_limits<double>::quiet_NaN();
    } else {
      continue;
    }
    const int kind = slot_.kind;
    auto header = slot_.header;
    // A request written and not answered by the hardware still blocks new ones (in_hardware_).
    slot_ = Slot{};
    lock.unlock();
    try {
      send(kind, header, code, value_read);
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_node()->get_logger(), "Could not answer a service call: %s", e.what());
    }
    if (kind != 1 || code != IoResult::DONE) {
      static const char * const names[] = {"", "read", "write", "power enable", "power disable",
        "power clear_error"};
      RCLCPP_INFO(get_node()->get_logger(), "IO %s: %s", names[kind >= 1 && kind <= 5 ? kind : 0],
        io_meaning_of(code).c_str());
    }
    lock.lock();
  }
}

controller_interface::return_type CobottaIoController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  bool notify = false;
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (lock.owns_lock()) {
    in_hardware_ = usable(command_interfaces_[kSeq].get_value()) > usable(state(kDone));
    if (slot_.taken && !slot_.answered) {
      if (!slot_.written) {
        // Past its deadline: never written late (the responder answers it).
        if (std::chrono::steady_clock::now() < slot_.deadline &&
          put(command_interfaces_[kKind], static_cast<double>(slot_.kind)) &&
          put(command_interfaces_[kNumber], slot_.number) &&
          put(command_interfaces_[kValue], slot_.value))
        {
          slot_.written = put(command_interfaces_[kSeq], slot_.seq);
          // Followed until the hardware answers it, whatever happens to the slot.
          in_hardware_ = in_hardware_ || slot_.written;
        }
      } else if (state(kDone) == slot_.seq) {
        const double code = state(kResult);
        slot_.code = std::isfinite(code) && code >= 0 && code <= 255 ?
          static_cast<std::uint8_t>(code) : IoResult::NONE;
        slot_.value_read = state(kValueRead);
        slot_.answered = true;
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
      const double motor = state(kMotorOn);
      m.motor_known = motor == 0.0 || motor == 1.0;
      m.motor_on = motor == 1.0;
      const double count = state(kErrorCount);
      m.errors_known = std::isfinite(count) && count >= 0.0 && count <= 4294967295.0;
      m.error_count = m.errors_known ? static_cast<std::uint32_t>(count) : 0u;
      const double error = state(kErrorCode);
      m.error_code_known = std::isfinite(error) && std::fabs(error) <= 9.2e18;
      m.error_code = m.error_code_known ? static_cast<std::int64_t>(error) : 0;
      m.faulted = state(kFaulted) != 0.0;
      state_rt_->unlockAndPublish();
      last_published_ = time;
      published_once_ = true;
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace cobotta_controllers

PLUGINLIB_EXPORT_CLASS(cobotta_controllers::CobottaIoController,
  controller_interface::ControllerInterface)
