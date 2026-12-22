// Services over cobotta_driver's GPIO "io" (CobottaIo). A relay only: every judgement (which
// outputs may be written, whether the arm is held, the read back) is the driver's.
//
//   ~/io/read    cobotta_msgs/srv/IoRead     ~/io/write  cobotta_msgs/srv/IoWrite
//   ~/state      cobotta_msgs/msg/CobottaState  (state_rate_hz)
//   ~/power/enable, ~/power/disable, ~/power/clear_error   cobotta_msgs/srv/Power (2026-12-22;
//                offered only when power_answer_timeout_s is written)
//
// One request at a time. A service call does not hold an executor thread while it waits: it is
// answered later from this controller's own thread (deferred responses). The controller's name
// must end in "_controller": SROS2 opens these to the supervisor only.
#ifndef COBOTTA_CONTROLLERS__COBOTTA_IO_CONTROLLER_HPP_
#define COBOTTA_CONTROLLERS__COBOTTA_IO_CONTROLLER_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "cobotta_msgs/msg/cobotta_state.hpp"
#include "cobotta_msgs/msg/io_result.hpp"
#include "cobotta_msgs/srv/io_read.hpp"
#include "cobotta_msgs/srv/io_write.hpp"
#include "cobotta_msgs/srv/power.hpp"
#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace cobotta_controllers
{

std::string io_meaning_of(std::uint8_t code);

class CobottaIoController : public controller_interface::ControllerInterface
{
public:
  ~CobottaIoController() override;

  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Slot
  {
    Slot() {}
    bool taken = false;
    int kind = 1;  // the hardware's request_kind: 1 read, 2 write, 3 enable, 4 disable, 5 clear
    std::shared_ptr<rmw_request_id_t> header;
    double seq = 0.0;
    double number = 0.0;
    double value = 0.0;
    bool written = false;
    bool answered = false;
    std::uint8_t code = 0;
    double value_read = std::numeric_limits<double>::quiet_NaN();  // unknown until answered (Codex, PR #7 round 1)
    std::chrono::steady_clock::time_point deadline{};
  };

  void take(int kind, std::shared_ptr<rmw_request_id_t> header, double number, double value);
  void send(int kind, const std::shared_ptr<rmw_request_id_t> & header, std::uint8_t code,
    double value_read);
  void respond_loop();
  void end_responder();
  double state(std::size_t index) const;

  std::string io_;
  std::chrono::milliseconds answer_timeout_{0};
  std::chrono::milliseconds power_answer_timeout_{0};  // 0: no power services
  double publish_period_s_ = 0.1;

  rclcpp::CallbackGroup::SharedPtr services_group_;
  rclcpp::Service<cobotta_msgs::srv::IoRead>::SharedPtr read_;
  rclcpp::Service<cobotta_msgs::srv::IoWrite>::SharedPtr write_;
  rclcpp::Service<cobotta_msgs::srv::Power>::SharedPtr enable_, disable_, clear_error_;
  rclcpp::Publisher<cobotta_msgs::msg::CobottaState>::SharedPtr state_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<cobotta_msgs::msg::CobottaState>> state_rt_;
  rclcpp::Time last_published_;
  bool published_once_ = false;

  std::mutex mutex_;
  std::condition_variable answered_;
  Slot slot_;                       // mutex_
  double next_seq_ = 1.0;           // mutex_
  bool in_hardware_ = false;        // mutex_: a written request the hardware has not answered
  std::atomic<bool> active_{false};
  std::thread responder_;
  bool responder_running_ = false;  // mutex_
};

}  // namespace cobotta_controllers

#endif  // COBOTTA_CONTROLLERS__COBOTTA_IO_CONTROLLER_HPP_
