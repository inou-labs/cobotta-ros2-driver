// Services over cobotta_driver's GPIO "hand" (CobottaHand) and "arm" (CobottaSystem). A relay
// only: every judgement (limits, whether the arm is held, where the hand ended) is the driver's.
//
//   ~/hand/move   cobotta_msgs/srv/HandMove   ~/hand/grip  HandGrip   ~/hand/stop  HandStop
//   ~/arm/hold    cobotta_msgs/srv/ArmHold    ~/arm/resume ArmResume
//   ~/hand/state  cobotta_msgs/msg/HandState  (state_rate_hz)
//
// The controller's name must end in "_controller": SROS2 opens these to the supervisor only.
#ifndef COBOTTA_CONTROLLERS__COBOTTA_CONTROLLER_HPP_
#define COBOTTA_CONTROLLERS__COBOTTA_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "cobotta_msgs/msg/hand_result.hpp"
#include "cobotta_msgs/msg/hand_state.hpp"
#include "cobotta_msgs/srv/arm_hold.hpp"
#include "cobotta_msgs/srv/arm_resume.hpp"
#include "cobotta_msgs/srv/hand_grip.hpp"
#include "cobotta_msgs/srv/hand_move.hpp"
#include "cobotta_msgs/srv/hand_stop.hpp"
#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace cobotta_controllers
{

std::string meaning_of(std::uint8_t code);

class CobottaController : public controller_interface::ControllerInterface
{
public:
  ~CobottaController() override;
  controller_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  controller_interface::return_type update(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  enum class Which {kMove, kGrip, kStop, kHold, kResume};
  // One request waiting for update() to write it and for the driver to answer.
  struct Slot
  {
    Slot() {}  // not an aggregate: Slot{} must not brace-initialise the message member
    bool taken = false;
    bool written = false;
    bool answered = false;
    // The service gave up waiting: kept until the hardware answers it, so its answer is not
    // taken for a later request's, and no new request goes out meanwhile (a stop still does).
    bool abandoned = false;
    std::uint64_t activation = 0;
    double seq = 0.0;
    // hand: kind 1 move, 2 grip; arm: 1 hold, 2 resume
    int kind = 0;
    double a = 0.0, b = 0.0;
    std::array<double, 6> start_rad{};
    cobotta_msgs::msg::HandResult result;
    Which which = Which::kMove;
    std::shared_ptr<rmw_request_id_t> header;  // the caller still to be answered (none: none)
    std::chrono::steady_clock::time_point deadline{};
  };

  // A service call: refused at once, or put in its slot for update() and the responder.
  void take(Which which, std::shared_ptr<rmw_request_id_t> header, double a, double b,
    const std::array<double, 6> & start_rad);
  void send(Which which, const std::shared_ptr<rmw_request_id_t> & header,
    cobotta_msgs::msg::HandResult result, const std::string & why);
  Slot & slot_of(Which which);
  // Answers what is answered or past its deadline (its own thread, not the realtime loop).
  void respond_loop();
  void end_responder();
  double state(std::size_t index) const;

  std::string arm_, hand_;  // the GPIO names
  std::chrono::milliseconds answer_timeout_{0};
  std::chrono::milliseconds hold_timeout_{0};
  double publish_period_s_ = 0.0;

  std::mutex mutex_;
  std::condition_variable answered_;
  // A hold has its own slot: it is never refused because a resume is on its way, and it cancels
  // a resume not yet written.
  Slot hand_slot_, stop_slot_, hold_slot_, resume_slot_;  // mutex_
  double next_seq_ = 0.0, next_stop_ = 0.0, next_hold_ = 0.0, next_resume_ = 0.0;  // mutex_
  std::uint64_t activation_ = 0;  // mutex_
  std::atomic<bool> active_{false};
  std::thread responder_;
  bool responder_running_ = false;  // mutex_
  bool hand_in_hardware_ = false;  // mutex_: a written hand request the hardware has not answered
  bool stop_in_hardware_ = false;  // mutex_: the same for a stop

  rclcpp::Service<cobotta_msgs::srv::HandMove>::SharedPtr move_;
  rclcpp::Service<cobotta_msgs::srv::HandGrip>::SharedPtr grip_;
  rclcpp::Service<cobotta_msgs::srv::HandStop>::SharedPtr stop_;
  rclcpp::Service<cobotta_msgs::srv::ArmHold>::SharedPtr hold_;
  rclcpp::Service<cobotta_msgs::srv::ArmResume>::SharedPtr resume_;
  rclcpp::CallbackGroup::SharedPtr services_group_;
  std::shared_ptr<rclcpp::Publisher<cobotta_msgs::msg::HandState>> state_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<cobotta_msgs::msg::HandState>> state_rt_;
  rclcpp::Time last_published_{0, 0, RCL_ROS_TIME};
  bool published_once_ = false;
};

}  // namespace cobotta_controllers

#endif  // COBOTTA_CONTROLLERS__COBOTTA_CONTROLLER_HPP_
