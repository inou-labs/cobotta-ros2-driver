// The real DENSO COBOTTA under ros2_control. Design: docs/cobotta-driver-design.md §4.
//
//   JTC --write()--> slvMove (b-CAP, synchronous slave mode) --> the controller
//   JTC <--read()--- the reply to the slvMove written last cycle (one measurement, once)
//   outside slave mode: read() asks CurJnt itself.
//
// One b-CAP connection, one call in flight. Never sent from here: Motor, @SERVO_ON (written),
// ClearError, ManualReset, ResetStoState, MotionPreparation, ExtSpeed (the IO component sends Motor,
// MotionPreparation and ClearError when asked, while this arm does not hold the arm: Board::arm_taken). A lost reply or a closed
// connection faults the hardware for good: nothing reconnects; a person starts it again.
//
// GPIO "arm" (from the description): command interfaces `hold_request`, `resume_request` (a
// counter: a change is a request) and `resume_start_1`..`resume_start_6` (rad, the start of the
// trajectory the resume is for); state interfaces `held` (1 outside slave mode) and `faulted`.
#ifndef COBOTTA_DRIVER__COBOTTA_SYSTEM_HPP_
#define COBOTTA_DRIVER__COBOTTA_SYSTEM_HPP_

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "cobotta_driver/arm_policy.hpp"
#include "cobotta_driver/bcap_link.hpp"
#include "cobotta_driver/board.hpp"
#include "cobotta_driver/config.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace cobotta_driver
{

class CobottaSystem : public hardware_interface::SystemInterface
{
public:
  ~CobottaSystem() override;

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // For the tests.
  std::string fault() const {return fault_;}
  bool in_slave_mode() const {return mode_ == Mode::kSlave;}

private:
  enum class Mode { kSlave, kLeaving, kHeld, kCheckMotor, kCheckErrors, kCheckPosition, kEntering };
  enum class Ask { kNone, kSlvMove, kCurJnt, kLeave, kMotor, kErrors, kEnter };

  // Blocking calls (configure, activate, deactivate, cleanup).
  bool call(std::int32_t func, const std::vector<bcap::Value> & args, bcap::Reply * reply,
    std::string * why);
  bool robot_execute(const std::string & command, const bcap::Value & arg, bcap::Reply * reply,
    std::string * why);
  bool controller_execute(const std::string & command, bcap::Reply * reply, std::string * why);
  std::optional<Joints> joints_of(const bcap::Reply & reply, std::string * why);
  bool motors_on(const bcap::Reply & reply, std::string * why) const;
  std::optional<double> error_count(const bcap::Reply & reply, std::string * why) const;

  // The cycle.
  bool send(Ask ask);
  void handle(const bcap::Reply & reply, bool * delivered);
  void deliver(const Joints & reading);
  void raise_fault(const std::string & why);
  void become(Mode mode);
  void take_gpio_requests();
  void begin_leaving(const Joints & command);
  bool command_new_since_resume(const Joints & command) const;
  bool finish_in_flight_blocking(std::string * why);

  rclcpp::Logger logger_ = rclcpp::get_logger("CobottaSystem");
  DriverConfig config_;
  BcapLink link_;
  std::uint32_t controller_handle_ = 0;
  std::uint32_t robot_handle_ = 0;
  bool connected_ = false;
  bool arm_taken_ = false;

  Joints position_states_rad_{};
  Joints position_commands_rad_{};
  std::vector<double> extra_values_;  // CurJnt's values after the six joints, sent back as read

  // GPIO "arm".
  double hold_request_ = 0.0;
  double resume_request_ = 0.0;
  Joints resume_start_rad_{};
  double held_state_ = 1.0;
  double hold_done_state_ = 0.0;
  double still_held_state_ = 0.0;  // 1 while the hand may move (what the board says)  // the hold_request answered by a fresh reading while held
  std::optional<double> hold_pending_;  // a hold_request taken, not yet answered
  Clock::time_point hold_taken_at_{};   // answered only by a reading handed out after this
  bool active_ = false;  // activated, and not deactivating
  // The hand may start only while this arm is active, held, not faulted and read still.
  void post_held(Clock::time_point now);
  double faulted_state_ = 0.0;
  double hold_request_seen_ = 0.0;
  double resume_request_seen_ = 0.0;

  Mode mode_ = Mode::kHeld;
  // Shared with this COBOTTA's hand component, if there is one (board.hpp).
  std::shared_ptr<Board> board_;
  // Says the arm is about to leave held, then looks at the hand: false when the hand is not
  // settled (and the arm stays held).
  bool hand_lets_enter();
  Ask in_flight_ = Ask::kNone;
  bool sent_for_mode_ = false;
  bool hold_wanted_ = false;
  bool first_move_pending_ = false;  // entered; the granted start is not sent yet
  bool missed_cycle_ = false;  // the call in flight was not answered in the cycle it was asked
  Joints still_at_rad_{};
  Joints command_at_grant_rad_{};  // the command when the resume came
  bool activated_before_ = false;  // a second activation starts held  // where the arm was found still when a resume began its checks
  bool faulted_ = false;  // latched for the life of this instance
  std::string fault_;

  Joints last_sent_rad_{};
  Joints held_command_rad_{};
  std::optional<Joints> last_reading_rad_;  // the newest measurement handed out
  Clock::time_point last_reading_at_{};  // when it was handed out
  std::optional<Joints> this_cycle_reading_;  // the one handed out by this cycle's read()
  StopInference stop_inference_;
  StillWindow still_;
  ResumeGrant grant_;
};

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__COBOTTA_SYSTEM_HPP_
