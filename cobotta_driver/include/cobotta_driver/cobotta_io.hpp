// COBOTTA's IO and the controller's state under ros2_control, as a hardware component of its own
// (design §5), on a b-CAP connection of its own to the same controller.
//
// An IO request is a handshake on the GPIO "io":
//
//   command  request_seq     a new whole number (greater than the last) starts a request
//            request_kind    1 read an IO, 2 write an output, 3 enable (motors on), 4 disable
//                            (motors off), 5 clear the controller's errors (2026-12-22)
//            request_number  the IO's number (the manual's numbering)
//            request_value   write: 0 or 1
//   state    request_done    the request_seq of the last request that finished
//            request_result  its IoResult (cobotta_msgs/msg/IoResult)
//            request_value   the value read (a write: read back after writing; enable and
//                            disable: motor_on read after; clear: error_count read after); NaN
//                            when not known
//            motor_on        1 when SysState says the motors are on, 0 off, NaN not read yet
//            error_count     GetCurErrorCount (NaN not read yet)
//            error_code      the first current error's number (GetCurErrorInfo), 0 when none, NaN
//                            when not known
//            reading_seq     counts the state reads (a new number is a new read)
//            faulted         1 once an answer was lost
//
// An IO is a controller variable "IO<number>" (Controller_GetVariable, Variable_GetValue,
// Variable_PutValue, Variable_Release), as quantumbeam/cobotta-by-python does on a COBOTTA. Only
// the outputs listed in io_writable_outputs are written, only while the arm says it is held
// (Board), and the arm does not enter slave mode until the output is read back. Reading is not
// limited. The state is read only (SysState, GetCurErrorCount, GetCurErrorInfo, and
// GetErrorDescription for the log). Mode and emergency stop are not read: how to read them on
// this controller is not confirmed yet.
//
// Power (2026-12-22, user decision: the motors and the errors from the page, through the
// supervisor), as quantumbeam/cobotta-by-python does it. Sent only when asked, never on connect,
// activate, stop, recovery or exit, and only while the arm component does not hold the controller's
// arm (Board::arm_taken; the supervisor deactivates the arm hardware first):
//
//   enable       ManualResetPreparation, MotionPreparation (Robot_Execute), then TakeArm,
//                Motor [1, 0], GiveArm
//   disable      TakeArm, Motor [0, 0], GiveArm
//   clear error  ManualResetPreparation, ClearError (Controller_Execute)
//
// MotionPreparation may move the arm a little on the real COBOTTA (not confirmed): a person at
// the machine. Each call has power_timeout_ms; 0 (or not set) refuses them all (NOT_ALLOWED).
// Success is said from SysState and GetCurErrorCount read after, never from the answers alone.
// ManualReset, ResetStoState and ExtSpeed are still never sent.
//
// All b-CAP calls are made on this component's own thread. A lost answer faults this component
// and the arm (design §5); nothing is sent again.
#ifndef COBOTTA_DRIVER__COBOTTA_IO_HPP_
#define COBOTTA_DRIVER__COBOTTA_IO_HPP_

#include <chrono>
#include <atomic>
#include <set>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "cobotta_driver/bcap_link.hpp"
#include "cobotta_driver/board.hpp"
#include "cobotta_driver/config.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace cobotta_driver
{

// cobotta_msgs/msg/IoResult's codes.
enum class IoResult : int
{
  kNone = 0,
  kDone = 1,         // read; or written and read back the same
  kBusy = 2,         // another request was running; this one was not started
  kInvalid = 3,      // an unknown kind, a number not whole or out of range, a value not 0 or 1
  kNotReady = 5,     // a write before the writable outputs were read since activation
  kArmNotHeld = 4,   // a write while the arm is in slave mode (or there is no arm to say so)
  kNotAllowed = 6,   // a write to an output not in io_writable_outputs
  kRefused = 7,      // the controller answered with an error, or an answer of the wrong shape
  kMismatch = 8,     // written, but read back different
  kUnconfirmed = 9,  // written, but not read back: the driver faulted (the output is not known)
  kNoAnswer = 11,    // an answer was lost: the driver faulted
  kCancelled = 14,   // deactivated before it started
  kArmTaken = 15,    // a power request while the arm component holds the controller's arm
  kNotConfirmed = 16,  // a power request sent and answered, but the state read after does not show it
};

class CobottaIo : public hardware_interface::SystemInterface
{
public:
  ~CobottaIo() override;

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

private:
  using Clock = std::chrono::steady_clock;
  struct Request
  {
    double seq = 0.0;
    int kind = 0;
    double number = 0.0;
    double value = 0.0;
  };
  struct Outcome
  {
    IoResult result = IoResult::kNone;
    double value = std::numeric_limits<double>::quiet_NaN();
  };

  void worker_loop();
  void end_worker();
  Outcome run(const Request & request);
  void read_state();
  // One call; false and `failure` (kRefused, or kNoAnswer after faulting) when it did not succeed.
  bool call(std::int32_t func, const std::vector<bcap::Value> & args, bcap::Reply * reply,
    IoResult * failure, int timeout_ms = 0);
  Outcome run_power(const Request & request);
  std::optional<bool> get_io(int number, IoResult * failure);
  void lose(const std::string & why);

  IoConfig config_;
  rclcpp::Logger logger_ = rclcpp::get_logger("CobottaIo");
  BcapLink link_;
  std::uint32_t controller_handle_ = 0;
  std::uint32_t robot_handle_ = 0;  // kept for the power requests (released at cleanup)
  bool robot_handle_held_ = false;
  std::shared_ptr<Board> board_;

  // Interfaces (read/write threads only).
  double seq_command_ = 0.0, kind_command_ = 0.0, number_command_ = 0.0, value_command_ = 0.0;
  double done_state_ = 0.0, result_state_ = 0.0, value_state_ = 0.0;
  double motor_state_ = 0.0, error_count_state_ = 0.0, error_code_state_ = 0.0;
  double reading_state_ = 0.0, faulted_state_ = 0.0;
  double last_seq_seen_ = 0.0;

  // Shared with the worker (mutex_).
  std::mutex mutex_;
  std::condition_variable wake_;
  std::thread worker_;
  bool running_ = false;
  std::optional<Request> pending_;
  bool request_running_ = false;
  double done_seq_ = 0.0;
  Outcome done_;
  double motor_on_ = std::numeric_limits<double>::quiet_NaN();
  double error_count_ = std::numeric_limits<double>::quiet_NaN();
  double error_code_ = std::numeric_limits<double>::quiet_NaN();
  double readings_ = 0.0;
  std::atomic<bool> faulted_{false};
  std::string fault_;
  bool owns_io_ = false;
  // Worker thread only: the writable outputs read once since activation.
  bool outputs_checked_ = false;
  void settle();
  std::mutex send_mutex_;  // held while an output is written (and by end_worker)  // this component is the one IO component of its COBOTTA (Board)
};

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__COBOTTA_IO_HPP_
