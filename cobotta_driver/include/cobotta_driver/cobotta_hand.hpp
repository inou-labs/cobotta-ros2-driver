// COBOTTA's hand under ros2_control, as a hardware component of its own (design §5), on a b-CAP
// connection of its own to the same controller (the arm keeps its connection to itself).
//
// A request is a handshake on the GPIO "hand":
//
//   command  request_seq        a new whole number (greater than the last) starts a request
//            request_kind       1 move (HandMoveA to a width at a speed), 2 grip (HandMoveH)
//            request_width_mm   move: the width
//            request_speed_mm_s move: the speed
//            request_force_n    grip: the force
//            stop_seq           a new whole number stops the hand (HandStop), always taken, also
//                               while a move or grip runs (that one then ends STOPPED)
//   state    request_done       the request_seq of the last request that finished
//            request_result     its HandResult (cobotta_msgs/msg/HandResult)
//            request_width_mm   the width it ended at (NaN when not known)
//            stop_done / stop_result  the same for stop_seq
//            width_mm           the newest width read (NaN while none)
//            moving             1 while HandBusyState says the fingers move
//            status             0 not known, 1 ready, 2 blocked (stopped short of a move's width;
//                               stays until the driver is started again, after a person looked)
//            faulted            1 once an answer was lost
//            reading_seq        counts the reads of width_mm and moving (a new one is a new read)
//
// All b-CAP calls are made on this component's own thread, never in read() or write(). A move or
// grip starts only while the arm component says it is held (Board), and the arm does not enter
// slave mode while a request runs or the hand is not known to be still. A lost answer (a call
// not answered within its timeout, a closed connection) faults this component and the arm: whether
// the command is still queued in the controller is unknown, and only a person, after power-
// cycling the controller, starts the driver again (design §5). Nothing is ever sent again.
#ifndef COBOTTA_DRIVER__COBOTTA_HAND_HPP_
#define COBOTTA_DRIVER__COBOTTA_HAND_HPP_

#include <chrono>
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

// cobotta_msgs/msg/HandResult's codes.
enum class HandResult : int
{
  kNone = 0,
  kDone = 1,          // a move reached its width, a stop came to rest
  kBusy = 2,          // another request was running; this one was not started
  kInvalid = 3,       // an unknown kind, a value not finite or outside the limits, under 1 % or 1 N
  kArmNotHeld = 4,    // the arm is in slave mode (or there is no arm component to say it is held)
  kNotReady = 5,      // the hand is not known to be still, or is blocked
  kGripNotAllowed = 6,  // the pendant's grip speed is not set, or is above hand_max_speed_mm_s
  kRefused = 7,       // the controller answered with an error
  kBlocked = 8,       // a move came to rest short of its width (status blocked)
  kGripped = 9,       // a grip came to rest before closing to the end: it holds something
  kEmpty = 10,        // a grip closed to the end: it holds nothing
  kNoAnswer = 11,     // an answer was lost: the driver faulted
  kTimedOut = 12,     // not still within hand_motion_timeout_ms (status blocked)
  kStopped = 13,      // a stop came during it; it is at rest where it stopped
  kCancelled = 14,    // the hand was deactivated before it finished
  kWouldClose = 15,   // a move narrower than the width read right before sending: not sent
};

enum class HandStatus : int {kUnknown = 0, kReady = 1, kBlocked = 2};

// HandMoveA's speed: a whole percentage of hand_speed_at_full_mm_s, truncated (never faster than
// asked), at most 100. 0 when under 1 % (refused, never sent as 0).
int hand_speed_percent(double speed_mm_s, double speed_at_full_mm_s);

class CobottaHand : public hardware_interface::SystemInterface
{
public:
  ~CobottaHand() override;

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
    double width_mm = 0.0;
    double speed_mm_s = 0.0;
    double force_n = 0.0;
  };
  struct Reading
  {
    Clock::time_point at;
    double width_mm = 0.0;
    bool moving = false;
    Clock::time_point run_last{};  // in a still run's first read: when the run was last read
  };
  struct Outcome
  {
    HandResult result = HandResult::kNone;
    double width_mm = std::numeric_limits<double>::quiet_NaN();
  };

  // The worker thread and what it does. Only the worker uses link_.
  void worker_loop();
  Outcome run(const Request & request);
  void stop_now(double seq);
  // Sends one command (HandMoveA, HandMoveH, HandStop); false when lost (faults) or refused.
  bool command(const std::string & name, const bcap::Value & args, HandResult * failure);
  std::optional<Reading> read_hand();  // nullopt: lost (faulted)
  // Reads every poll_ms until two reads say still; stops the hand when a stop is asked for.
  // nullopt: lost, deactivated, or not still within hand_motion_timeout_ms (`timed_out`).
  // A stop taken on the way is answered here, once this is known (still, or why not).
  std::optional<Reading> wait_still(Clock::time_point not_before, bool * stopped, bool * timed_out);
  std::optional<Reading> wait_still_reading(
    Clock::time_point not_before, bool * stopped, bool * timed_out);
  void answer_stop(const Outcome & outcome);
  // Still: not busy, and the width within hand_still_width_mm of `since`, for hand_still_min_ms.
  // `since` is the first read of that run (reset when busy or the width moves).
  bool settled(std::optional<Reading> & since, const Reading & r) const;
  // The longest gap between two reads that still counts as one run (and as current).
  std::chrono::milliseconds max_read_gap() const
  {
    return std::chrono::milliseconds(2 * config_.poll_ms + config_.call_timeout_ms);
  }
  void publish(const Reading & r);
  void lose(const std::string & why);
  void settle_board();
  bool take_stop();  // a stop asked for and not yet taken
  void end_worker();

  rclcpp::Logger logger_ = rclcpp::get_logger("CobottaHand");
  HandConfig config_;
  BcapLink link_;
  std::uint32_t controller_handle_ = 0;
  std::shared_ptr<Board> board_;

  // Interfaces.
  double seq_command_ = 0, kind_command_ = 0, width_command_ = 0, speed_command_ = 0,
    force_command_ = 0, stop_command_ = 0;
  double done_state_ = 0, result_state_ = 0, result_width_state_ = 0, stop_done_state_ = 0,
    stop_result_state_ = 0, stop_width_state_ = 0, width_state_ = 0, moving_state_ = 0, status_state_ = 0,
    faulted_state_ = 0;
  double last_seq_seen_ = 0.0, last_stop_seen_ = 0.0;  // write() only
  double reading_state_ = 0;
  std::optional<double> stop_unanswered_;  // worker only: a HandStop sent, its stop_seq

  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool running_ = false;            // mutex_
  std::optional<Request> pending_;  // mutex_
  bool request_running_ = false;    // mutex_
  std::optional<double> stop_pending_;  // mutex_: the stop_seq asked for
  // What the worker said, for read() to hand out (mutex_).
  double done_seq_ = 0.0, stop_done_seq_ = 0.0;
  Outcome done_, stop_done_;
  double width_mm_ = std::numeric_limits<double>::quiet_NaN();
  bool moving_ = false;
  double readings_ = 0.0;  // counts the reads: a new number is a new measurement
  Clock::time_point last_read_at_{};  // the newest read of any kind (none: the epoch)
  std::mutex send_mutex_;  // held while a move or grip is sent (and by end_worker)
  bool sent_ = false;  // worker thread only: the request being run was sent
  // Worker thread only: the widest width read since a move was sent, starting from the width read
  // right before it (NaN: no move running). A move only opens, so a read narrower than it by more
  // than hand_still_width_mm is a closing nobody asked for (the pendant opened the fingers past
  // the target after that read, say): blocked at once, and HandStop until it is accepted.
  double move_widest_mm_ = std::numeric_limits<double>::quiet_NaN();
  bool closed_during_move_ = false;  // worker thread only
  bool closing_stop_taken_ = false;  // worker thread only: a HandStop for it was accepted
  // Worker thread only: the still read a move's sending step ended on (none: it read none still).
  // A move that was not sent hands it on to the idle watch, so a change after it is seen.
  std::optional<Reading> send_step_still_;
  bool send_step_read_ = false;  // worker thread only: a move's sending step read the hand
  HandStatus status_ = HandStatus::kUnknown;
  bool faulted_ = false;
  std::string fault_;
};

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__COBOTTA_HAND_HPP_
