// A fake COBOTTA on 127.0.0.1: a b-CAP server that plays the controller (design §6).
//
// It holds eight joint values (degrees), answers the calls cobotta_driver makes, answers slvMove
// on its own 8 ms clock (synchronous slave mode), and records every command string it is sent,
// so the tests can see that the driver never sent Motor, ClearError and the rest.
// The hand: a width (mm) that moves at a constant speed toward where HandMoveA or HandMoveH sent
// it, stopping at `hand_object_mm` when closing onto it. Each connection is served on its own
// thread (the arm and the hand connect separately).
// Passing against it says nothing about the real controller.
#ifndef FAKE_COBOTTA_HPP_
#define FAKE_COBOTTA_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "cobotta_driver/bcap.hpp"

namespace cobotta_driver
{

class FakeCobotta
{
public:
  // port 0: any free port (see port()).
  explicit FakeCobotta(int port = 0);
  ~FakeCobotta();
  FakeCobotta(const FakeCobotta &) = delete;
  FakeCobotta & operator=(const FakeCobotta &) = delete;

  int port() const {return port_;}

  // How many times a command string (Robot_Execute / Controller_Execute) was sent.
  std::size_t count(const std::string & command) const;
  std::vector<std::string> commands() const;
  void forget_commands();

  std::array<double, 8> joints_deg() const;
  void set_joints_deg(const std::array<double, 8> & j);
  bool slave() const {return slave_;}

  // Faults to inject.
  std::atomic<bool> motors_on{true};
  std::atomic<int> errors{0};
  std::atomic<bool> refuse_take_arm{false};
  std::atomic<bool> fail_slv_move{false};
  std::atomic<bool> nan_in_cur_jnt{false};
  std::atomic<bool> bool_cur_jnt{false};
  std::atomic<bool> bool_error_count{false};  // GetCurErrorCount answers BOOL FALSE  // CurJnt answers 8 BOOLs (a wrong type, right length)
  std::atomic<bool> fail_recv_format{false};  // slvRecvFormat refused
  std::atomic<bool> swallow_replies{false};  // stops answering (the call stays unanswered)
  std::atomic<bool> close_on_slv_move{false};  // closes the connection instead of answering
  std::atomic<int> reply_delay_ms{0};
  std::atomic<bool> swallow_take_arm{false};  // TakeArm is done, its answer lost
  std::atomic<bool> swallow_leave{false};  // slvChangeMode(0) is done, its answer lost
  std::atomic<bool> fail_leave{false};  // slvChangeMode(0) refused
  std::atomic<bool> fail_give_arm{false};
  // The arm moves by this (joint 1, deg) when SysState is read: it moved while being checked.
  std::atomic<double> move_on_sys_state_deg{0.0};
  // Power (2026-12-22). TakeArm is held by one connection at a time (another's is refused, as the
  // controller's arm semaphore); Motor needs it; ClearError sets errors to 0.
  std::atomic<bool> refuse_motor{false};
  std::atomic<bool> ignore_motor{false};        // Motor answered, the motors unchanged
  std::atomic<bool> refuse_clear_error{false};
  std::atomic<bool> ignore_clear_error{false};  // ClearError answered, the errors stay
  std::atomic<bool> refuse_motion_preparation{false};
  std::atomic<int> power_reply_delay_ms{0};     // Motor, MotionPreparation, ClearError answered this late
  // The arm moves by this (joint 1, deg) on MotionPreparation (it may, on the real one).
  std::atomic<double> move_on_motion_preparation_deg{0.0};
  bool arm_held_by_someone() const;
  std::string robot_type_name = "CVR038A1-NV6-NN";

  // The hand.
  double hand_width_mm() const;
  void set_hand_width_mm(double w);
  bool hand_moving() const;
  // The arguments of the last Controller_Execute of `command` (HandMoveA, HandMoveH, ...).
  bcap::Value last_args(const std::string & command) const;
  std::atomic<double> hand_full_speed_mm_s{47.0};  // HandMoveA at 100 %
  std::atomic<double> hand_grip_speed_mm_s{5.5};   // HandMoveH (the pendant's)
  // Something between the fingers this wide (mm); below 0: nothing.
  std::atomic<double> hand_object_mm{-1.0};
  // HandBusyState goes false this long before the fingers stop (2026-11-02: about 40 ms).
  std::atomic<int> hand_busy_ends_early_ms{0};
  std::atomic<bool> refuse_hand{false};  // HandMoveA and HandMoveH refused
  std::atomic<bool> ignore_hand_stop{false};  // HandStop answered, the fingers go on
  std::atomic<int> refuse_hand_stops{0};
  std::atomic<int> hand_stop_delay_ms{0};
  // Once a HandStop is taken, every later one is refused.
  std::atomic<bool> on_hand_stop_taken_refuse_next{false};  // HandStop answered this late (outside the fake's lock)  // the next this many HandStop are refused (an error)
  // The fingers are put at this width at once (the pendant, say), and go on toward where the last
  // command sent them, at the same speed.
  void jump_hand_keeping_target(double w);
  // The fingers move without a command (from the pendant, say).
  void move_hand_externally(double to_mm, double speed_mm_s);
  // Every reply to this Controller_Execute command is lost from now on ("" for none). The command
  // is still carried out (a HandMoveA moves the fingers).
  void swallow(const std::string & command);
  // Called on each HandCurPos from now on (outside the fake's lock, on its thread), with the
  // number of HandCurPos since it was set (1 for the first): a point to act at, in order.
  void on_hand_cur_pos(std::function<void(int)> hook);

  // The IO: controller variables "IO<number>" (BOOL).
  bool io(int number) const;
  void set_io(int number, bool value);
  std::size_t io_writes() const;  // Variable_PutValue calls
  std::atomic<bool> refuse_io{false};       // Controller_GetVariable refused
  std::atomic<bool> ignore_io_write{false};  // Variable_PutValue answered, the value unchanged
  std::atomic<bool> swallow_io_write{false};  // Variable_PutValue carried out, its reply lost
  std::atomic<bool> refuse_io_read_after_write{false};  // Variable_GetValue refused after a put
  std::atomic<bool> refuse_io_reads{false};  // every Variable_GetValue refused
  std::atomic<int> io_variables_asked{0};  // Controller_GetVariable calls (counted on arrival)
  std::atomic<std::int32_t> error_code{static_cast<std::int32_t>(0x84201001u)};  // GetCurErrorInfo

private:
  void serve();
  void session(int fd);
  std::string answer(const std::string & frame, bool * close, bool * entered_slave, int session);
  // The hand at time `t` (mutex_ held).
  void advance_hand(std::int64_t t);

  int listen_fd_ = -1;
  int port_ = 0;
  std::atomic<bool> running_{true};
  std::thread thread_;
  mutable std::mutex mutex_;
  std::mutex hook_mutex_;
  std::function<void(int)> hand_cur_pos_hook_;
  int hand_cur_pos_count_ = 0;
  std::array<double, 8> joints_deg_{0, 0, 90, 0, 90, 0, 0, 0};
  std::vector<std::string> commands_;
  std::atomic<bool> slave_{false};
  int arm_holder_ = -1;  // the session holding TakeArm (mutex_), -1 none
  std::int64_t next_tick_ns_ = 0;
  std::vector<std::thread> sessions_;
  std::map<std::string, bcap::Value> last_args_;
  std::map<int, bool> io_;
  std::map<std::uint32_t, int> variables_;  // handle -> IO number
  std::uint32_t next_variable_ = 100;
  std::size_t io_writes_ = 0;
  std::string swallow_command_;
  double hand_width_mm_ = 29.91;
  double hand_from_mm_ = 29.91, hand_to_mm_ = 29.91, hand_speed_mm_s_ = 0.0;
  std::int64_t hand_started_ns_ = 0;
};

}  // namespace cobotta_driver

#endif  // FAKE_COBOTTA_HPP_
