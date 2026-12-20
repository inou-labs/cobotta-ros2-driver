// A fake COBOTTA on 127.0.0.1: a b-CAP server that plays the controller (design §6).
//
// It holds eight joint values (degrees), answers the calls cobotta_driver makes, answers slvMove
// on its own 8 ms clock (synchronous slave mode), and records every command string it is sent,
// so the tests can see that the driver never sent Motor, ClearError and the rest.
// Passing against it says nothing about the real controller.
#ifndef FAKE_COBOTTA_HPP_
#define FAKE_COBOTTA_HPP_

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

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
  std::string robot_type_name = "CVR038A1-NV6-NN";

private:
  void serve();
  void session(int fd);
  std::string answer(const std::string & frame, bool * close);

  int listen_fd_ = -1;
  int port_ = 0;
  std::atomic<bool> running_{true};
  std::thread thread_;
  mutable std::mutex mutex_;
  std::array<double, 8> joints_deg_{0, 0, 90, 0, 90, 0, 0, 0};
  std::vector<std::string> commands_;
  std::atomic<bool> slave_{false};
  std::int64_t next_tick_ns_ = 0;
};

}  // namespace cobotta_driver

#endif  // FAKE_COBOTTA_HPP_
