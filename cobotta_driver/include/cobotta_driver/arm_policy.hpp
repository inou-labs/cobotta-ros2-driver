// The arm's decisions, without sockets (design §4): what may be sent, when to stop, when the
// arm is still, when the supervisor's permission to go again holds. Tested on their own.
#ifndef COBOTTA_DRIVER__ARM_POLICY_HPP_
#define COBOTTA_DRIVER__ARM_POLICY_HPP_

#include <array>
#include <chrono>
#include <deque>
#include <optional>
#include <string>

#include "cobotta_driver/config.hpp"

namespace cobotta_driver
{

using Joints = std::array<double, kArmJoints>;
using Clock = std::chrono::steady_clock;

bool all_finite(const Joints & j);
double largest_difference(const Joints & a, const Joints & b);

// "" when `command` may be sent after `last_sent`; why not otherwise (not finite, outside the
// joint limits, a step larger than max_step_rad).
std::string judge_command(const DriverConfig & config, const Joints & command,
  const Joints & last_sent);

// Design §4 "止めてほしいとき", the inferred path: the command has equalled the reading it was
// handed, and has stayed there for the next cycle too, and the arm was moving when that began (JTC cancelled a moving goal and
// holds the reading). An arm already still whose command echoes its reading is left alone.
// "Moving" is judged over the last kMovingCycles readings and commands (any change of the command
// counts, so a very slow move does too); a missed
// reading neither confirms nor breaks an echo while the command stays the same.
class StopInference
{
public:
  // One cycle: the command written and the reading read() handed out before it.
  // True when the arm should be stopped.
  bool feed(const Joints & command, const std::optional<Joints> & reading, double moving_rad);
  void reset();

  static constexpr std::size_t kMovingCycles = 10;

private:
  std::deque<Joints> recent_;
  std::deque<Joints> recent_commands_;
  int echoed_cycles_ = 0;
  Joints echoed_command_{};
  bool moved_ = false;
};

// Still, the supervisor's way (design §4): every reading in the last `still_window_s` within
// `still_tolerance_rad` of the first in it, no gap above `still_max_gap_s`, the newest fresh.
class StillWindow
{
public:
  void add(Clock::time_point at, const Joints & reading);
  // A cycle without a reading: a gap. The window starts again.
  void miss();
  bool still(const DriverConfig & config, Clock::time_point now) const;
  void reset() {readings_.clear();}

private:
  std::deque<std::pair<Clock::time_point, Joints>> readings_;
};

// The supervisor's permission to enter slave mode again (`~/arm/resume`): one use, tied to the
// trajectory's start, gone after `resume_timeout_s` or a hold.
class ResumeGrant
{
public:
  void grant(const Joints & start, Clock::time_point at) {start_ = start; at_ = at;}
  void drop() {start_.reset();}
  // Whether `command` may enter now: granted, not expired, within max_step_rad of the start.
  bool admits(const DriverConfig & config, const Joints & command, Clock::time_point now) const;
  bool granted() const {return start_.has_value();}

private:
  std::optional<Joints> start_;
  Clock::time_point at_{};
};

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__ARM_POLICY_HPP_
