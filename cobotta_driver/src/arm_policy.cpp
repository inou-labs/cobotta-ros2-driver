#include "cobotta_driver/arm_policy.hpp"

#include <cmath>
#include <cstdio>

namespace cobotta_driver
{

bool all_finite(const Joints & j)
{
  for (double v : j) {
    if (!std::isfinite(v)) {return false;}
  }
  return true;
}

double largest_difference(const Joints & a, const Joints & b)
{
  double out = 0.0;
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    const double d = std::fabs(a[i] - b[i]);
    if (!std::isfinite(d)) {return INFINITY;}
    out = std::max(out, d);
  }
  return out;
}

std::string judge_command(const DriverConfig & config, const Joints & command,
  const Joints & last_sent)
{
  if (!all_finite(command)) {return "the command is not finite";}
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    if (command[i] < config.min_rad[i] || command[i] > config.max_rad[i]) {
      char text[160];
      std::snprintf(text, sizeof(text), "joint %zu command %.4f rad is outside [%.4f, %.4f]",
        i + 1, command[i], config.min_rad[i], config.max_rad[i]);
      return text;
    }
  }
  const double step = largest_difference(command, last_sent);
  if (!(step <= config.max_step_rad)) {
    char text[160];
    std::snprintf(text, sizeof(text), "a step of %.4f rad in one cycle (max_step_rad %.4f)",
      step, config.max_step_rad);
    return text;
  }
  return "";
}

bool StopInference::feed(
  const Joints & command, const std::optional<Joints> & reading, double moving_rad)
{
  // What the command is compared with: this cycle's reading, or when it is missing, the last
  // one handed out (JTC holds that one when it cancels in such a cycle).
  const std::optional<Joints> basis = reading ? reading :
    (recent_.empty() ? std::nullopt : std::optional<Joints>(recent_.back()));
  bool moving = false;
  if (basis) {
    for (const auto & earlier : recent_) {
      moving = moving || largest_difference(*basis, earlier) > moving_rad;
    }
  }
  // JTC was commanding motion: any change of the command in the recent cycles, however slow
  // (a move below moving_rad over the window would not show in the readings).
  for (const auto & earlier : recent_commands_) {
    moving = moving || largest_difference(command, earlier) > 1e-9;
  }
  recent_commands_.push_back(command);
  if (recent_commands_.size() > kMovingCycles) {recent_commands_.pop_front();}
  if (reading) {
    recent_.push_back(*reading);
    if (recent_.size() > kMovingCycles) {recent_.pop_front();}
  }
  if (!basis) {
    echoed_cycles_ = 0;
    moved_ = false;
    return false;
  }
  if (echoed_cycles_ > 0 && largest_difference(command, echoed_command_) < 1e-9) {
    // The command still holds the reading it echoed: the hold goes on, whether or not the arm
    // (lagging, decelerating) reads the same now. Only a new reading counts a cycle.
    if (reading) {++echoed_cycles_;}
  } else if (largest_difference(command, *basis) < 1e-9) {
    // The command began to echo the reading: whether the arm was moving then.
    moved_ = moving;
    echoed_cycles_ = 1;
    echoed_command_ = command;
  } else {
    echoed_cycles_ = 0;
    moved_ = false;
  }
  return echoed_cycles_ >= 2 && moved_;
}

void StopInference::reset()
{
  recent_.clear();
  recent_commands_.clear();
  echoed_cycles_ = 0;
  moved_ = false;
}

void StillWindow::add(Clock::time_point at, const Joints & reading)
{
  readings_.emplace_back(at, reading);
  // Kept a little longer than any window that is asked about.
  while (readings_.size() > 1 && at - readings_.front().first > std::chrono::seconds(5)) {
    readings_.pop_front();
  }
}

void StillWindow::miss() {readings_.clear();}

bool StillWindow::still(const DriverConfig & config, Clock::time_point now) const
{
  if (readings_.empty()) {return false;}
  const auto window = std::chrono::duration<double>(config.still_window_s);
  const auto gap = std::chrono::duration<double>(config.still_max_gap_s);
  if (now - readings_.back().first > gap) {return false;}  // the newest is not fresh
  // The readings in the window, and the one just before it (so the window is covered).
  std::size_t first = readings_.size() - 1;
  while (first > 0 && now - readings_[first].first < window) {--first;}
  if (now - readings_[first].first < window) {return false;}  // not long enough yet
  for (std::size_t i = first + 1; i < readings_.size(); ++i) {
    if (readings_[i].first - readings_[i - 1].first > gap) {return false;}
    if (!(largest_difference(readings_[i].second, readings_[first].second) <=
      config.still_tolerance_rad))
    {
      return false;
    }
  }
  return true;
}

bool ResumeGrant::admits(
  const DriverConfig & config, const Joints & command, Clock::time_point now) const
{
  if (!start_) {return false;}
  if (now - at_ > std::chrono::duration<double>(config.resume_timeout_s)) {return false;}
  return largest_difference(command, *start_) <= config.max_step_rad;
}

}  // namespace cobotta_driver
