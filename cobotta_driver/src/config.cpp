#include "cobotta_driver/config.hpp"

#include <cmath>
#include <cstdlib>
#include <string>
#include <unordered_map>

namespace cobotta_driver
{

namespace
{
using Params = std::unordered_map<std::string, std::string>;

std::optional<std::string> text(const Params & p, const std::string & key)
{
  auto it = p.find(key);
  if (it == p.end()) {return std::nullopt;}
  return it->second;
}

// A finite number, or nullopt (and `why`) when present and not one.
bool number(const Params & p, const std::string & key, double * out, bool required,
  std::string * why)
{
  auto s = text(p, key);
  if (!s) {
    if (required) {*why = "missing parameter \"" + key + "\"";}
    return !required;
  }
  char * end = nullptr;
  const double v = std::strtod(s->c_str(), &end);
  if (s->empty() || end == s->c_str() || *end != '\0' || !std::isfinite(v)) {
    *why = "parameter \"" + key + "\" is not a finite number: \"" + *s + "\"";
    return false;
  }
  *out = v;
  return true;
}

bool positive(const Params & p, const std::string & key, double * out, bool required,
  std::string * why)
{
  if (!number(p, key, out, required, why)) {return false;}
  if (!(*out > 0.0)) {
    *why = "parameter \"" + key + "\" must be greater than 0";
    return false;
  }
  return true;
}

bool whole(const Params & p, const std::string & key, int * out, int lowest, int highest,
  std::string * why)
{
  double v = *out;
  if (!number(p, key, &v, false, why)) {return false;}
  if (v != std::floor(v) || v < lowest || v > highest) {
    *why = "parameter \"" + key + "\" must be a whole number from " + std::to_string(lowest) +
      " to " + std::to_string(highest);
    return false;
  }
  *out = static_cast<int>(v);
  return true;
}
}  // namespace

std::optional<DriverConfig> parse_config(
  const hardware_interface::HardwareInfo & info, std::string * why)
{
  std::string ignored;
  if (!why) {why = &ignored;}
  DriverConfig c;
  const auto & p = info.hardware_parameters;

  auto ip = text(p, "robot_ip");
  if (!ip || ip->empty()) {*why = "missing parameter \"robot_ip\""; return std::nullopt;}
  c.robot_ip = *ip;
  auto type = text(p, "robot_type_name");
  if (!type || type->empty()) {
    *why = "missing parameter \"robot_type_name\" (what GetRobotTypeName must answer)";
    return std::nullopt;
  }
  c.robot_type_name = *type;
  auto hand = text(p, "hand");
  if (!hand || (*hand != "true" && *hand != "false")) {
    *why = "parameter \"hand\" must be \"true\" (a CobottaHand drives this COBOTTA's hand) or "
      "\"false\"";
    return std::nullopt;
  }
  c.with_hand = *hand == "true";
  auto io = text(p, "io");
  if (!io || (*io != "true" && *io != "false")) {
    *why = "parameter \"io\" must be \"true\" (a CobottaIo drives this COBOTTA's IO) or \"false\"";
    return std::nullopt;
  }
  c.with_io = *io == "true";
  for (auto [key, field] : {
      std::pair<const char *, std::string *>{"provider", &c.provider},
      {"machine", &c.machine}, {"option", &c.option}, {"robot_name", &c.robot_name}})
  {
    if (auto s = text(p, key)) {*field = *s;}
  }
  // These were parameters once. A description that still sets them is refused rather than
  // silently ignored: what is read is fixed (config.hpp).
  for (const char * key : {"motor_state_command", "motor_state_bit", "error_count_command"}) {
    if (text(p, key)) {
      *why = std::string("parameter \"") + key + "\" is not accepted: the driver reads " +
        kMotorStateCommand + " and " + kErrorCountCommand + " only";
      return std::nullopt;
    }
  }

  int port = c.port;
  if (!whole(p, "port", &port, 1, 65535, why)) {return std::nullopt;}
  c.port = static_cast<std::uint16_t>(port);
  if (!whole(p, "connect_timeout_ms", &c.connect_timeout_ms, 1, 60000, why) ||
    !whole(p, "call_timeout_ms", &c.call_timeout_ms, 1, 10000, why) ||
    !whole(p, "read_wait_ms", &c.read_wait_ms, 0, 1000, why))
  {
    return std::nullopt;
  }
  if (c.read_wait_ms >= c.call_timeout_ms) {
    *why = "read_wait_ms must be shorter than call_timeout_ms";
    return std::nullopt;
  }
  int values = static_cast<int>(c.joint_values);
  if (!whole(p, "joint_values", &values, static_cast<int>(kArmJoints), 32, why)) {
    return std::nullopt;
  }
  c.joint_values = static_cast<std::size_t>(values);

  if (!positive(p, "max_step_rad", &c.max_step_rad, true, why) ||
    !positive(p, "still_window_s", &c.still_window_s, false, why) ||
    !positive(p, "still_tolerance_rad", &c.still_tolerance_rad, false, why) ||
    !positive(p, "still_max_gap_s", &c.still_max_gap_s, false, why) ||
    !positive(p, "resume_timeout_s", &c.resume_timeout_s, false, why))
  {
    return std::nullopt;
  }
  // The still window keeps readings for 5 s (arm_policy.cpp): a longer window could never pass.
  if (c.still_window_s > 4.0 || c.still_max_gap_s > c.still_window_s) {
    *why = "still_window_s must be at most 4 s, and still_max_gap_s at most still_window_s";
    return std::nullopt;
  }

  if (info.joints.size() != kArmJoints) {
    *why = "the description names " + std::to_string(info.joints.size()) +
      " joints; COBOTTA has 6";
    return std::nullopt;
  }
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    const auto & joint = info.joints[i];
    std::string jwhy;
    // Joint limits: finite and lower < upper. The lower may be negative.
    if (!number(joint.parameters, "min_rad", &c.min_rad[i], true, &jwhy) ||
      !number(joint.parameters, "max_rad", &c.max_rad[i], true, &jwhy))
    {
      *why = "joint " + joint.name + ": " + jwhy;
      return std::nullopt;
    }
    // Which controller axis this joint is. Joints are sent in the description's order, so the
    // i-th joint must say it is axis i+1: a description with two joints swapped is refused
    // instead of moving the wrong axis.
    double axis = 0.0;
    if (!number(joint.parameters, "axis", &axis, true, &jwhy)) {
      *why = "joint " + joint.name + ": " + jwhy;
      return std::nullopt;
    }
    if (axis != static_cast<double>(i + 1)) {
      *why = "joint " + joint.name + " is number " + std::to_string(i + 1) +
        " in the description but says axis " + std::to_string(axis) +
        ": list the joints in axis order (1 to 6)";
      return std::nullopt;
    }
    if (!(c.min_rad[i] < c.max_rad[i])) {
      *why = "joint " + joint.name + ": min_rad must be below max_rad";
      return std::nullopt;
    }
  }
  return c;
}

}  // namespace cobotta_driver

namespace cobotta_driver
{

std::optional<HandConfig> parse_hand_config(
  const hardware_interface::HardwareInfo & info, std::string * why)
{
  std::string ignored;
  if (!why) {why = &ignored;}
  HandConfig c;
  const auto & p = info.hardware_parameters;
  auto ip = text(p, "robot_ip");
  if (!ip || ip->empty()) {*why = "missing parameter \"robot_ip\""; return std::nullopt;}
  c.robot_ip = *ip;
  auto type = text(p, "robot_type_name");
  if (!type || type->empty()) {
    *why = "missing parameter \"robot_type_name\" (what GetRobotTypeName must answer)";
    return std::nullopt;
  }
  c.robot_type_name = *type;
  for (auto [key, field] : {
      std::pair<const char *, std::string *>{"provider", &c.provider},
      {"machine", &c.machine}, {"option", &c.option}, {"robot_name", &c.robot_name}})
  {
    if (auto s = text(p, key)) {*field = *s;}
  }
  int port = c.port;
  if (!whole(p, "port", &port, 1, 65535, why) ||
    !whole(p, "connect_timeout_ms", &c.connect_timeout_ms, 1, 60000, why) ||
    !whole(p, "call_timeout_ms", &c.call_timeout_ms, 1, 10000, why) ||
    !whole(p, "command_timeout_ms", &c.command_timeout_ms, 1, 10000, why) ||
    !whole(p, "hand_settle_ms", &c.settle_ms, 0, 60000, why) ||
    !whole(p, "hand_poll_ms", &c.poll_ms, 1, 1000, why) ||
    // At least 80 ms: HandBusyState went false about 40 ms before the fingers stopped
    // (2026-11-02); less would take a slow motion's last 40 ms for still.
    !whole(p, "hand_still_min_ms", &c.still_min_ms, 80, 5000, why) ||
    !whole(p, "hand_motion_timeout_ms", &c.motion_timeout_ms, 1, 120000, why))
  {
    return std::nullopt;
  }
  c.port = static_cast<std::uint16_t>(port);
  // The limits have no defaults: without them, the hand services refuse to load (design §5).
  if (!number(p, "hand_min_width_mm", &c.min_width_mm, true, why) ||
    !positive(p, "hand_max_width_mm", &c.max_width_mm, true, why) ||
    !positive(p, "hand_max_speed_mm_s", &c.max_speed_mm_s, true, why) ||
    !positive(p, "hand_speed_at_full_mm_s", &c.speed_at_full_mm_s, true, why) ||
    !positive(p, "hand_max_force_n", &c.max_force_n, true, why) ||
    !positive(p, "hand_width_tolerance_mm", &c.width_tolerance_mm, true, why) ||
    !positive(p, "hand_still_width_mm", &c.still_width_mm, false, why) ||
    // Optional (unset: grips are refused), but when written, a speed.
    (text(p, "hand_grip_speed_on_pendant_mm_s") &&
    !positive(p, "hand_grip_speed_on_pendant_mm_s", &c.grip_speed_on_pendant_mm_s, true, why)))
  {
    return std::nullopt;
  }
  if (c.max_force_n > 20.0) {
    // COBOTTA's electric gripper is rated 20 N (the cell: "把持力 20 N").
    *why = "hand_max_force_n must be at most 20 (the gripper's rating)";
    return std::nullopt;
  }
  if (!(c.min_width_mm >= 0.0 && c.min_width_mm < c.max_width_mm)) {
    *why = "hand_min_width_mm must be at least 0 and below hand_max_width_mm";
    return std::nullopt;
  }
  // Below half the travel (closed and open told apart), and the still width below it.
  if (!(c.width_tolerance_mm < (c.max_width_mm - c.min_width_mm) / 2.0) ||
    !(c.still_width_mm < c.width_tolerance_mm))
  {
    *why = "hand_width_tolerance_mm must be under half of (hand_max_width_mm - hand_min_width_mm),"
      " and hand_still_width_mm under it";
    return std::nullopt;
  }
  return c;
}

std::optional<IoConfig> parse_io_config(
  const hardware_interface::HardwareInfo & info, std::string * why)
{
  std::string ignored;
  if (!why) {why = &ignored;}
  IoConfig c;
  const auto & p = info.hardware_parameters;
  auto ip = text(p, "robot_ip");
  if (!ip || ip->empty()) {*why = "missing parameter \"robot_ip\""; return std::nullopt;}
  c.robot_ip = *ip;
  auto type = text(p, "robot_type_name");
  if (!type || type->empty()) {
    *why = "missing parameter \"robot_type_name\" (what GetRobotTypeName must answer)";
    return std::nullopt;
  }
  c.robot_type_name = *type;
  for (auto [key, field] : {
      std::pair<const char *, std::string *>{"provider", &c.provider},
      {"machine", &c.machine}, {"option", &c.option}, {"robot_name", &c.robot_name}})
  {
    if (auto s = text(p, key)) {*field = *s;}
  }
  int port = c.port;
  if (!whole(p, "port", &port, 1, 65535, why) ||
    !whole(p, "connect_timeout_ms", &c.connect_timeout_ms, 1, 60000, why) ||
    !whole(p, "call_timeout_ms", &c.call_timeout_ms, 1, 10000, why) ||
    !whole(p, "state_period_ms", &c.state_period_ms, 20, 60000, why) ||
    !whole(p, "power_timeout_ms", &c.power_timeout_ms, 0, 60000, why))
  {
    return std::nullopt;
  }
  c.port = static_cast<std::uint16_t>(port);
  // Required, even when empty: which outputs may be written is said, never assumed.
  auto list = text(p, "io_writable_outputs");
  if (!list) {
    *why = "missing parameter \"io_writable_outputs\" (the outputs that may be written, "
      "comma separated; \"\" for none)";
    return std::nullopt;
  }
  std::string item;
  auto take = [&]() {
      if (item.empty()) {return true;}
      char * end = nullptr;
      const long n = std::strtol(item.c_str(), &end, 10);
      if (*end != '\0' || n < 0 || n > kLargestIoNumber) {
        *why = "io_writable_outputs: \"" + item + "\" is not an IO number from 0 to " +
          std::to_string(kLargestIoNumber);
        return false;
      }
      c.writable_outputs.push_back(static_cast<int>(n));
      item.clear();
      return true;
    };
  for (char ch : *list) {
    if (ch == ',' || ch == ' ') {
      if (!take()) {return std::nullopt;}
    } else {
      item += ch;
    }
  }
  if (!take()) {return std::nullopt;}
  return c;
}

}  // namespace cobotta_driver
