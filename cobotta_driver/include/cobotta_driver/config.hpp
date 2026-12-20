// The hardware parameters of CobottaSystem (config/cobotta_hardware_template.yaml), checked.
#ifndef COBOTTA_DRIVER__CONFIG_HPP_
#define COBOTTA_DRIVER__CONFIG_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "hardware_interface/hardware_info.hpp"

namespace cobotta_driver
{

constexpr std::size_t kArmJoints = 6;

struct DriverConfig
{
  std::string robot_ip;
  std::uint16_t port = 5007;
  int connect_timeout_ms = 2000;
  // The communication deadline (design §3): a call unanswered for this long poisons the link.
  int call_timeout_ms = 100;
  // The cycle deadline (design §4): how long read() waits within one cycle.
  int read_wait_ms = 6;

  // What the controller is asked to say it is (GetRobotTypeName). Required.
  std::string robot_type_name;
  std::string provider = "CaoProv.DENSO.VRC";
  std::string machine = "localhost";
  std::string option;
  std::string robot_name = "Arm";
  // Whether the motors are on: Controller_Execute(motor_state_command), this bit of its answer.
  std::string motor_state_command = "SysState";
  int motor_state_bit = 2;
  // How many errors the controller holds: Controller_Execute(error_count_command).
  std::string error_count_command = "GetCurErrorCount";
  // How many values CurJnt and slvMove carry (6 joints and 2 more on COBOTTA, measured
  // 2026-11-02). The extra values are sent back as they were read.
  std::size_t joint_values = 8;

  std::array<double, kArmJoints> min_rad{};
  std::array<double, kArmJoints> max_rad{};
  double max_step_rad = 0.0;  // the largest change of a joint's command in one cycle. Required.

  double still_window_s = 0.3;
  double still_tolerance_rad = 0.002;
  double still_max_gap_s = 0.05;
  double resume_timeout_s = 1.0;
};

// nullopt and `why` when a parameter is missing, not a number, not finite or out of order.
std::optional<DriverConfig> parse_config(
  const hardware_interface::HardwareInfo & info, std::string * why);

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__CONFIG_HPP_
