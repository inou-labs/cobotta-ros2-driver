// A ros2_control description for the tests, written the way a xacro would write it.
#ifndef DESCRIPTION_HPP_
#define DESCRIPTION_HPP_

#include <map>
#include <string>

#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_info.hpp"

namespace cobotta_driver
{

using ParamMap = std::map<std::string, std::string>;

inline ParamMap test_params(int port)
{
  return {
    {"robot_ip", "127.0.0.1"},
    {"port", std::to_string(port)},
    {"robot_type_name", "CVR038A1-NV6-NN"},
    {"call_timeout_ms", "100"},
    {"read_wait_ms", "6"},
    {"max_step_rad", "0.02"},
    {"still_window_s", "0.1"},
    {"still_tolerance_rad", "0.002"},
    {"still_max_gap_s", "0.05"},
    {"resume_timeout_s", "1.0"},
    {"hand", "false"},
    {"io", "false"},
  };
}

// `swap_axes_1_2`: joint_1 and joint_2 listed the other way round (each still saying its axis).
inline hardware_interface::HardwareInfo description(
  const ParamMap & hardware, bool gpio = true, bool swap_axes_1_2 = false)
{
  std::string urdf = "<?xml version=\"1.0\"?><robot name=\"cobotta\"><link name=\"base_link\"/>";
  for (int i = 0; i < 6; ++i) {
    const std::string n = std::to_string(i + 1);
    const std::string parent = i == 0 ? "base_link" : "link" + std::to_string(i);
    urdf += "<link name=\"link" + n + "\"/><joint name=\"joint_" + n + "\" type=\"revolute\">"
      "<parent link=\"" + parent + "\"/><child link=\"link" + n + "\"/><axis xyz=\"0 0 1\"/>"
      "<limit lower=\"-3\" upper=\"3\" effort=\"1\" velocity=\"1\"/></joint>";
  }
  urdf += "<ros2_control name=\"cobotta\" type=\"system\"><hardware>"
    "<plugin>cobotta_driver/CobottaSystem</plugin>";
  for (const auto & [k, v] : hardware) {urdf += "<param name=\"" + k + "\">" + v + "</param>";}
  urdf += "</hardware>";
  for (int k = 0; k < 6; ++k) {
    const int i = swap_axes_1_2 && k < 2 ? 1 - k : k;
    urdf += "<joint name=\"joint_" + std::to_string(i + 1) + "\">"
      "<param name=\"axis\">" + std::to_string(i + 1) + "</param>"
      "<param name=\"min_rad\">-2.5</param><param name=\"max_rad\">2.5</param>"
      "<command_interface name=\"position\"/><state_interface name=\"position\"/></joint>";
  }
  if (gpio) {
    urdf += "<gpio name=\"arm\"><command_interface name=\"hold_request\"/>"
      "<command_interface name=\"resume_request\"/>";
    for (int i = 1; i <= 6; ++i) {
      urdf += "<command_interface name=\"resume_start_" + std::to_string(i) + "\"/>";
    }
    urdf += "<state_interface name=\"held\"/><state_interface name=\"faulted\"/>"
      "<state_interface name=\"hold_done\"/><state_interface name=\"still_held\"/></gpio>";
  }
  urdf += "</ros2_control></robot>";
  return hardware_interface::parse_control_resources_from_urdf(urdf).at(0);
}

inline ParamMap hand_params(int port)
{
  return {
    {"robot_ip", "127.0.0.1"},
    {"port", std::to_string(port)},
    {"robot_type_name", "CVR038A1-NV6-NN"},
    {"call_timeout_ms", "100"},
    {"command_timeout_ms", "200"},
    {"hand_min_width_mm", "0"},
    {"hand_max_width_mm", "29.91"},
    {"hand_max_speed_mm_s", "47"},
    {"hand_speed_at_full_mm_s", "47"},
    {"hand_max_force_n", "10"},
    {"hand_grip_speed_on_pendant_mm_s", "5.5"},
    {"hand_width_tolerance_mm", "1.5"},
    {"hand_settle_ms", "100"},
    {"hand_poll_ms", "20"},
    {"hand_motion_timeout_ms", "5000"},
  };
}

inline hardware_interface::HardwareInfo hand_description(const ParamMap & hardware)
{
  std::string urdf = "<?xml version=\"1.0\"?><robot name=\"cobotta\"><link name=\"base_link\"/>"
    "<ros2_control name=\"cobotta_hand\" type=\"system\"><hardware>"
    "<plugin>cobotta_driver/CobottaHand</plugin>";
  for (const auto & [k, v] : hardware) {urdf += "<param name=\"" + k + "\">" + v + "</param>";}
  urdf += "</hardware><gpio name=\"hand\">";
  for (const char * c : {"request_seq", "request_kind", "request_width_mm", "request_speed_mm_s",
      "request_force_n", "stop_seq"})
  {
    urdf += std::string("<command_interface name=\"") + c + "\"/>";
  }
  for (const char * s : {"request_done", "request_result", "request_width_mm", "stop_done",
      "stop_result", "width_mm", "moving", "status", "faulted", "reading_seq",
      "stop_width_mm"})
  {
    urdf += std::string("<state_interface name=\"") + s + "\"/>";
  }
  urdf += "</gpio></ros2_control></robot>";
  return hardware_interface::parse_control_resources_from_urdf(urdf).at(0);
}

inline ParamMap io_params(int port)
{
  return {
    {"robot_ip", "127.0.0.1"},
    {"port", std::to_string(port)},
    {"robot_type_name", "CVR038A1-NV6-NN"},
    {"call_timeout_ms", "100"},
    {"io_writable_outputs", "24, 25"},
    {"state_period_ms", "50"},
  };
}

inline hardware_interface::HardwareInfo io_description(const ParamMap & hardware)
{
  std::string urdf = "<?xml version=\"1.0\"?><robot name=\"cobotta\"><link name=\"base_link\"/>"
    "<ros2_control name=\"cobotta_io\" type=\"system\"><hardware>"
    "<plugin>cobotta_driver/CobottaIo</plugin>";
  for (const auto & [k, v] : hardware) {urdf += "<param name=\"" + k + "\">" + v + "</param>";}
  urdf += "</hardware><gpio name=\"io\">";
  for (const char * c : {"request_seq", "request_kind", "request_number", "request_value"}) {
    urdf += std::string("<command_interface name=\"") + c + "\"/>";
  }
  for (const char * st : {"request_done", "request_result", "request_value", "motor_on",
      "error_count", "error_code", "reading_seq", "faulted"})
  {
    urdf += std::string("<state_interface name=\"") + st + "\"/>";
  }
  urdf += "</gpio></ros2_control></robot>";
  return hardware_interface::parse_control_resources_from_urdf(urdf).at(0);
}

}  // namespace cobotta_driver

#endif  // DESCRIPTION_HPP_
