// The hardware parameters of CobottaSystem (config/cobotta_hardware_template.yaml), checked.
#ifndef COBOTTA_DRIVER__CONFIG_HPP_
#define COBOTTA_DRIVER__CONFIG_HPP_

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"

namespace cobotta_driver
{

constexpr std::size_t kArmJoints = 6;

// What the driver reads before it enters slave mode. Fixed, not parameters: a string that reaches
// Controller_Execute could name a command that changes the controller (ClearError, Motor).
constexpr const char * kMotorStateCommand = "SysState";  // bit 2: the motors are on
constexpr int kMotorStateBit = 2;
constexpr const char * kErrorCountCommand = "GetCurErrorCount";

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
  // Whether this COBOTTA's hand is driven too (a CobottaHand component). Required: with a hand,
  // the arm does not enter slave mode until the hand has configured and been read still, in
  // whatever order the components come up.
  bool with_hand = false;
  bool with_io = false;
  std::string provider = "CaoProv.DENSO.VRC";
  std::string machine = "localhost";
  std::string option;
  std::string robot_name = "Arm";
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

// The hand (CobottaHand): its own b-CAP connection to the same controller (design §5). Widths
// are HandCurPos's (the gap between the fingers), speeds the width's change.
struct HandConfig
{
  std::string robot_ip;
  std::uint16_t port = 5007;
  int connect_timeout_ms = 2000;
  int call_timeout_ms = 100;      // reads (HandCurPos, HandBusyState)
  int command_timeout_ms = 200;   // HandMoveA, HandMoveH, HandStop (2026-11-02: 121-131 ms)
  std::string robot_type_name;
  std::string provider = "CaoProv.DENSO.VRC";
  std::string machine = "localhost";
  std::string option;
  std::string robot_name = "Arm";

  double min_width_mm = 0.0;      // fully closed; also the width a grip that met nothing ends at
  double max_width_mm = 0.0;
  double max_speed_mm_s = 0.0;    // the fastest a move may be asked for
  double speed_at_full_mm_s = 0.0;  // the speed at HandMoveA's 100 % (the % denominator)
  double max_force_n = 0.0;
  // The grip speed set on the pendant (no command sets or reads it). Unset: grips are refused.
  double grip_speed_on_pendant_mm_s = 0.0;
  double width_tolerance_mm = 0.0;  // "at the width asked for", and "closed to the end"
  double still_width_mm = 0.05;   // reads this close, none busy, for still_min_ms: still
  // HandBusyState goes false about 40 ms before the fingers stop (2026-11-02): not busy for this
  // long, without the width moving, is still.
  int still_min_ms = 100;
  int settle_ms = 900;            // a command is not judged finished before this
  int poll_ms = 50;               // the gap between the reads that judge stillness
  int motion_timeout_ms = 15000;  // a move or grip not still by then: not known where it is
};

std::optional<HandConfig> parse_hand_config(
  const hardware_interface::HardwareInfo & info, std::string * why);

// The IO and the controller's state (CobottaIo): its own b-CAP connection (design §5).
struct IoConfig
{
  std::string robot_ip;
  std::uint16_t port = 5007;
  int connect_timeout_ms = 2000;
  // Variables took up to 16.5 ms on the cell's COBOTTA (2026-11-02); a call has this long.
  int call_timeout_ms = 100;
  std::string robot_type_name;
  std::string provider = "CaoProv.DENSO.VRC";
  std::string machine = "localhost";
  std::string option;
  std::string robot_name = "Arm";
  // The outputs that may be written (the manual's IO numbers). Empty: every write is refused.
  std::vector<int> writable_outputs;
  int state_period_ms = 200;  // how often SysState and the errors are read
  // How long each power call (Motor, MotionPreparation, ClearError, ...) may take. 0: the power
  // requests are refused (the default: they are allowed only where it is written).
  int power_timeout_ms = 0;
};

// The highest IO number a request may name.
constexpr int kLargestIoNumber = 2047;

std::optional<IoConfig> parse_io_config(
  const hardware_interface::HardwareInfo & info, std::string * why);

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__CONFIG_HPP_
