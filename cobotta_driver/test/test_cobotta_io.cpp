// CobottaIo against the fake COBOTTA: reading and writing IO, the allowlist, the exclusion with
// the arm, the state reads, and a lost answer.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <thread>

#include "cobotta_driver/board.hpp"
#include "cobotta_driver/cobotta_io.hpp"
#include "cobotta_driver/cobotta_system.hpp"
#include "description.hpp"
#include "fake_cobotta.hpp"

using namespace cobotta_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
constexpr int kRead = 1;
constexpr int kWrite = 2;
constexpr int kEnable = 3;
constexpr int kDisable = 4;
constexpr int kClearError = 5;

int code(IoResult r) {return static_cast<int>(r);}

class CobottaIoTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
    board->arm_present = true;
    board->arm_held = true;
    board->arm_held_until_ns = steady_ns() + 600'000'000'000LL;
  }

  void TearDown() override
  {
    hw.reset();
    board->arm_present = false;
    board->arm_held = false;
    // Never sent by any path (the power requests below send Motor, MotionPreparation and
    // ClearError only when asked).
    for (const char * never : {"ManualReset", "ResetStoState", "ExtSpeed"}) {
      EXPECT_EQ(fake.count(never), 0u) << never;
    }
    if (!power_asked) {
      for (const char * never : {"Motor", "ClearError", "MotionPreparation",
          "ManualResetPreparation"})
      {
        EXPECT_EQ(fake.count(never), 0u) << never;
      }
    }
  }

  CallbackReturn init(ParamMap params = {}, const std::vector<std::string> & drop = {})
  {
    auto p = io_params(fake.port());
    for (auto & [k, v] : params) {p[k] = v;}
    for (auto & k : drop) {p.erase(k);}
    hw = std::make_unique<CobottaIo>();
    auto r = hw->on_init(io_description(p));
    if (r != CallbackReturn::SUCCESS) {return r;}
    states = hw->export_state_interfaces();
    commands = hw->export_command_interfaces();
    return r;
  }

  bool activate()
  {
    if (hw->on_configure(lifecycle) != CallbackReturn::SUCCESS ||
      hw->on_activate(lifecycle) != CallbackReturn::SUCCESS)
    {
      return false;
    }
    // The first state read reads the writable outputs (writes are NOT_READY before); a fake that
    // refuses them leaves it unsettled.
    for (int i = 0; i < 1000 && board->io_unsettled; ++i) {std::this_thread::sleep_for(1ms);}
    fake.io_variables_asked = 0;
    return true;
  }

  void set(const std::string & name, double v)
  {
    for (auto & c : commands) {
      if (c.get_name() == "io/" + name) {(void)c.set_value(v); return;}
    }
    throw std::runtime_error("no command interface " + name);
  }
  double get(const std::string & name)
  {
    for (auto & s : states) {
      if (s.get_name() == "io/" + name) {return s.get_value();}
    }
    return NAN;
  }

  bool cycle_until(std::function<bool()> done, std::chrono::milliseconds timeout = 3000ms)
  {
    rclcpp::Time time(0, 0, RCL_STEADY_TIME);
    rclcpp::Duration period(0, 8000000);
    const auto until = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < until) {
      last_read = hw->read(time, period);
      if (done()) {return true;}
      hw->write(time, period);
      std::this_thread::sleep_for(8ms);
    }
    return false;
  }

  // One request; its IoResult code (-1: no answer in time).
  int request(double kind, double number, double value = 0.0)
  {
    seq += 1.0;
    set("request_kind", kind);
    set("request_number", number);
    set("request_value", value);
    set("request_seq", seq);
    const double s = seq;
    if (!cycle_until([&] {return get("request_done") == s;})) {return -1;}
    return static_cast<int>(get("request_result"));
  }

  FakeCobotta fake;
  std::shared_ptr<Board> board;
  std::unique_ptr<CobottaIo> hw;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp_lifecycle::State lifecycle;
  double seq = 0.0;
  return_type last_read = return_type::OK;
  bool power_asked = false;

  // The power commands sent, in order (state reads and the rest left out).
  std::vector<std::string> power_commands()
  {
    std::vector<std::string> out;
    for (const auto & c : fake.commands()) {
      for (const char * p : {"ManualResetPreparation", "MotionPreparation", "TakeArm", "Motor",
          "GiveArm", "ClearError"})
      {
        if (c == p) {out.push_back(c);}
      }
    }
    return out;
  }
};

TEST_F(CobottaIoTest, RefusesToLoadWithoutItsSettings)
{
  EXPECT_EQ(init({}, {"io_writable_outputs"}), CallbackReturn::ERROR);
  EXPECT_EQ(init({{"io_writable_outputs", "24,x"}}), CallbackReturn::ERROR);
  EXPECT_EQ(init({{"io_writable_outputs", "2048"}}), CallbackReturn::ERROR);
  EXPECT_EQ(init({{"io_writable_outputs", "-1"}}), CallbackReturn::ERROR);
  EXPECT_EQ(init({}, {"robot_type_name"}), CallbackReturn::ERROR);
  EXPECT_EQ(init({{"io_writable_outputs", ""}}), CallbackReturn::SUCCESS);  // none writable
}

TEST_F(CobottaIoTest, ReadsAnyIo)
{
  fake.set_io(9, true);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kRead, 9), code(IoResult::kDone));
  EXPECT_EQ(get("request_value"), 1.0);
  EXPECT_EQ(request(kRead, 10), code(IoResult::kDone));
  EXPECT_EQ(get("request_value"), 0.0);
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, WritesAListedOutputAndReadsItBack)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kDone));
  EXPECT_TRUE(fake.io(25));
  EXPECT_EQ(get("request_value"), 1.0);
  EXPECT_EQ(request(kWrite, 25, 0.0), code(IoResult::kDone));
  EXPECT_FALSE(fake.io(25));
  EXPECT_FALSE(board->io_busy);
}

TEST_F(CobottaIoTest, RefusesWhatItMustNotWrite)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 26, 1.0), code(IoResult::kNotAllowed));  // not listed
  EXPECT_EQ(request(kWrite, 25, 0.5), code(IoResult::kInvalid));
  EXPECT_EQ(request(kWrite, 25, NAN), code(IoResult::kInvalid));
  EXPECT_EQ(request(kRead, 9.5), code(IoResult::kInvalid));
  EXPECT_EQ(request(kRead, 2048), code(IoResult::kInvalid));
  EXPECT_EQ(request(6, 25), code(IoResult::kInvalid));
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, WritesNothingWhenNothingIsListed)
{
  ASSERT_EQ(init({{"io_writable_outputs", ""}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 24, 1.0), code(IoResult::kNotAllowed));
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, DoesNotWriteUnlessTheArmIsHeld)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  board->arm_held = false;
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kArmNotHeld));
  board->arm_held = true;
  board->arm_held_until_ns = steady_ns() - 1;  // its loop stopped renewing it
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kArmNotHeld));
  board->arm_held_until_ns = steady_ns() + 600'000'000'000LL;
  board->arm_present = false;
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kArmNotHeld));
  EXPECT_EQ(fake.io_writes(), 0u);
  EXPECT_FALSE(board->io_busy);
}

TEST_F(CobottaIoTest, LooksAtTheArmAgainRightBeforeWriting)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.reply_delay_ms = 60;  // answers come late (inside call_timeout_ms)
  std::thread arm_goes([&] {
      // After the first look (the variable is being asked for), before the write.
      for (int i = 0; i < 2000 && fake.io_variables_asked.load() == 0; ++i) {
        std::this_thread::sleep_for(1ms);
      }
      board->arm_held = false;
    });
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kArmNotHeld));
  arm_goes.join();
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, DeactivatingWhileTheVariableComesWritesNothing)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.reply_delay_ms = 60;
  seq += 1.0;
  set("request_kind", kWrite);
  set("request_number", 25);
  set("request_value", 1.0);
  set("request_seq", seq);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  hw->write(time, period);
  for (int i = 0; i < 2000 && fake.io_variables_asked.load() == 0; ++i) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_GT(fake.io_variables_asked.load(), 0);
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  hw->read(time, period);
  EXPECT_EQ(get("request_done"), seq);
  EXPECT_EQ(get("request_result"), code(IoResult::kCancelled));
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, TheArmIsKeptOutUntilTheOutputIsReadBack)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.reply_delay_ms = 40;  // a write and its read back take a while
  seq += 1.0;
  set("request_kind", kWrite);
  set("request_number", 25);
  set("request_value", 1.0);
  set("request_seq", seq);
  bool busy_while_written = false;
  const double s = seq;
  ASSERT_TRUE(cycle_until([&] {
      if (fake.io_writes() > 0 && get("request_done") != s) {
        busy_while_written = busy_while_written || board->io_busy.load();
      }
      return get("request_done") == s;
    }));
  EXPECT_TRUE(busy_while_written);
  EXPECT_EQ(get("request_result"), code(IoResult::kDone));
  EXPECT_FALSE(board->io_busy);
}

TEST_F(CobottaIoTest, AFaultForgetsTheState)
{
  fake.swallow_io_write = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(cycle_until([&] {return get("reading_seq") >= 1.0;}));
  ASSERT_EQ(get("motor_on"), 1.0);
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kNoAnswer));
  EXPECT_TRUE(std::isnan(get("motor_on")));
  EXPECT_TRUE(std::isnan(get("error_count")));
}

TEST_F(CobottaIoTest, AWriteNotReadBackFaults)
{
  fake.refuse_io_read_after_write = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kUnconfirmed));
  EXPECT_EQ(get("faulted"), 1.0);
  EXPECT_TRUE(board->io_faulted());
}

TEST_F(CobottaIoTest, OnlyOneIoComponentPerCobotta)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  CobottaIo second;
  ASSERT_EQ(second.on_init(io_description(io_params(fake.port()))), CallbackReturn::SUCCESS);
  EXPECT_EQ(second.on_configure(lifecycle), CallbackReturn::FAILURE);
  // The first one's busy flag is its own: the second one going away does not clear it.
  board->io_busy = true;
  {
    CobottaIo third;
    ASSERT_EQ(third.on_init(io_description(io_params(fake.port()))), CallbackReturn::SUCCESS);
  }
  EXPECT_TRUE(board->io_busy);
  board->io_busy = false;
}

TEST_F(CobottaIoTest, AKindThatIsNotWholeIsInvalid)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(2.5, 25, 1.0), code(IoResult::kInvalid));
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, AWriteThatDoesNotTakeIsAMismatch)
{
  fake.ignore_io_write = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kMismatch));
  EXPECT_EQ(get("request_value"), 0.0);
  EXPECT_TRUE(board->io_unsettled);  // the arm stays out
  fake.ignore_io_write = false;
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kDone));
  EXPECT_FALSE(board->io_unsettled);
}

TEST_F(CobottaIoTest, TheArmStaysOutUntilTheOutputsAreRead)
{
  fake.refuse_io = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(cycle_until([&] {return get("reading_seq") >= 2.0;}));
  EXPECT_TRUE(board->io_unsettled);
  fake.refuse_io = false;
  ASSERT_TRUE(cycle_until([&] {return !board->io_unsettled.load();}));
}

TEST_F(CobottaIoTest, AHandFaultStopsWrites)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  board->fault_hand("test");
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kArmNotHeld));
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, AMismatchOutlivesAReactivation)
{
  fake.ignore_io_write = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kMismatch));
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_activate(lifecycle), CallbackReturn::SUCCESS);
  std::this_thread::sleep_for(300ms);  // the outputs read again
  EXPECT_TRUE(board->io_unsettled);
}

TEST_F(CobottaIoTest, NoWriteBeforeTheOutputsAreRead)
{
  fake.refuse_io_reads = true;  // the outputs cannot be read
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kNotReady));
  EXPECT_EQ(fake.io_writes(), 0u);
}

TEST_F(CobottaIoTest, AMismatchOutlivesTheComponent)
{
  fake.ignore_io_write = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kMismatch));
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  hw.reset();
  commands.clear();
  states.clear();
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  std::this_thread::sleep_for(300ms);
  EXPECT_TRUE(board->io_unsettled);
  board->io_mismatched.clear();
}

TEST_F(CobottaIoTest, DeactivatedIsNotKnown)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_FALSE(board->io_unsettled);
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_TRUE(board->io_unsettled);
  hw->read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 8000000));
  EXPECT_TRUE(std::isnan(get("motor_on")));
}

TEST_F(CobottaIoTest, ARefusalIsRefused)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.refuse_io = true;  // after the outputs were read
  EXPECT_EQ(request(kRead, 9), code(IoResult::kRefused));
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kRefused));
  EXPECT_EQ(get("faulted"), 0.0);
}

TEST_F(CobottaIoTest, ALostAnswerFaultsTheIoAndTheArm)
{
  fake.swallow_io_write = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kWrite, 25, 1.0), code(IoResult::kNoAnswer));
  EXPECT_EQ(get("faulted"), 1.0);
  EXPECT_EQ(last_read, return_type::ERROR);
  EXPECT_TRUE(board->io_faulted());
  EXPECT_FALSE(board->io_busy);
  // Nothing more is sent.
  const auto writes = fake.io_writes();
  EXPECT_EQ(request(kWrite, 24, 1.0), code(IoResult::kNoAnswer));
  EXPECT_EQ(fake.io_writes(), writes);
}

TEST_F(CobottaIoTest, ReadsTheControllersState)
{
  fake.motors_on = true;
  fake.errors = 0;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(cycle_until([&] {return get("reading_seq") >= 1.0;}));
  EXPECT_EQ(get("motor_on"), 1.0);
  EXPECT_EQ(get("error_count"), 0.0);
  EXPECT_EQ(get("error_code"), 0.0);
  fake.motors_on = false;
  fake.errors = 1;
  const double now = get("reading_seq");
  ASSERT_TRUE(cycle_until([&] {return get("reading_seq") >= now + 2.0;}));
  EXPECT_EQ(get("motor_on"), 0.0);
  EXPECT_EQ(get("error_count"), 1.0);
  EXPECT_EQ(get("error_code"), static_cast<double>(fake.error_code.load()));
  EXPECT_GE(fake.count("GetErrorDescription"), 1u);
}

TEST_F(CobottaIoTest, AStateOfTheWrongShapeIsNotKnown)
{
  fake.bool_error_count = true;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(cycle_until([&] {return get("reading_seq") >= 1.0;}));
  EXPECT_TRUE(std::isnan(get("error_count")));
  EXPECT_TRUE(std::isnan(get("error_code")));
}

TEST_F(CobottaIoTest, ARequestWrittenWhileInactiveIsAnsweredCancelled)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  set("request_kind", kWrite);
  set("request_number", 25);
  set("request_value", 1.0);
  set("request_seq", 1.0);
  ASSERT_EQ(hw->on_activate(lifecycle), CallbackReturn::SUCCESS);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  hw->read(time, rclcpp::Duration(0, 8000000));
  EXPECT_EQ(get("request_done"), 1.0);
  EXPECT_EQ(get("request_result"), code(IoResult::kCancelled));
  EXPECT_EQ(fake.io_writes(), 0u);
}

}  // namespace

// ── Power (2026-12-22): Motor, MotionPreparation and ClearError, only when asked ─────────────

using Commands = std::vector<std::string>;

TEST_F(CobottaIoTest, RefusesPowerUnlessItsTimeoutIsWritten)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.motors_on = false;
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kNotAllowed));
  EXPECT_EQ(request(kDisable, 0), code(IoResult::kNotAllowed));
  EXPECT_EQ(request(kClearError, 0), code(IoResult::kNotAllowed));
  EXPECT_TRUE(power_commands().empty());
  EXPECT_FALSE(fake.motors_on);
  EXPECT_EQ(init({{"power_timeout_ms", "5001"}}), CallbackReturn::ERROR);
}

TEST_F(CobottaIoTest, EnablePreparesThenTurnsTheMotorsOnAndGivesTheArmBack)
{
  power_asked = true;
  fake.motors_on = false;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.forget_commands();
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kDone));
  EXPECT_TRUE(fake.motors_on);
  EXPECT_EQ(get("request_value"), 1.0);  // motor_on read after
  EXPECT_EQ(power_commands(), (Commands{"ManualResetPreparation", "MotionPreparation", "TakeArm",
    "Motor", "GiveArm"}));
  EXPECT_FALSE(fake.arm_held_by_someone());
  EXPECT_FALSE(board->power_busy);
}

TEST_F(CobottaIoTest, DisableTurnsTheMotorsOffWithoutPreparing)
{
  power_asked = true;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.forget_commands();
  EXPECT_EQ(request(kDisable, 0), code(IoResult::kDone));
  EXPECT_FALSE(fake.motors_on);
  EXPECT_EQ(get("request_value"), 0.0);
  EXPECT_EQ(power_commands(), (Commands{"TakeArm", "Motor", "GiveArm"}));
  EXPECT_FALSE(fake.arm_held_by_someone());
}

TEST_F(CobottaIoTest, ClearErrorPreparesThenClears)
{
  power_asked = true;
  fake.errors = 2;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.forget_commands();
  EXPECT_EQ(request(kClearError, 0), code(IoResult::kDone));
  EXPECT_EQ(fake.errors, 0);
  EXPECT_EQ(get("request_value"), 0.0);  // error_count read after
  EXPECT_EQ(power_commands(), (Commands{"ManualResetPreparation", "ClearError"}));
}

TEST_F(CobottaIoTest, SendsNoPowerWhileTheArmHoldsTheArm)
{
  fake.motors_on = false;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  board->arm_taken = true;
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kArmTaken));
  EXPECT_EQ(request(kDisable, 0), code(IoResult::kArmTaken));
  EXPECT_EQ(request(kClearError, 0), code(IoResult::kArmTaken));
  EXPECT_TRUE(power_commands().empty());
  board->arm_taken = false;
}

TEST_F(CobottaIoTest, SaysNotConfirmedWhenTheStateReadAfterDoesNotShowIt)
{
  power_asked = true;
  fake.motors_on = false;
  fake.ignore_motor = true;
  fake.errors = 1;
  fake.ignore_clear_error = true;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kClearError, 0), code(IoResult::kNotConfirmed));
  EXPECT_EQ(get("request_value"), 1.0);
  fake.errors = 0;
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kNotConfirmed));
  EXPECT_EQ(get("request_value"), 0.0);
  EXPECT_FALSE(fake.arm_held_by_someone());
}

TEST_F(CobottaIoTest, GivesTheArmBackWhenMotorIsRefused)
{
  power_asked = true;
  fake.motors_on = false;
  fake.refuse_motor = true;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.forget_commands();
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kRefused));
  EXPECT_EQ(power_commands(), (Commands{"ManualResetPreparation", "MotionPreparation", "TakeArm",
    "Motor", "GiveArm"}));
  EXPECT_FALSE(fake.arm_held_by_someone());
  EXPECT_FALSE(fake.motors_on);
}

TEST_F(CobottaIoTest, SendsNoMotorWhenTheArmCannotBeTakenOrPreparationIsRefused)
{
  power_asked = true;
  fake.motors_on = false;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.refuse_take_arm = true;
  EXPECT_EQ(request(kDisable, 0), code(IoResult::kRefused));
  fake.refuse_take_arm = false;
  fake.refuse_motion_preparation = true;
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kRefused));
  EXPECT_EQ(fake.count("Motor"), 0u);
  EXPECT_EQ(fake.count("GiveArm"), 0u);
}

TEST_F(CobottaIoTest, AGiveArmRefusedAfterMotorFaultsTheIo)
{
  // The IO's connection still holds the controller's arm: latched, nothing more is sent (Codex,
  // PR #7 round 1).
  power_asked = true;
  fake.motors_on = false;
  fake.fail_give_arm = true;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_NE(request(kEnable, 0), code(IoResult::kDone));
  EXPECT_TRUE(board->io_faulted());
  fake.fail_give_arm = false;
  fake.forget_commands();
  EXPECT_NE(request(kEnable, 0), code(IoResult::kDone));
  EXPECT_TRUE(power_commands().empty());
}

TEST_F(CobottaIoTest, SendsNoPowerWhileARegisteredHandIsNotSettled)
{
  // MotionPreparation and Motor may move the arm: not while the hand may be moving (Codex, PR #7
  // round 1). A hand that is busy, not read lately, or faulted.
  fake.motors_on = false;
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  board->hand_registered = true;
  board->hand_fresh_until_ns = steady_ns() + 60'000'000'000LL;
  board->hand_unsettled = true;
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kBusy));
  board->hand_unsettled = false;
  board->hand_fresh_until_ns = 0;
  EXPECT_EQ(request(kDisable, 0), code(IoResult::kBusy));
  EXPECT_TRUE(power_commands().empty());
  EXPECT_FALSE(fake.motors_on);
  board->hand_registered = false;
}

TEST_F(CobottaIoTest, WaitsPowerTimeoutForASlowAnswer)
{
  power_asked = true;
  fake.motors_on = false;
  fake.power_reply_delay_ms = 300;  // call_timeout_ms is 100
  ASSERT_EQ(init({{"power_timeout_ms", "2000"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kDone));
  EXPECT_TRUE(fake.motors_on);
}

TEST_F(CobottaIoTest, ALostPowerAnswerFaultsTheIoAndTheArm)
{
  power_asked = true;
  fake.motors_on = false;
  ASSERT_EQ(init({{"power_timeout_ms", "300"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.swallow("Motor");
  EXPECT_EQ(request(kEnable, 0), code(IoResult::kNoAnswer));
  EXPECT_TRUE(board->io_faulted());
  EXPECT_EQ(fake.count("GiveArm"), 0u);  // nothing sent after a lost answer
  fake.swallow("");
}
