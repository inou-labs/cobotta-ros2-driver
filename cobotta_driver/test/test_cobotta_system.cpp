// CobottaSystem against the fake COBOTTA: the lifecycle, the cycle, stops and faults.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <array>
#include <thread>

#include "cobotta_driver/cobotta_system.hpp"
#include "description.hpp"
#include "fake_cobotta.hpp"

using namespace cobotta_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;

class CobottaSystemTest : public ::testing::Test
{
protected:
  void TearDown() override
  {
    hw.reset();
    // On every path: none of a person's acts (design §2).
    for (const char * never : {"Motor", "ClearError", "ManualReset", "ManualResetPreparation",
        "ResetStoState", "MotionPreparation", "ExtSpeed", "AutoCal"})
    {
      EXPECT_EQ(fake.count(never), 0u) << never;
    }
  }

  CallbackReturn init(ParamMap params = {})
  {
    auto p = test_params(fake.port());
    for (auto & [k, v] : params) {p[k] = v;}
    hw = std::make_unique<CobottaSystem>();
    auto r = hw->on_init(description(p));
    if (r != CallbackReturn::SUCCESS) {return r;}
    states = hw->export_state_interfaces();
    commands = hw->export_command_interfaces();
    return r;
  }

  bool activate()
  {
    return hw->on_configure(state) == CallbackReturn::SUCCESS &&
           hw->on_activate(state) == CallbackReturn::SUCCESS;
  }

  hardware_interface::CommandInterface & command(const std::string & name)
  {
    for (auto & c : commands) {
      if (c.get_name() == name) {return c;}
    }
    throw std::runtime_error("no command interface " + name);
  }
  double state_of(const std::string & name)
  {
    for (auto & s : states) {
      if (s.get_name() == name) {return s.get_value();}
    }
    return NAN;
  }

  // The controller manager's loop at 125 Hz. `step(i)` runs between read() and write() (the
  // controllers' turn). Returns the first ERROR, or OK.
  return_type run(int cycles, std::function<void(int)> step = nullptr)
  {
    rclcpp::Time time(0, 0, RCL_STEADY_TIME);
    rclcpp::Duration period(0, 8000000);
    auto next = std::chrono::steady_clock::now();
    for (int i = 0; i < cycles; ++i) {
      if (hw->read(time, period) != return_type::OK) {return return_type::ERROR;}
      if (step) {step(i);}
      if (hw->write(time, period) != return_type::OK) {return return_type::ERROR;}
      next += 8ms;
      std::this_thread::sleep_until(next);
    }
    return return_type::OK;
  }

  void set_joint1(double r) {(void)command("joint_1/position").set_value(r);}
  double joint1() {return state_of("joint_1/position");}

  FakeCobotta fake;
  std::unique_ptr<CobottaSystem> hw;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp_lifecycle::State state;
};
}  // namespace

TEST_F(CobottaSystemTest, RefusesADescriptionWithoutTheArmGpio)
{
  hw = std::make_unique<CobottaSystem>();
  EXPECT_EQ(hw->on_init(description(test_params(fake.port()), false)), CallbackReturn::ERROR);
}

TEST_F(CobottaSystemTest, RefusesADescriptionThatDoesNotSayWhetherThereIsAHand)
{
  EXPECT_EQ(init({{"hand", "yes"}}), CallbackReturn::ERROR);
  auto p = test_params(fake.port());
  p.erase("hand");
  hw = std::make_unique<CobottaSystem>();
  EXPECT_EQ(hw->on_init(description(p)), CallbackReturn::ERROR);
}

TEST_F(CobottaSystemTest, FollowsTheCommandInSlaveMode)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_TRUE(hw->in_slave_mode());
  EXPECT_EQ(state_of("arm/held"), 0.0);
  EXPECT_EQ(fake.count("TakeArm"), 1u);
  const double start = command("joint_1/position").get_value();
  EXPECT_NEAR(start, 0.0, 1e-12);
  ASSERT_EQ(run(100, [&](int i) {set_joint1(start + 0.005 * std::min(i, 60));}), return_type::OK);
  EXPECT_NEAR(fake.joints_deg()[0], 0.3 * 180.0 / kPi, 1e-6);
  EXPECT_NEAR(joint1(), 0.3, 1e-6);
  // The extra two values went back as they were read.
  EXPECT_EQ(fake.joints_deg()[6], 0.0);
  // Most cycles carry a slvMove. Some may miss: the fake's 8 ms clock and this loop's drift in
  // phase (whether the real controller's do is design §7, item 1).
  EXPECT_GE(fake.count("slvMove"), 50u);
}

TEST_F(CobottaSystemTest, RefusesToActivateWithTheMotorsOffOrAnError)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  fake.motors_on = false;
  EXPECT_FALSE(activate());
  EXPECT_EQ(fake.count("slvChangeMode"), 0u);
  hw->on_cleanup(state);
  fake.motors_on = true;
  fake.errors = 1;
  EXPECT_FALSE(activate());
  EXPECT_EQ(fake.count("slvChangeMode"), 0u);
  hw->on_cleanup(state);
  fake.errors = 0;
  fake.refuse_take_arm = true;
  EXPECT_FALSE(activate());
  EXPECT_EQ(fake.count("slvChangeMode"), 0u);
}

TEST_F(CobottaSystemTest, RefusesAnotherModel)
{
  fake.robot_type_name = "CVR038A1-NV6-XX";
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);
}

TEST_F(CobottaSystemTest, FaultsOnATooLargeStepOrANotFiniteCommand)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  const auto moves = fake.count("slvMove");
  EXPECT_EQ(run(3, [&](int) {set_joint1(0.1);}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("step"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("slvMove"), moves);
  EXPECT_NEAR(fake.joints_deg()[0], 0.0, 1e-9);
  EXPECT_EQ(state_of("arm/faulted"), 1.0);
  EXPECT_TRUE(std::isnan(joint1()));
  // Latched: not activated again.
  EXPECT_FALSE(activate());

  init();
  ASSERT_TRUE(activate());
  EXPECT_EQ(run(3, [&](int) {set_joint1(NAN);}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("not finite"), std::string::npos) << hw->fault();
}

TEST_F(CobottaSystemTest, ALostReplyFaultsAndNothingMoreIsSent)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  fake.swallow_replies = true;
  EXPECT_EQ(run(40, [&](int i) {set_joint1(0.001 * i);}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("unknown"), std::string::npos) << hw->fault();
  const auto sent = fake.commands().size();
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(fake.commands().size(), sent);
  fake.swallow_replies = false;
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);  // nothing reconnects
}

TEST_F(CobottaSystemTest, ALateReplyIsNotTaken)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  fake.reply_delay_ms = 105;  // past call_timeout_ms (100)
  EXPECT_EQ(run(40), return_type::ERROR);
  const auto moves = fake.count("slvMove");
  std::this_thread::sleep_for(150ms);
  EXPECT_EQ(fake.count("slvMove"), moves);
  EXPECT_TRUE(std::isnan(joint1()));
  fake.reply_delay_ms = 0;
}

TEST_F(CobottaSystemTest, ARefusedLeaveOrGiveArmWhileDeactivatingFaultsAndLatches)
{
  for (int which = 0; which < 2; ++which) {
    fake.fail_leave = which == 0;
    fake.fail_give_arm = which == 1;
    ASSERT_EQ(init(), CallbackReturn::SUCCESS);
    ASSERT_TRUE(activate());
    ASSERT_EQ(run(5), return_type::OK);
    EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::ERROR) << which;
    EXPECT_EQ(state_of("arm/faulted"), 1.0);
    EXPECT_TRUE(std::isnan(joint1()));
    EXPECT_NE(hw->on_cleanup(state), CallbackReturn::SUCCESS);
    EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);
  }
  fake.fail_leave = false;
  fake.fail_give_arm = false;
}

TEST_F(CobottaSystemTest, ALostAnswerWhileActivatingFaultsAndLatches)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_configure(state), CallbackReturn::SUCCESS);
  fake.swallow_take_arm = true;
  EXPECT_EQ(hw->on_activate(state), CallbackReturn::ERROR);
  EXPECT_EQ(state_of("arm/faulted"), 1.0);
  fake.swallow_take_arm = false;
  hw->on_cleanup(state);
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);  // not connected again
  EXPECT_EQ(fake.count("slvChangeMode"), 0u);
}

TEST_F(CobottaSystemTest, HeldIsOnlySaidOnceLeavingIsConfirmed)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  fake.swallow_leave = true;
  (void)command("arm/hold_request").set_value(1.0);
  bool ever_held = false;
  run(30, [&](int) {ever_held = ever_held || state_of("arm/held") == 1.0;});
  EXPECT_FALSE(ever_held);
  EXPECT_EQ(state_of("arm/faulted"), 1.0);  // the leave was never answered
  fake.swallow_leave = false;
}

TEST_F(CobottaSystemTest, AReplyThatMissedItsCycleIsNotHandedOut)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  // Answered after the next read() has stopped waiting (8 ms + read_wait_ms 6), well inside
  // call_timeout_ms: every reply misses its cycle.
  fake.reply_delay_ms = 15;
  int handed_out = 0;
  // The slvMove already in flight when the delay began may still answer in time.
  ASSERT_EQ(run(20, [&](int i) {handed_out += i >= 2 && !std::isnan(joint1());}),
    return_type::OK);
  EXPECT_EQ(handed_out, 0);
  fake.reply_delay_ms = 0;
}

TEST_F(CobottaSystemTest, ReadingsLostForLongStopTheArm)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  fake.reply_delay_ms = 15;  // every reply misses its cycle, none misses call_timeout_ms
  ASSERT_EQ(run(30, [&](int i) {set_joint1(0.001 * i);}), return_type::OK);
  fake.reply_delay_ms = 0;
  ASSERT_EQ(run(5), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(state_of("arm/held"), 1.0);
}

TEST_F(CobottaSystemTest, ALostAnswerWhileConfiguringFaultsAndLatches)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  fake.swallow_replies = true;
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::ERROR);
  fake.swallow_replies = false;
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);
}

TEST_F(CobottaSystemTest, AFailureWhileDeactivatingFaultsAndLatches)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  fake.swallow_replies = true;
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::ERROR);
  EXPECT_EQ(state_of("arm/faulted"), 1.0);
  fake.swallow_replies = false;
  EXPECT_NE(hw->on_cleanup(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);
}

TEST_F(CobottaSystemTest, AClosedConnectionOrAFailedSlvMoveFaults)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.close_on_slv_move = true;
  EXPECT_EQ(run(10), return_type::ERROR);
  fake.close_on_slv_move = false;

  init();
  ASSERT_TRUE(activate());
  fake.fail_slv_move = true;
  EXPECT_EQ(run(10), return_type::ERROR);
  EXPECT_NE(hw->fault().find("slvMove failed"), std::string::npos) << hw->fault();
}

TEST_F(CobottaSystemTest, AMissedCycleHandsOutNoReadingAndNoStaleOne)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  fake.reply_delay_ms = 12;
  int missing = 0;
  ASSERT_EQ(run(10, [&](int) {missing += std::isnan(joint1());}), return_type::OK);
  EXPECT_GT(missing, 0);
  fake.reply_delay_ms = 0;
}

TEST_F(CobottaSystemTest, StopsWhenTheCommandHoldsTheReadingAndStaysStopped)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  double reading = 0.0;
  ASSERT_EQ(run(30, [&](int i) {set_joint1(0.004 * i);}), return_type::OK);
  // JTC cancelled: it holds the last reading.
  ASSERT_EQ(run(10, [&](int) {
      // Once the arm has stopped, JTC keeps the value it held at the cancel.
      if (!hw->in_slave_mode()) {return;}
      if (!std::isnan(joint1())) {reading = joint1();}
      set_joint1(reading);
    }), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(state_of("arm/held"), 1.0);
  EXPECT_EQ(fake.count("slvChangeMode"), 2u);  // entered, left
  const auto moves = fake.count("slvMove");
  // The arm came to rest a little further on than the held command (it decelerated).
  auto j = fake.joints_deg();
  j[0] += 1.5;
  fake.set_joints_deg(j);
  // Held: the arm rests away from the held command, and nothing enters slave mode again.
  ASSERT_EQ(run(40), return_type::OK);
  EXPECT_EQ(fake.count("slvMove"), moves);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_GT(std::fabs(joint1() - command("joint_1/position").get_value()), 0.001);
  EXPECT_GT(fake.count("CurJnt"), 30u);  // read outside slave mode, each cycle
}

TEST_F(CobottaSystemTest, HoldsOnRequestAndResumesOnlyForTheGrantedStart)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(10, [&](int i) {set_joint1(0.004 * i);}), return_type::OK);
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(2), return_type::OK);
  EXPECT_NE(state_of("arm/hold_done"), 1.0);  // not before held and read still after it
  ASSERT_EQ(run(30), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(state_of("arm/hold_done"), 1.0);
  // Another hold while already held: not answered by the reading of the cycle it came in.
  (void)command("arm/hold_request").set_value(2.0);
  ASSERT_EQ(run(1), return_type::OK);
  EXPECT_EQ(state_of("arm/hold_done"), 1.0);
  ASSERT_EQ(run(10), return_type::OK);
  EXPECT_EQ(state_of("arm/hold_done"), 2.0);
  const double here = joint1();
  ASSERT_FALSE(std::isnan(here));
  std::array<double, 6> here_all{};
  for (int j = 0; j < 6; ++j) {here_all[j] = state_of("joint_" + std::to_string(j + 1) + "/position");}

  // A new command without a resume: not entered.
  const auto entries = fake.count("slvChangeMode");
  ASSERT_EQ(run(20, [&](int) {set_joint1(here + 0.005);}), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());

  // A resume for another start: not entered.
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(here_all[j - 1]);
  }
  (void)command("arm/resume_start_1").set_value(here + 0.3);
  (void)command("arm/resume_request").set_value(1.0);
  // The command changes after the resume and stays within a step of the arm: only the start
  // differs.
  ASSERT_EQ(run(20, [&](int i) {set_joint1(here + 0.005 + 0.0005 * i);}), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);

  // The resume for this trajectory's start: checked, entered, and it moves.
  (void)command("arm/resume_start_1").set_value(here);
  (void)command("arm/resume_request").set_value(2.0);
  set_joint1(here);
  ASSERT_EQ(run(60, [&](int i) {set_joint1(here + 0.002 * std::max(0, i - 1));}),
    return_type::OK);
  EXPECT_TRUE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries + 1);
  EXPECT_GE(fake.count("SysState"), 2u);
  EXPECT_GE(fake.count("GetCurErrorCount"), 2u);
  EXPECT_GT(fake.joints_deg()[0] * kPi / 180.0, here + 0.05);
}

TEST_F(CobottaSystemTest, DoesNotEnterOnAResumeWhileTheHandIsNotSettled)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  ASSERT_FALSE(hw->in_slave_mode());
  EXPECT_TRUE(board->arm_held);
  const double here = joint1();
  std::array<double, 6> here_all{};
  for (int j = 0; j < 6; ++j) {here_all[j] = state_of("joint_" + std::to_string(j + 1) + "/position");}
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(here_all[j - 1]);
  }
  const auto entries = fake.count("slvChangeMode");
  // The hand moves (or is not known): a resume and a new trajectory do not enter.
  board->hand_unsettled = true;
  (void)command("arm/resume_request").set_value(1.0);
  set_joint1(here);
  ASSERT_EQ(run(60, [&](int i) {set_joint1(here + 0.002 * std::max(0, i - 1));}),
    return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
  EXPECT_TRUE(board->arm_held);
  // The hand settled: a resume enters.
  board->hand_unsettled = false;
  const double now = joint1();
  set_joint1(now);
  (void)command("arm/resume_start_1").set_value(now);
  (void)command("arm/resume_request").set_value(2.0);
  ASSERT_EQ(run(60, [&](int i) {set_joint1(now + 0.002 * std::max(0, i - 1));}),
    return_type::OK);
  EXPECT_TRUE(hw->in_slave_mode());
  EXPECT_FALSE(board->arm_held);
}

TEST_F(CobottaSystemTest, DoesNotEnterWhileTheHandsReadsHaveStopped)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  // A hand registered and said settled, but its newest read is old (its reader stalled).
  board->hand_registered = true;
  board->hand_unsettled = false;
  board->hand_fresh_until_ns = steady_ns() - 1;
  ASSERT_TRUE(activate());
  EXPECT_FALSE(hw->in_slave_mode());
  // Reads coming again: it enters on a resume.
  board->hand_fresh_until_ns = steady_ns() + 60'000'000'000LL;
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  (void)command("arm/resume_request").set_value(1.0);
  set_joint1(here);
  ASSERT_EQ(run(60, [&](int i) {set_joint1(here + 0.002 * std::max(0, i - 1));}),
    return_type::OK);
  EXPECT_TRUE(hw->in_slave_mode());
  board->hand_registered = false;
}

TEST_F(CobottaSystemTest, DoesNotEnterWhileAnOutputIsWritten)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  board->io_busy = true;  // an output written, not read back yet
  ASSERT_TRUE(activate());
  EXPECT_FALSE(hw->in_slave_mode());
  board->io_busy = false;
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  (void)command("arm/resume_request").set_value(1.0);
  set_joint1(here);
  ASSERT_EQ(run(60, [&](int i) {set_joint1(here + 0.002 * std::max(0, i - 1));}),
    return_type::OK);
  EXPECT_TRUE(hw->in_slave_mode());
}

TEST_F(CobottaSystemTest, DoesNotEnterWhileTheOutputsAreNotKnown)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  board->io_unsettled = true;
  ASSERT_TRUE(activate());
  EXPECT_FALSE(hw->in_slave_mode());
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  (void)command("arm/resume_request").set_value(1.0);
  set_joint1(here);
  ASSERT_EQ(run(60, [&](int i) {set_joint1(here + 0.002 * std::max(0, i - 1));}),
    return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  board->io_unsettled = false;
}

TEST_F(CobottaSystemTest, WithIoDoesNotEnterBeforeTheIoIsThere)
{
  auto p = test_params(fake.port());
  p["io"] = "true";
  hw = std::make_unique<CobottaSystem>();
  ASSERT_EQ(hw->on_init(description(p)), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_FALSE(hw->in_slave_mode());
}

TEST_F(CobottaSystemTest, WithIoDoesNotEnterOnceItsReadsStop)
{
  auto p = test_params(fake.port());
  p["io"] = "true";
  hw = std::make_unique<CobottaSystem>();
  ASSERT_EQ(hw->on_init(description(p)), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  board->io_registered = true;  // an IO component read its outputs, then stopped reading
  board->io_unsettled = false;
  board->io_fresh_until_ns = steady_ns() - 1;
  ASSERT_TRUE(activate());
  EXPECT_FALSE(hw->in_slave_mode());  // with fresh reads it would (the guard alone keeps it out)
  board->io_registered = false;
}

TEST_F(CobottaSystemTest, RefusesADescriptionThatDoesNotSayWhetherThereIsIo)
{
  auto p = test_params(fake.port());
  p.erase("io");
  hw = std::make_unique<CobottaSystem>();
  EXPECT_EQ(hw->on_init(description(p)), CallbackReturn::ERROR);
}

TEST_F(CobottaSystemTest, ALostIoAnswerFaultsTheArm)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  board->fault_io("an IO answer was lost");
  EXPECT_EQ(run(3), return_type::ERROR);
}

TEST_F(CobottaSystemTest, NoMoveIsSentAfterALossBetweenReadAndWrite)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(5), return_type::OK);
  ASSERT_TRUE(hw->in_slave_mode());
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  ASSERT_EQ(hw->read(time, period), return_type::OK);
  const auto moves = fake.count("slvMove");
  board->fault_io("an IO answer was lost");
  EXPECT_EQ(hw->write(time, period), return_type::ERROR);
  EXPECT_EQ(fake.count("slvMove"), moves);
}

TEST_F(CobottaSystemTest, AHoldInTheSameCycleAsAResumeWins)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  ASSERT_FALSE(hw->in_slave_mode());
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  const auto entries = fake.count("slvChangeMode");
  (void)command("arm/hold_request").set_value(2.0);
  (void)command("arm/resume_request").set_value(1.0);
  ASSERT_EQ(run(30, [&](int) {set_joint1(here + 0.001);}), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
}

TEST_F(CobottaSystemTest, ACommandThatChangesWhileCheckingDoesNotStart)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  ASSERT_FALSE(hw->in_slave_mode());
  const double here = joint1();
  ASSERT_FALSE(std::isnan(here));
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  // Granted for here + 0.019; while the motors and errors are read, the command becomes
  // here - 0.019 (0.038 from the granted start).
  (void)command("arm/resume_start_1").set_value(here + 0.019);
  (void)command("arm/resume_request").set_value(1.0);
  const auto moves = fake.count("slvMove");
  const auto motor_reads = fake.count("SysState");
  // Cycle 0: the command when the resume comes; 1: the granted start (the checks begin);
  // after: the command moves away while they run.
  ASSERT_EQ(run(40, [&](int i) {
      set_joint1(i == 0 ? here + 0.010 : i == 1 ? here + 0.019 : here - 0.019);
    }), return_type::OK);
  EXPECT_GT(fake.count("SysState"), motor_reads);  // it did get as far as the checks
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvMove"), moves);
  EXPECT_NEAR(fake.joints_deg()[0] * kPi / 180.0, here, 1e-6);
}

TEST_F(CobottaSystemTest, AnArmThatMovedWhileCheckingDoesNotEnter)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  ASSERT_FALSE(std::isnan(here));
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  fake.move_on_sys_state_deg = 0.5;
  const auto entries = fake.count("slvChangeMode");
  const auto motor_reads = fake.count("SysState");
  (void)command("arm/resume_request").set_value(1.0);
  ASSERT_EQ(run(30, [&](int i) {set_joint1(here + 0.0005 * (i + 1));}), return_type::OK);
  fake.move_on_sys_state_deg = 0.0;
  EXPECT_GT(fake.count("SysState"), motor_reads);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
}

TEST_F(CobottaSystemTest, AnInvalidResumeReplacesTheEarlierOne)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  (void)command("arm/resume_request").set_value(1.0);  // A, valid; the command stays
  ASSERT_EQ(run(2), return_type::OK);
  (void)command("arm/resume_start_2").set_value(std::numeric_limits<double>::quiet_NaN());
  (void)command("arm/resume_request").set_value(2.0);  // B, not valid
  ASSERT_EQ(run(2), return_type::OK);
  const auto entries = fake.count("slvChangeMode");
  ASSERT_EQ(run(30, [&](int i) {set_joint1(here + 0.0005 * (i + 1));}), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
}

TEST_F(CobottaSystemTest, ARefusedResumeIsUsedUp)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  fake.motors_on = false;
  (void)command("arm/resume_request").set_value(1.0);
  ASSERT_EQ(run(5, [&](int i) {set_joint1(here + 0.0005 * (i + 1));}), return_type::OK);
  EXPECT_GE(fake.count("SysState"), 2u);
  // Turned on at the pendant while the resume would still be valid: no new resume, no entry.
  fake.motors_on = true;
  const auto entries = fake.count("slvChangeMode");
  ASSERT_EQ(run(40, [&](int) {set_joint1(here + 0.003);}), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
}

TEST_F(CobottaSystemTest, AFailedActivationGivesTheArmBack)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  fake.fail_recv_format = true;
  EXPECT_FALSE(activate());
  fake.fail_recv_format = false;
  EXPECT_EQ(fake.count("TakeArm"), 1u);
  EXPECT_EQ(fake.count("GiveArm"), 1u);
}

TEST_F(CobottaSystemTest, AJointAnswerOfTheWrongTypeIsRefused)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  fake.bool_cur_jnt = true;
  EXPECT_FALSE(activate());
  fake.bool_cur_jnt = false;
  EXPECT_EQ(fake.count("slvChangeMode"), 0u);
}

TEST_F(CobottaSystemTest, AResumeNeedsANewCommandAfterIt)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  // An old command left in JTC, 0.005 rad from where the arm is; then the resume alone.
  set_joint1(here + 0.005);
  ASSERT_EQ(run(5), return_type::OK);
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  const auto entries = fake.count("slvChangeMode");
  (void)command("arm/resume_request").set_value(1.0);
  ASSERT_EQ(run(30), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
}

TEST_F(CobottaSystemTest, ActivatingAgainStartsHeld)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  ASSERT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  const auto entries = fake.count("slvChangeMode");
  ASSERT_EQ(hw->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(state_of("arm/held"), 1.0);
  const double here = command("joint_1/position").get_value();
  ASSERT_EQ(run(30, [&](int i) {set_joint1(here + 0.0005 * (i + 1));}), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
}

TEST_F(CobottaSystemTest, AReadingOutsideTheLimitsFaults)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(10), return_type::OK);
  auto j = fake.joints_deg();
  j[1] = 160.0;  // 2.79 rad, past max_rad 2.5
  fake.set_joints_deg(j);
  EXPECT_EQ(run(10), return_type::ERROR);
  EXPECT_NE(hw->fault().find("outside its limits"), std::string::npos) << hw->fault();
}

TEST_F(CobottaSystemTest, AResumeReplacedDuringTheChecksDoesNotStartTheOldCommand)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  (void)command("arm/resume_start_1").set_value(here + 0.01);
  (void)command("arm/resume_request").set_value(1.0);  // A
  const auto moves = fake.count("slvMove");
  const auto motor_reads = fake.count("SysState");
  // Cycle 1: A's start, the checks begin. Cycle 2: resume B for the same start, while the
  // command is still the one A was checked with.
  ASSERT_EQ(run(40, [&](int i) {
      set_joint1(i == 0 ? here : here + 0.01);
      if (i == 2) {(void)command("arm/resume_request").set_value(2.0);}
    }), return_type::OK);
  EXPECT_GT(fake.count("SysState"), motor_reads);
  EXPECT_EQ(fake.count("slvMove"), moves);
  EXPECT_NEAR(fake.joints_deg()[0] * kPi / 180.0, here, 1e-6);
}

TEST_F(CobottaSystemTest, AnErrorCountOfTheWrongTypeIsRefused)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  fake.bool_error_count = true;
  EXPECT_FALSE(activate());
  fake.bool_error_count = false;
  EXPECT_EQ(fake.count("TakeArm"), 0u);
}

TEST_F(CobottaSystemTest, ANotWholeResumeCounterIsNoRequest)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(20), return_type::OK);
  const double here = joint1();
  for (int j = 1; j <= 6; ++j) {
    (void)command("arm/resume_start_" + std::to_string(j)).set_value(
      state_of("joint_" + std::to_string(j) + "/position"));
  }
  const auto entries = fake.count("slvChangeMode");
  (void)command("arm/resume_request").set_value(std::numeric_limits<double>::quiet_NaN());
  ASSERT_EQ(run(30, [&](int i) {set_joint1(here + 0.0005 * (i + 1));}), return_type::OK);
  EXPECT_FALSE(hw->in_slave_mode());
  EXPECT_EQ(fake.count("slvChangeMode"), entries);
}

TEST_F(CobottaSystemTest, ANotFiniteReadingFaults)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  (void)command("arm/hold_request").set_value(1.0);
  ASSERT_EQ(run(10), return_type::OK);
  fake.nan_in_cur_jnt = true;
  EXPECT_EQ(run(10), return_type::ERROR);
  EXPECT_NE(hw->fault().find("not finite"), std::string::npos) << hw->fault();
}

TEST_F(CobottaSystemTest, DeactivatingLeavesSlaveModeAndGivesTheArmBack)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(10), return_type::OK);
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_FALSE(fake.slave());
  EXPECT_EQ(fake.count("GiveArm"), 1u);
  EXPECT_EQ(hw->on_cleanup(state), CallbackReturn::SUCCESS);
}

// 2026-12-22: the IO's power requests and this arm do not overlap (Board::arm_taken, power_busy).
TEST_F(CobottaSystemTest, SaysItTakesTheArmAndDoesNotTakeItWhileAPowerRequestRuns)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  board->power_busy = true;
  EXPECT_FALSE(activate());
  EXPECT_EQ(fake.count("TakeArm"), 0u);
  EXPECT_FALSE(board->arm_taken);  // refused: not holding it
  hw->on_cleanup(state);
  board->power_busy = false;
  ASSERT_TRUE(activate());
  EXPECT_TRUE(board->arm_taken);
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_FALSE(board->arm_taken);  // given back
}

TEST_F(CobottaSystemTest, SaysItTakesTheArmBeforeItReadsTheMotorsAndErrors)
{
  // A power request that ends between the arm's reads and TakeArm would go unseen otherwise
  // (Codex, PR #7 round 1): refused before anything is read.
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  fake.forget_commands();
  board->power_busy = true;
  EXPECT_FALSE(activate());
  EXPECT_EQ(fake.count("SysState"), 0u);
  EXPECT_EQ(fake.count("GetCurErrorCount"), 0u);
  board->power_busy = false;
}

TEST_F(CobottaSystemTest, DoesNotStartOverAnIoThatFaulted)
{
  // A power request's lost answer faults the IO: the arm is not activated over it (Codex, PR #7
  // round 1), whatever the motors read.
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  board->fault_io("a test: the IO lost an answer");
  EXPECT_FALSE(activate());
  EXPECT_EQ(fake.count("TakeArm"), 0u);
  EXPECT_FALSE(board->arm_taken);
}

TEST_F(CobottaSystemTest, StillSaysTheArmIsTakenWhenGiveArmIsNotConfirmed)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  auto board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
  ASSERT_TRUE(activate());
  fake.fail_give_arm = true;
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::ERROR);
  EXPECT_TRUE(board->arm_taken);  // whether it was given back is not known
}
