// The arm's decisions and the parameters, without a controller.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <limits>

#include "cobotta_driver/arm_policy.hpp"
#include "cobotta_driver/config.hpp"
#include "description.hpp"

using namespace cobotta_driver;
using namespace std::chrono_literals;

namespace
{
DriverConfig config()
{
  auto c = parse_config(description(test_params(5007)), nullptr);
  EXPECT_TRUE(c.has_value());
  return *c;
}
Joints at(double v) {Joints j; j.fill(v); return j;}
}  // namespace

TEST(Config, TakesTheTestDescription)
{
  auto c = config();
  EXPECT_EQ(c.robot_ip, "127.0.0.1");
  EXPECT_DOUBLE_EQ(c.max_step_rad, 0.02);
  EXPECT_DOUBLE_EQ(c.min_rad[0], -2.5);  // a negative lower limit is fine
  EXPECT_EQ(c.joint_values, 8u);
}

TEST(Config, RefusesWhatIsMissingOrNotFinite)
{
  std::string why;
  for (const char * key : {"robot_ip", "robot_type_name", "max_step_rad"}) {
    auto p = test_params(5007);
    p.erase(key);
    EXPECT_FALSE(parse_config(description(p), &why)) << key;
    EXPECT_NE(why.find(key), std::string::npos) << why;
  }
  for (const char * value : {"nan", "inf", "-0.1", "0", "x"}) {
    auto p = test_params(5007);
    p["max_step_rad"] = value;
    EXPECT_FALSE(parse_config(description(p), &why)) << value;
  }
  auto p = test_params(5007);
  p["read_wait_ms"] = "100";  // not shorter than call_timeout_ms
  EXPECT_FALSE(parse_config(description(p), &why));
}

TEST(Config, RefusesToBeToldWhatToSendAsAReading)
{
  // What is read is fixed: a description naming another command is refused, not obeyed.
  std::string why;
  for (const char * key : {"error_count_command", "motor_state_command", "motor_state_bit"}) {
    auto p = test_params(5007);
    p[key] = "ClearError";
    EXPECT_FALSE(parse_config(description(p), &why)) << key;
    EXPECT_NE(why.find(key), std::string::npos) << why;
  }
}

TEST(Config, RefusesAStillWindowLongerThanTheHistory)
{
  std::string why;
  auto p = test_params(5007);
  p["still_window_s"] = "6.0";
  EXPECT_FALSE(parse_config(description(p), &why));
  EXPECT_NE(why.find("still_window_s"), std::string::npos) << why;
}

TEST(Config, RefusesJointsOutOfAxisOrder)
{
  std::string why;
  EXPECT_FALSE(parse_config(description(test_params(5007), true, true), &why));
  EXPECT_NE(why.find("axis"), std::string::npos) << why;
}

TEST(JudgeCommand, RefusesNotFiniteOutsideAndTooLargeSteps)
{
  auto c = config();
  EXPECT_EQ(judge_command(c, at(0.01), at(0.0)), "");
  Joints nan = at(0.0);
  nan[3] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_NE(judge_command(c, nan, at(0.0)), "");
  EXPECT_NE(judge_command(c, at(2.6), at(2.6)), "");
  EXPECT_NE(judge_command(c, at(0.03), at(0.0)), "");
  // NaN in what was sent last does not let a command through either.
  EXPECT_NE(judge_command(c, at(0.0), nan), "");
}

TEST(StopInference, StopsWhenTheCommandEchoesTheReadingWhileMoving)
{
  StopInference s;
  EXPECT_FALSE(s.feed(at(0.1), at(0.0), 0.002));
  EXPECT_FALSE(s.feed(at(0.2), at(0.1), 0.002));
  EXPECT_FALSE(s.feed(at(0.15), at(0.15), 0.002));  // echoed once
  EXPECT_TRUE(s.feed(at(0.15), at(0.15), 0.002));   // twice; the arm was moving when it began
}

TEST(StopInference, StopsAnArmThatTrackedPerfectlyToo)
{
  // The arm already where the hold is on the second cycle: still a cancel of a moving goal.
  StopInference s;
  EXPECT_FALSE(s.feed(at(0.1), at(0.05), 0.002));
  EXPECT_FALSE(s.feed(at(0.1), at(0.1), 0.002));
  EXPECT_TRUE(s.feed(at(0.1), at(0.1), 0.002));
}

TEST(StopInference, StopsASlowMoveToo)
{
  // 0.001 rad a cycle, under the 0.002 rad tolerance in any one cycle; a reading missed just
  // before the cancel.
  StopInference s;
  for (int i = 0; i < 8; ++i) {EXPECT_FALSE(s.feed(at(0.001 * (i + 1)), at(0.001 * i), 0.002));}
  EXPECT_FALSE(s.feed(at(0.009), std::nullopt, 0.002));
  EXPECT_FALSE(s.feed(at(0.009), at(0.009), 0.002));
  EXPECT_TRUE(s.feed(at(0.009), at(0.009), 0.002));
}

TEST(StopInference, StopsWhenEveryOtherReadingIsMissing)
{
  StopInference s;
  EXPECT_FALSE(s.feed(at(0.1), at(0.09), 0.002));
  EXPECT_FALSE(s.feed(at(0.1), at(0.1), 0.002));       // echo 1, was moving
  EXPECT_FALSE(s.feed(at(0.1), std::nullopt, 0.002));  // missed: the echo holds
  EXPECT_TRUE(s.feed(at(0.1), at(0.1), 0.002));        // echo 2
  // A command that changed while a reading was missing starts again.
  StopInference t;
  EXPECT_FALSE(t.feed(at(0.1), at(0.09), 0.002));
  EXPECT_FALSE(t.feed(at(0.1), at(0.1), 0.002));
  EXPECT_FALSE(t.feed(at(0.12), std::nullopt, 0.002));
  EXPECT_FALSE(t.feed(at(0.12), at(0.1), 0.002));
}

TEST(StopInference, StopsWhenTheArmLagsTheHeldCommand)
{
  // JTC holds the reading it had at the cancel; the arm, behind, reads something else after.
  StopInference s;
  EXPECT_FALSE(s.feed(at(0.10), at(0.09), 0.002));
  EXPECT_FALSE(s.feed(at(0.10), at(0.10), 0.002));  // echoes once
  EXPECT_TRUE(s.feed(at(0.10), at(0.103), 0.002));  // the command holds; the arm is past it
}

TEST(StopInference, StopsWhenTheCancelReadingIsMissedAndTheArmLags)
{
  // Cancelled in a cycle without a reading: JTC holds the last one handed out (0.10); the next
  // reading is already past it.
  StopInference s;
  EXPECT_FALSE(s.feed(at(0.09), at(0.08), 0.002));
  EXPECT_FALSE(s.feed(at(0.10), at(0.09), 0.002));
  EXPECT_FALSE(s.feed(at(0.11), at(0.10), 0.002));
  EXPECT_FALSE(s.feed(at(0.10), std::nullopt, 0.002));
  EXPECT_TRUE(s.feed(at(0.10), at(0.104), 0.002));
}

TEST(StopInference, StopsAMoveTooSlowToShowInTheReadings)
{
  // 0.0001 rad a cycle: 0.001 rad over the window, under the tolerance; the commands moved.
  StopInference s;
  for (int i = 0; i < 12; ++i) {
    EXPECT_FALSE(s.feed(at(0.0001 * (i + 1)), at(0.0001 * i), 0.002));
  }
  EXPECT_FALSE(s.feed(at(0.0012), at(0.0012), 0.002));
  EXPECT_TRUE(s.feed(at(0.0012), at(0.0012), 0.002));
}

TEST(StopInference, DoesNotStopAnArmThatIsStill)
{
  StopInference s;
  for (int i = 0; i < 10; ++i) {EXPECT_FALSE(s.feed(at(0.5), at(0.5), 0.002));}
  // A missing reading starts it again.
  EXPECT_FALSE(s.feed(at(0.6), std::nullopt, 0.002));
}

TEST(StillWindow, NeedsTheWholeWindowFreshAndWithoutGaps)
{
  auto c = config();  // window 0.1 s, gap 0.05 s, tolerance 0.002 rad
  StillWindow w;
  const auto t0 = Clock::now();
  for (int i = 0; i <= 15; ++i) {w.add(t0 + i * 8ms, at(0.001 * (i % 2)));}
  EXPECT_TRUE(w.still(c, t0 + 15 * 8ms));
  EXPECT_FALSE(w.still(c, t0 + 15 * 8ms + 60ms));  // the newest is no longer fresh
  StillWindow slow;
  for (int i = 0; i <= 15; ++i) {slow.add(t0 + i * 8ms, at(0.0003 * i));}  // creeps 4.5 mrad
  EXPECT_FALSE(slow.still(c, t0 + 15 * 8ms));
  StillWindow short_one;
  for (int i = 0; i <= 5; ++i) {short_one.add(t0 + i * 8ms, at(0.0));}
  EXPECT_FALSE(short_one.still(c, t0 + 5 * 8ms));  // not a whole window yet
  StillWindow gappy;
  gappy.add(t0, at(0.0));
  gappy.add(t0 + 80ms, at(0.0));
  gappy.add(t0 + 120ms, at(0.0));
  EXPECT_FALSE(gappy.still(c, t0 + 120ms));
}

TEST(ResumeGrant, OnlyForItsStartAndOnlyForAWhile)
{
  auto c = config();
  ResumeGrant g;
  const auto t0 = Clock::now();
  EXPECT_FALSE(g.admits(c, at(0.0), t0));
  g.grant(at(0.5), t0);
  EXPECT_TRUE(g.admits(c, at(0.51), t0 + 100ms));
  EXPECT_FALSE(g.admits(c, at(0.6), t0 + 100ms));   // not this trajectory's start
  EXPECT_FALSE(g.admits(c, at(0.5), t0 + 1500ms));  // expired
  g.drop();
  EXPECT_FALSE(g.admits(c, at(0.5), t0));
}
