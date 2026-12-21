// CobottaHand against the fake COBOTTA: the frames it sends (copied from the Web app's wire
// tests, arm-server/cobotta-wire.test.ts), the end judgements, the exclusion with the arm, and
// a lost answer.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <atomic>
#include <functional>
#include <memory>
#include <thread>

#include "cobotta_driver/board.hpp"
#include "cobotta_driver/cobotta_hand.hpp"
#include "cobotta_driver/cobotta_system.hpp"
#include "description.hpp"
#include "fake_cobotta.hpp"

using namespace cobotta_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
constexpr int kMove = 1;
constexpr int kGrip = 2;

class CobottaHandTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    fake.hand_grip_speed_mm_s = 50.0;  // a grip in well under a second
    board = board_for("127.0.0.1", static_cast<std::uint16_t>(fake.port()));
    // The arm, played here: present and held unless a test says otherwise.
    board->arm_present = true;
    board->arm_held = true;
    board->arm_held_until_ns = steady_ns() + 600'000'000'000LL;
  }

  void TearDown() override
  {
    hw.reset();
    board->arm_present = false;
    board->arm_held = false;
    for (const char * never : {"Motor", "ClearError", "ManualReset", "ResetStoState",
        "MotionPreparation", "ExtSpeed"})
    {
      EXPECT_EQ(fake.count(never), 0u) << never;
    }
  }

  CallbackReturn init(ParamMap params = {}, const std::vector<std::string> & drop = {})
  {
    auto p = hand_params(fake.port());
    for (auto & [k, v] : params) {p[k] = v;}
    for (auto & k : drop) {p.erase(k);}
    hw = std::make_unique<CobottaHand>();
    auto r = hw->on_init(hand_description(p));
    if (r != CallbackReturn::SUCCESS) {return r;}
    states = hw->export_state_interfaces();
    commands = hw->export_command_interfaces();
    return r;
  }

  bool activate()
  {
    return hw->on_configure(lifecycle) == CallbackReturn::SUCCESS &&
           hw->on_activate(lifecycle) == CallbackReturn::SUCCESS;
  }

  void set(const std::string & name, double v)
  {
    for (auto & c : commands) {
      if (c.get_name() == "hand/" + name) {(void)c.set_value(v); return;}
    }
    throw std::runtime_error("no command interface " + name);
  }
  double get(const std::string & name)
  {
    for (auto & s : states) {
      if (s.get_name() == "hand/" + name) {return s.get_value();}
    }
    return NAN;
  }

  // The controller manager's loop at 125 Hz until `done` or `timeout`.
  bool cycle_until(std::function<bool()> done, std::chrono::milliseconds timeout = 5000ms)
  {
    rclcpp::Time time(0, 0, RCL_STEADY_TIME);
    rclcpp::Duration period(0, 8000000);
    const auto until = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < until) {
      last_read = hw->read(time, period);
      if (done()) {return true;}
      last_write = hw->write(time, period);
      std::this_thread::sleep_for(8ms);
    }
    return false;
  }

  bool ready() {return cycle_until([&] {return get("status") == 1.0;});}

  // One request; returns its HandResult code (-1: no answer in time).
  int request(double kind, double width_or_force, double speed = 0.0)
  {
    seq += 1.0;
    set("request_kind", kind);
    set("request_width_mm", kind != kGrip ? width_or_force : NAN);
    set("request_speed_mm_s", speed);
    set("request_force_n", kind == kGrip ? width_or_force : NAN);
    set("request_seq", seq);
    const double s = seq;
    if (!cycle_until([&] {return get("request_done") == s;}, 8000ms)) {return -1;}
    return static_cast<int>(get("request_result"));
  }

  FakeCobotta fake;
  std::shared_ptr<Board> board;
  std::unique_ptr<CobottaHand> hw;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp_lifecycle::State lifecycle;
  double seq = 0.0;
  return_type last_read = return_type::OK, last_write = return_type::OK;
};

int code(HandResult r) {return static_cast<int>(r);}
}  // namespace

TEST(HandSpeed, IsAWholePercentTruncatedAndNeverZero)
{
  EXPECT_EQ(hand_speed_percent(20.0, 47.0), 42);   // 42.55 %: never rounded up
  EXPECT_EQ(hand_speed_percent(47.0, 47.0), 100);
  EXPECT_EQ(hand_speed_percent(100.0, 47.0), 100);  // at most 100
  EXPECT_EQ(hand_speed_percent(0.4, 47.0), 0);     // 0.85 %: refused, not sent as 0
  EXPECT_EQ(hand_speed_percent(NAN, 47.0), 0);
}

TEST_F(CobottaHandTest, RefusesToLoadWithoutItsLimits)
{
  for (const char * key : {"hand_max_width_mm", "hand_max_speed_mm_s", "hand_speed_at_full_mm_s",
      "hand_max_force_n", "hand_width_tolerance_mm", "hand_min_width_mm", "robot_type_name"})
  {
    EXPECT_EQ(init({}, {key}), CallbackReturn::ERROR) << key;
  }
  EXPECT_EQ(init({{"hand_min_width_mm", "30"}}), CallbackReturn::ERROR);
  EXPECT_EQ(init({{"hand_max_force_n", "21"}}), CallbackReturn::ERROR);  // the 20 N rating
  EXPECT_EQ(init({{"hand_max_force_n", "20"}}), CallbackReturn::SUCCESS);
  // Under 80 ms of not-busy is not still (HandBusyState ends about 40 ms early).
  EXPECT_EQ(init({{"hand_still_min_ms", "0"}}), CallbackReturn::ERROR);
  EXPECT_EQ(init({{"hand_still_min_ms", "79"}}), CallbackReturn::ERROR);
  // A tolerance that cannot tell open from closed.
  EXPECT_EQ(init({{"hand_width_tolerance_mm", "15"}}), CallbackReturn::ERROR);
  EXPECT_EQ(init({{"hand_width_tolerance_mm", "0.04"}}), CallbackReturn::ERROR);  // < still width
}

TEST_F(CobottaHandTest, IsNotReadyUntilTwoReadsSayStill)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  // Right after activating: not known (the first read has not been compared with a second).
  hw->read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 8000000));
  EXPECT_NE(get("status"), 1.0);
  EXPECT_TRUE(board->hand_unsettled);
  ASSERT_TRUE(ready());
  EXPECT_FALSE(board->hand_unsettled);
  EXPECT_NEAR(get("width_mm"), 29.91, 1e-9);
}

TEST_F(CobottaHandTest, ReadsTooFarApartAreNotAStillRun)
{
  // Every answer 80 ms late (inside call_timeout_ms): two calls a read, so reads come about
  // 180 ms apart, more than 2 x hand_poll_ms + call_timeout_ms (140 ms). The fingers could have
  // moved and come back in between: never ready.
  fake.reply_delay_ms = 80;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_FALSE(cycle_until([&] {return get("status") == 1.0;}, 1500ms));
  EXPECT_TRUE(board->hand_unsettled);
  fake.reply_delay_ms = 0;
  EXPECT_TRUE(ready());
}

TEST_F(CobottaHandTest, AGapInTheReadsTakesReadyAway)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  // The reads slow down past the gap (the hand could have moved and come back unseen).
  fake.reply_delay_ms = 80;
  // Taken away inside (not only shown stale): the board says unsettled.
  EXPECT_TRUE(cycle_until([&] {return board->hand_unsettled.load();}, 2000ms));
  fake.reply_delay_ms = 0;
  EXPECT_TRUE(ready());
}

TEST_F(CobottaHandTest, ARequestWrittenWhileInactiveIsAnsweredCancelled)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  // Written while inactive (write() does not run then).
  set("request_kind", kMove);
  set("request_width_mm", 10.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  ASSERT_TRUE(activate());
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  hw->read(time, rclcpp::Duration(0, 8000000));
  EXPECT_EQ(get("request_done"), 1.0);
  EXPECT_EQ(get("request_result"), code(HandResult::kCancelled));
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

TEST_F(CobottaHandTest, DoesNotSayReadyOnStaleReads)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  bool said_unknown = false;
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  for (int i = 0; i < 5 && !said_unknown; ++i) {
    ASSERT_TRUE(ready());
    board->hand_fresh_until_ns = steady_ns() - 1;
    hw->read(time, rclcpp::Duration(0, 8000000));
    said_unknown = get("status") == 0.0;
  }
  EXPECT_TRUE(said_unknown);
}

TEST_F(CobottaHandTest, MovesRightAfterAStopOnAStillHand)
{
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  set("stop_seq", 1.0);
  ASSERT_TRUE(cycle_until([&] {return get("stop_done") == 1.0;}));
  ASSERT_EQ(get("stop_result"), code(HandResult::kDone));
  EXPECT_EQ(request(kMove, 25.0, 20.0), code(HandResult::kDone));
}

TEST_F(CobottaHandTest, AMoveAfterAStopNotYetDoneIsBusy)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  fake.reply_delay_ms = 60;  // the stop takes a while
  set("stop_seq", 1.0);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  hw->write(time, period);  // the stop taken in this cycle
  set("request_kind", kMove);
  set("request_width_mm", 20.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  hw->write(time, period);  // the move in the next one, the stop not done yet
  fake.reply_delay_ms = 0;
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == 1.0;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kBusy));
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

TEST_F(CobottaHandTest, StopsWhenTheArmIsNoLongerHeld)
{
  fake.hand_full_speed_mm_s = 5.0;  // slow: about 6 s to open
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 29.91);
  set("request_speed_mm_s", 47.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  board->arm_held = false;  // the arm faulted, say
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}, 3000ms));
  EXPECT_EQ(get("request_result"), code(HandResult::kStopped));
  EXPECT_GE(fake.count("HandStop"), 1u);
  EXPECT_LT(get("request_width_mm"), 15.0);
}

TEST_F(CobottaHandTest, DoesNotStartOnAStaleRead)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  // The worker renews the read's freshness about every hand_poll_ms; made stale right before
  // the request, it is caught on almost every try (a few tries for the rare renewal in between).
  bool refused = false;
  for (int i = 0; i < 5 && !refused; ++i) {
    ASSERT_TRUE(ready());
    board->hand_fresh_until_ns = steady_ns() - 1;
    refused = request(kMove, 25.0 + i, 20.0) == code(HandResult::kNotReady);
  }
  EXPECT_TRUE(refused);
}

TEST_F(CobottaHandTest, DeactivatingAnswersARequestNotStarted)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  // Written to the interfaces and taken by write(), then deactivated before the worker runs it.
  board->arm_held = false;  // whatever it would do, it is refused if it starts
  set("request_kind", kMove);
  set("request_width_mm", 10.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  hw->write(time, period);
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  hw->read(time, period);
  EXPECT_EQ(get("request_done"), 1.0);  // answered: never left waiting
  const double result = get("request_result");
  EXPECT_TRUE(result == code(HandResult::kCancelled) || result == code(HandResult::kArmNotHeld))
    << result;
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

TEST_F(CobottaHandTest, ReadsTheWidthOnTheControllerHandle)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  // Controller_Execute (the hand hangs off the controller, not the robot).
  EXPECT_GT(fake.count("HandCurPos"), 0u);
  EXPECT_GT(fake.count("HandBusyState"), 0u);
}

TEST_F(CobottaHandTest, SendsAMoveAsWidthWholePercentAndNext)
{
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 20.0, 20.0), code(HandResult::kDone));
  const auto args = fake.last_args("HandMoveA");
  ASSERT_EQ(args.vt, bcap::kVariant);
  ASSERT_TRUE(args.array);
  ASSERT_EQ(args.variants.size(), 3u);
  EXPECT_EQ(args.variants[0].vt, bcap::kR8);
  EXPECT_DOUBLE_EQ(args.variants[0].numbers[0], 20.0);
  EXPECT_EQ(args.variants[1].vt, bcap::kI4);
  EXPECT_EQ(args.variants[1].numbers[0], 42.0);  // 20 / 47 = 42.55 %, truncated
  EXPECT_EQ(args.variants[2].vt, bcap::kBstr);
  EXPECT_EQ(args.variants[2].strings[0], "Next");
  EXPECT_NEAR(get("request_width_mm"), 20.0, 1.5);
  EXPECT_EQ(get("status"), 1.0);
}

TEST_F(CobottaHandTest, SendsAGripAsWholeNewtonsTrueAndNext)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kGrip, 4.5), code(HandResult::kEmpty));
  const auto args = fake.last_args("HandMoveH");
  ASSERT_EQ(args.variants.size(), 3u);
  // Whole newtons, truncated: 4.5 N goes as 4, never as 5.
  EXPECT_EQ(args.variants[0].vt, bcap::kI4);
  EXPECT_EQ(args.variants[0].numbers[0], 4.0);
  // The direction is a BOOL (closing is true); sent as a number it could open the hand.
  EXPECT_EQ(args.variants[1].vt, bcap::kBool);
  EXPECT_EQ(args.variants[1].numbers[0], 1.0);
  EXPECT_EQ(args.variants[2].vt, bcap::kBstr);
  EXPECT_EQ(args.variants[2].strings[0], "Next");
}

TEST_F(CobottaHandTest, RefusesUnderOneWholeUnitWithoutSending)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kGrip, 0.5), code(HandResult::kInvalid));
  EXPECT_EQ(request(kMove, 20.0, 0.4), code(HandResult::kInvalid));  // 0.85 %
  EXPECT_EQ(request(kMove, 31.0, 20.0), code(HandResult::kInvalid));  // wider than the max
  EXPECT_EQ(request(kMove, 20.0, 48.0), code(HandResult::kInvalid));  // faster than the max
  EXPECT_EQ(request(kGrip, 11.0), code(HandResult::kInvalid));  // harder than the max
  EXPECT_EQ(request(kMove, NAN, 20.0), code(HandResult::kInvalid));
  EXPECT_EQ(request(7, 1.0), code(HandResult::kInvalid));
  EXPECT_EQ(request(1.9, 20.0, 20.0), code(HandResult::kInvalid));  // no kind is 1.9
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
  EXPECT_EQ(fake.count("HandMoveH"), 0u);
}

TEST_F(CobottaHandTest, RefusesAGripWithoutThePendantSpeedOrAboveTheLimit)
{
  ASSERT_EQ(init({}, {"hand_grip_speed_on_pendant_mm_s"}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kGrip, 5.0), code(HandResult::kGripNotAllowed));
  hw.reset();
  ASSERT_EQ(init({{"hand_grip_speed_on_pendant_mm_s", "48"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq = 0.0;
  EXPECT_EQ(request(kGrip, 5.0), code(HandResult::kGripNotAllowed));
  EXPECT_EQ(fake.count("HandMoveH"), 0u);
}

TEST_F(CobottaHandTest, DoesNotMoveUnlessTheArmIsHeld)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  board->arm_held = false;
  EXPECT_EQ(request(kMove, 20.0, 20.0), code(HandResult::kArmNotHeld));
  board->arm_held = true;
  board->arm_held_until_ns = steady_ns() - 1;  // said held, but its loop has stopped renewing it
  EXPECT_EQ(request(kMove, 20.0, 20.0), code(HandResult::kArmNotHeld));
  board->arm_held_until_ns = steady_ns() + 600'000'000'000LL;
  board->arm_present = false;  // no arm component to say so
  EXPECT_EQ(request(kGrip, 5.0), code(HandResult::kArmNotHeld));
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
  EXPECT_EQ(fake.count("HandMoveH"), 0u);
  // Settled again once refused: the arm is not kept out.
  EXPECT_TRUE(cycle_until([&] {return !board->hand_unsettled;}));
}

TEST_F(CobottaHandTest, SaysUnsettledWhileItMoves)
{
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 10.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  EXPECT_TRUE(board->hand_unsettled);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kDone));
  EXPECT_FALSE(board->hand_unsettled);
}

TEST_F(CobottaHandTest, ABusyEndBeforeTheFingersStopIsNotTakenAsArrival)
{
  // 2026-11-02: HandBusyState went false about 40 ms before the fingers stopped, 0.7-1.0 mm short.
  fake.hand_busy_ends_early_ms = 40;
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init({{"hand_settle_ms", "0"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 25.0, 47.0), code(HandResult::kDone));
  // Judged on two still reads, not on the first not-busy one.
  EXPECT_NEAR(get("request_width_mm"), 25.0, 0.05);
}

TEST_F(CobottaHandTest, ASlowMoveWhoseBusyEndsEarlyIsNotDoneBeforeTheFingersStop)
{
  // 1 % (0.47 mm/s): two reads 20 ms apart differ by 0.01 mm, inside hand_still_width_mm, while
  // HandBusyState is already false 40 ms before the fingers stop.
  fake.hand_busy_ends_early_ms = 40;
  fake.set_hand_width_mm(27.91);  // a move only opens: 2 mm wider (past the tolerance) at 1 %
  ASSERT_EQ(init({{"hand_settle_ms", "0"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 29.91);
  set("request_speed_mm_s", 0.47);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_FALSE(fake.hand_moving());  // answered only once the fingers have stopped
  EXPECT_EQ(get("request_result"), code(HandResult::kDone));
  EXPECT_EQ(fake.count("HandMoveA"), 1u);  // it moved: not done without sending
}

TEST_F(CobottaHandTest, AnIoFaultStopsMoves)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  board->fault_io("test");
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 20.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kArmNotHeld));
  EXPECT_FALSE(fake.hand_moving());
}

TEST_F(CobottaHandTest, AWidthTheHandCannotHaveFaults)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  fake.set_hand_width_mm(100.0);
  ASSERT_TRUE(cycle_until([&] {return get("faulted") == 1.0;}));
  EXPECT_TRUE(board->hand_faulted());
  EXPECT_TRUE(board->hand_unsettled);
}

TEST_F(CobottaHandTest, AMoveThatStopsShortIsBlockedAndStaysBlocked)
{
  fake.hand_object_mm = 12.0;
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 25.0, 47.0), code(HandResult::kBlocked));
  EXPECT_NEAR(get("request_width_mm"), 12.0, 0.05);
  EXPECT_EQ(get("status"), 2.0);
  EXPECT_TRUE(board->hand_unsettled);  // the arm does not enter either
  // Not moved again until the driver is started again (after a person looked).
  fake.hand_object_mm = -1.0;
  EXPECT_EQ(request(kMove, 29.0, 20.0), code(HandResult::kNotReady));
  EXPECT_EQ(fake.count("HandMoveA"), 1u);
}

TEST_F(CobottaHandTest, AGripThatStopsBeforeClosedHoldsSomething)
{
  fake.hand_object_mm = 12.0;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kGrip, 5.0), code(HandResult::kGripped));
  EXPECT_NEAR(get("request_width_mm"), 12.0, 0.05);
  EXPECT_EQ(get("status"), 1.0);
}

TEST_F(CobottaHandTest, AStopIsTakenDuringAMoveAndEndsItStopped)
{
  fake.hand_full_speed_mm_s = 10.0;  // 0 -> 29.91 at 100 %: about 3 s
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 29.91);
  set("request_speed_mm_s", 47.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  set("stop_seq", 1.0);
  // The stop is answered once the hand is read still after it, not when HandStop is taken.
  ASSERT_TRUE(cycle_until([&] {return get("stop_done") == 1.0;}));
  EXPECT_FALSE(fake.hand_moving());
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kStopped));
  EXPECT_EQ(get("stop_result"), code(HandResult::kDone));
  EXPECT_LT(get("request_width_mm"), 25.0);
  EXPECT_FALSE(fake.hand_moving());
  // Taken during a move: still known (it read still afterwards).
  EXPECT_EQ(get("status"), 1.0);
}

TEST_F(CobottaHandTest, ASecondRequestWhileOneRunsIsBusyAndNotSent)
{
  fake.hand_full_speed_mm_s = 10.0;
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  set("request_kind", kMove);
  set("request_width_mm", 10.0);
  set("request_speed_mm_s", 47.0);
  set("request_seq", 1.0);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  set("request_kind", kGrip);
  set("request_force_n", 5.0);
  set("request_seq", 2.0);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == 2.0;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kBusy));
  EXPECT_EQ(fake.count("HandMoveH"), 0u);
}

TEST_F(CobottaHandTest, ATimedOutRequestIsToldToStop)
{
  fake.hand_full_speed_mm_s = 5.0;  // 0 -> 29.91: about 6 s
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init({{"hand_motion_timeout_ms", "800"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 29.91, 47.0), code(HandResult::kTimedOut));
  EXPECT_GE(fake.count("HandStop"), 1u);
  EXPECT_EQ(get("status"), 2.0);  // still BLOCKED
}

TEST_F(CobottaHandTest, TheAnswerNumberNeverGoesBack)
{
  fake.hand_full_speed_mm_s = 10.0;
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  set("request_kind", kMove);
  set("request_width_mm", 10.0);
  set("request_speed_mm_s", 47.0);
  set("request_seq", 1.0);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  set("request_seq", 2.0);  // a second writer while the first runs
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == 2.0;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kBusy));
  ASSERT_TRUE(cycle_until([&] {return !fake.hand_moving();}, 5000ms));
  EXPECT_FALSE(cycle_until([&] {return get("request_done") != 2.0;}, 600ms));
  EXPECT_EQ(get("request_result"), code(HandResult::kBusy));
}

TEST_F(CobottaHandTest, ASlowDriftTakesReadyAway)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  // 0.03 mm a step, under hand_still_width_mm (0.05) each time, past it together; not busy.
  double w = get("width_mm");
  bool lost = false;
  for (int i = 0; i < 12 && !lost; ++i) {
    w -= 0.03;
    fake.set_hand_width_mm(w);
    lost = cycle_until([&] {return get("status") == 0.0;}, 70ms);
  }
  EXPECT_TRUE(lost);
}

TEST_F(CobottaHandTest, AStopThatDoesNotStopTheFingersIsNotDone)
{
  fake.hand_full_speed_mm_s = 5.0;  // 0 -> 29.91: about 6 s
  fake.ignore_hand_stop = true;
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init({{"hand_motion_timeout_ms", "800"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 29.91);
  set("request_speed_mm_s", 47.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  set("stop_seq", 1.0);
  ASSERT_TRUE(cycle_until([&] {return get("stop_done") == 1.0;}));
  EXPECT_EQ(get("stop_result"), code(HandResult::kTimedOut));
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kTimedOut));
  EXPECT_EQ(get("status"), 2.0);
  EXPECT_TRUE(board->hand_unsettled);
}

TEST_F(CobottaHandTest, ARequestInTheSameCycleAsAStopIsNotStarted)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  set("request_kind", kMove);
  set("request_width_mm", 10.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  set("stop_seq", 1.0);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == 1.0 && get("stop_done") == 1.0;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kCancelled));  // never started
  EXPECT_EQ(get("stop_result"), code(HandResult::kDone));
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
  EXPECT_FALSE(fake.hand_moving());
}

TEST_F(CobottaHandTest, MovingWithoutARequestIsNotReadyAgainUntilStill)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  const double before = get("reading_seq");
  fake.move_hand_externally(20.0, 20.0);  // the pendant, say
  ASSERT_TRUE(cycle_until([&] {return get("status") == 0.0;}));
  EXPECT_TRUE(board->hand_unsettled);
  EXPECT_EQ(request(kMove, 25.0, 20.0), code(HandResult::kNotReady));
  ASSERT_TRUE(ready());
  EXPECT_FALSE(board->hand_unsettled);
  EXPECT_NEAR(get("width_mm"), 20.0, 0.05);
  EXPECT_GT(get("reading_seq"), before);  // each read has a new number
}

TEST_F(CobottaHandTest, ALostAnswerFaultsTheHandAndTheArm)
{
  fake.swallow("HandMoveA");
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 5.0, 10.0), code(HandResult::kNoAnswer));
  EXPECT_EQ(get("faulted"), 1.0);
  // The controller acted on it (only the reply was lost): the fingers go on, and the driver
  // sends nothing more, not even HandStop (design §5: a person power-cycles the controller).
  EXPECT_TRUE(fake.hand_moving());
  EXPECT_EQ(fake.count("HandStop"), 0u);
  EXPECT_EQ(last_read, return_type::ERROR);
  EXPECT_TRUE(board->hand_faulted());
  EXPECT_TRUE(board->hand_unsettled);
  // Nothing more is sent, and it does not come back by itself.
  const auto sent = fake.commands().size();
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(fake.commands().size(), sent);
  EXPECT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::ERROR);
  EXPECT_EQ(hw->on_configure(lifecycle), CallbackReturn::FAILURE);
}

TEST_F(CobottaHandTest, AStopWaitingWhenTheAnswerIsLostIsAnsweredAndTheThreadEnds)
{
  fake.swallow("HandMoveA");
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  set("request_kind", kMove);
  set("request_width_mm", 10.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  // The stop comes while HandMoveA waits for its (lost) answer.
  ASSERT_TRUE(cycle_until([&] {return fake.count("HandMoveA") == 1u;}));
  set("stop_seq", 1.0);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == 1.0 && get("stop_done") == 1.0;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kNoAnswer));
  EXPECT_EQ(get("stop_result"), code(HandResult::kNoAnswer));
  EXPECT_EQ(fake.count("HandStop"), 0u);
  // A later request is answered at once, and nothing is sent.
  set("request_seq", 2.0);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == 2.0;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kNoAnswer));
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::ERROR);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
}

TEST_F(CobottaHandTest, AGoneHandIsNotStillForTheArm)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_FALSE(board->hand_unsettled);
  hw.reset();
  EXPECT_TRUE(board->hand_unsettled);
}

TEST_F(CobottaHandTest, ARefusedMoveIsRefusedNotAFault)
{
  fake.refuse_hand = true;
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 20.0, 20.0), code(HandResult::kRefused));
  EXPECT_EQ(get("faulted"), 0.0);
}

// The arm and the hand together, on one fake (two connections). The arm runs its 125 Hz loop
// on a thread of its own, as the controller manager would.
class ArmLoop
{
public:
  explicit ArmLoop(CobottaSystem & arm)
  : arm_(arm), thread_([this] {
        rclcpp::Time time(0, 0, RCL_STEADY_TIME);
        rclcpp::Duration period(0, 8000000);
        while (running_) {
          if (arm_.read(time, period) != return_type::OK) {result_ = return_type::ERROR;}
          if (arm_.write(time, period) != return_type::OK) {result_ = return_type::ERROR;}
          std::this_thread::sleep_for(8ms);
        }
      }) {}
  ~ArmLoop() {running_ = false; thread_.join();}
  return_type result() const {return result_;}

private:
  CobottaSystem & arm_;
  std::atomic<bool> running_{true};
  std::atomic<return_type> result_{return_type::OK};
  std::thread thread_;
};

TEST_F(CobottaHandTest, WithAHandTheArmDoesNotEnterBeforeTheHandIsConfigured)
{
  // The arm configured and activated first, the hand not configured at all yet.
  board->arm_present = false;
  board->arm_held = false;
  auto p = test_params(fake.port());
  p["hand"] = "true";
  auto arm = std::make_unique<CobottaSystem>();
  ASSERT_EQ(arm->on_init(description(p)), CallbackReturn::SUCCESS);
  auto arm_states = arm->export_state_interfaces();
  auto arm_commands = arm->export_command_interfaces();
  ASSERT_EQ(arm->on_configure(lifecycle), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_FALSE(fake.slave());
  EXPECT_FALSE(arm->in_slave_mode());
  arm.reset();
}

TEST_F(CobottaHandTest, TheArmStartsHeldWhileTheHandIsNotKnownAndFaultsWithIt)
{
  fake.set_hand_width_mm(0.0);  // closed: a move only opens
  board->arm_present = false;
  board->arm_held = false;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(hw->on_configure(lifecycle) == CallbackReturn::SUCCESS);
  auto p = test_params(fake.port());
  p["hand"] = "true";
  auto arm = std::make_unique<CobottaSystem>();
  ASSERT_EQ(arm->on_init(description(p)), CallbackReturn::SUCCESS);
  auto arm_states = arm->export_state_interfaces();
  auto arm_commands = arm->export_command_interfaces();
  ASSERT_EQ(arm->on_configure(lifecycle), CallbackReturn::SUCCESS);
  // The hand is configured, not active: not known to be still. The arm does not enter.
  ASSERT_EQ(arm->on_activate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_FALSE(fake.slave());
  EXPECT_FALSE(board->arm_held);  // not before its cycle reads it still
  {
    ArmLoop loop(*arm);
    ASSERT_TRUE(cycle_until([&] {return board->arm_held.load();}));
    ASSERT_EQ(hw->on_activate(lifecycle), CallbackReturn::SUCCESS);
    ASSERT_TRUE(ready());
    // The hand moves while the arm is held.
    EXPECT_EQ(request(kMove, 20.0, 20.0), code(HandResult::kDone));
    // A lost hand answer stops the arm too.
    fake.swallow("HandMoveH");
    EXPECT_EQ(request(kGrip, 5.0), code(HandResult::kNoAnswer));
    ASSERT_TRUE(cycle_until([&] {return loop.result() == return_type::ERROR;}, 1000ms));
  }
  EXPECT_FALSE(board->arm_held);
  EXPECT_FALSE(fake.slave());
  arm.reset();
}

TEST_F(CobottaHandTest, ADeactivatedArmIsNotHeldForTheHand)
{
  board->arm_present = false;
  board->arm_held = false;
  auto arm = std::make_unique<CobottaSystem>();
  ASSERT_EQ(arm->on_init(description(test_params(fake.port()))), CallbackReturn::SUCCESS);
  auto arm_states = arm->export_state_interfaces();
  auto arm_commands = arm->export_command_interfaces();
  ASSERT_EQ(arm->on_configure(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_FALSE(board->arm_held);  // configured, not active
  ASSERT_EQ(arm->on_activate(lifecycle), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_FALSE(board->arm_held);  // held, but not active
  ASSERT_EQ(arm->on_activate(lifecycle), CallbackReturn::SUCCESS);  // again: starts held
  {
    // No hand component here: only the arm's loop runs.
    ArmLoop loop(*arm);
    const auto until = std::chrono::steady_clock::now() + 3s;
    while (!board->arm_held && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(10ms);
    }
    ASSERT_TRUE(board->arm_held);
  }
  arm.reset();
  EXPECT_FALSE(board->arm_held);  // gone
  arm = std::make_unique<CobottaSystem>();
  ASSERT_EQ(arm->on_init(description(test_params(fake.port()))), CallbackReturn::SUCCESS);
  arm_states = arm->export_state_interfaces();
  arm_commands = arm->export_command_interfaces();
  ASSERT_EQ(arm->on_configure(lifecycle), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(lifecycle), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  // Its cycle may still run while inactive: it reads the arm still, and still does not say held.
  {
    ArmLoop loop(*arm);
    std::this_thread::sleep_for(400ms);
    EXPECT_FALSE(board->arm_held);
  }
  arm.reset();
}

TEST_F(CobottaHandTest, AMoveNarrowerThanTheWidthReadNowIsNotSent)
{
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  // Open (29.91): HandMoveA takes no force ceiling, so a narrower width is never sent.
  EXPECT_EQ(request(kMove, 10.0, 20.0), code(HandResult::kWouldClose));
  EXPECT_NEAR(get("request_width_mm"), 29.91, 0.05);
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
  EXPECT_EQ(get("status"), 1.0);  // nothing moved: still ready
}

TEST_F(CobottaHandTest, AMoveWithinTheToleranceOfTheWidthReadNowIsDoneWithoutSending)
{
  // Read wider than the widest width a move may ask (within the read tolerance): a move to the
  // widest width would close by the difference; it is already there and nothing is sent.
  fake.set_hand_width_mm(30.5);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 29.91, 20.0), code(HandResult::kDone));
  EXPECT_NEAR(get("request_width_mm"), 30.5, 0.05);
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

// The sending step reads the width at least twice (two still reads hand_still_min_ms apart): the
// second HandCurPos after a request is written is in that step (at most one poll is in flight).
TEST_F(CobottaHandTest, AWidthChangedWhileTheSendingStepReadsItIsNotSentIfItWouldClose)
{
  fake.set_hand_width_mm(5.0);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  // Widened by something the driver did not do, while the sending step reads: it reads still
  // again at the new width, and a move to 10 mm would close.
  fake.on_hand_cur_pos([&](int n) {if (n == 2) {fake.set_hand_width_mm(20.0);}});
  EXPECT_EQ(request(kMove, 10.0, 20.0), code(HandResult::kWouldClose));
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

TEST_F(CobottaHandTest, AStopTakenWhileTheWidthIsReadBeforeAMoveCancelsIt)
{
  fake.set_hand_width_mm(0.0);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  std::atomic<bool> now{false};
  fake.on_hand_cur_pos([&](int n) {if (n == 2) {now = true;}});
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 20.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", seq);
  bool stop_written = false;
  ASSERT_TRUE(cycle_until([&] {
      if (now && !stop_written) {set("stop_seq", 1.0); stop_written = true;}
      return get("request_done") == seq;
    }));
  EXPECT_TRUE(stop_written);
  EXPECT_EQ(get("request_result"), code(HandResult::kCancelled));
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

TEST_F(CobottaHandTest, AnArmLostWhileTheWidthIsReadBeforeAMoveRefusesIt)
{
  fake.set_hand_width_mm(0.0);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  // The arm faults while the sending step reads the width: looked at again after the reads.
  fake.on_hand_cur_pos([&](int n) {if (n == 2) {board->arm_held = false;}});
  EXPECT_EQ(request(kMove, 20.0, 20.0), code(HandResult::kArmNotHeld));
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

TEST_F(CobottaHandTest, ADeactivationWhileTheWidthIsReadBeforeAMoveSendsNothing)
{
  fake.set_hand_width_mm(0.0);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  std::thread deactivating;
  std::atomic<bool> deactivated{false};
  fake.on_hand_cur_pos([&](int n) {
      if (n == 2) {
        deactivating = std::thread([&] {(void)hw->on_deactivate(lifecycle); deactivated = true;});
      }
    });
  set("request_kind", kMove);
  set("request_width_mm", 20.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  hw->write(time, period);  // taken; the worker runs it and reads the width
  const auto until = std::chrono::steady_clock::now() + 5s;
  while (!deactivated && std::chrono::steady_clock::now() < until) {std::this_thread::sleep_for(5ms);}
  if (deactivating.joinable()) {deactivating.join();}
  fake.on_hand_cur_pos(nullptr);
  ASSERT_TRUE(deactivated);
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
}

TEST_F(CobottaHandTest, AClosingDuringAMoveStopsItAtOnceAndBlocks)
{
  fake.set_hand_width_mm(5.0);
  fake.hand_full_speed_mm_s = 5.0;  // slow: room to close it from outside meanwhile
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 25.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.move_hand_externally(2.0, 20.0);  // the pendant closes it, say
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kBlocked));
  EXPECT_GE(fake.count("HandStop"), 1u);
  EXPECT_EQ(get("status"), 2.0);
}

TEST_F(CobottaHandTest, OpenedPastTheTargetAfterTheReadTheMoveClosesAndIsStopped)
{
  // Read 5 mm, the move to 20 mm sent, then the fingers opened to 29 mm (the pendant, say): the
  // move now closes toward 20 mm. Narrower than the widest read since it was sent: stopped.
  fake.set_hand_width_mm(5.0);
  fake.hand_full_speed_mm_s = 5.0;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 20.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.jump_hand_keeping_target(29.0);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kBlocked));
  EXPECT_GE(fake.count("HandStop"), 1u);
  EXPECT_GT(get("request_width_mm"), 27.0);  // stopped soon after it began to close
}

TEST_F(CobottaHandTest, AClosingDuringAMoveStaysBlockedThroughADeactivation)
{
  fake.set_hand_width_mm(5.0);
  fake.hand_full_speed_mm_s = 5.0;
  fake.ignore_hand_stop = true;  // it does not stop: the move is still waited on when deactivated
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 25.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.move_hand_externally(2.0, 5.0);
  ASSERT_TRUE(cycle_until([&] {return get("status") == 2.0;}));
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  fake.ignore_hand_stop = false;
  ASSERT_EQ(hw->on_activate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_FALSE(ready());  // blocked until the driver is started again after a person looked
  EXPECT_EQ(get("status"), 2.0);
}

TEST_F(CobottaHandTest, ARefusedStopAfterAClosingDuringAMoveIsSentAgain)
{
  fake.set_hand_width_mm(5.0);
  fake.hand_full_speed_mm_s = 5.0;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  fake.refuse_hand_stops = 2;
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 25.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.move_hand_externally(2.0, 5.0);
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  EXPECT_EQ(get("request_result"), code(HandResult::kBlocked));
  EXPECT_GE(fake.count("HandStop"), 3u);  // two refused, then taken
  EXPECT_FALSE(fake.hand_moving());
}

TEST_F(CobottaHandTest, AClosingDuringAMoveWhoseStopIsNeverTakenFaultsTheHand)
{
  fake.set_hand_width_mm(5.0);
  fake.hand_full_speed_mm_s = 5.0;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  fake.refuse_hand_stops = 1000000;
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 25.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.move_hand_externally(2.0, 5.0);
  // Faults at the move's deadline (hand_settle_ms after the travel time), not before.
  ASSERT_TRUE(cycle_until([&] {return get("faulted") == 1.0;}, 15000ms));
  EXPECT_TRUE(board->hand_faulted());
  fake.refuse_hand_stops = 0;
}

TEST_F(CobottaHandTest, AfterAClosingStopStillnessIsReadOnlyFromReadsAfterTheStop)
{
  // The read that found the closing came before the HandStop: it does not count toward stillness.
  // With a HandStop answered in 80 ms, counting it would end after 2-3 reads (100 ms from that
  // read); counted from the reads after the stop it takes about 10 (hand_poll_ms 10).
  fake.set_hand_width_mm(5.0);
  ASSERT_EQ(init({{"hand_poll_ms", "10"}, {"hand_still_min_ms", "100"}}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  fake.hand_full_speed_mm_s = 5.0;
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 25.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.hand_stop_delay_ms = 80;
  fake.set_hand_width_mm(3.0);  // closed and still at once
  ASSERT_TRUE(cycle_until([&] {return get("request_done") == seq;}));
  fake.hand_stop_delay_ms = 0;
  EXPECT_EQ(get("request_result"), code(HandResult::kBlocked));
  const auto all = fake.commands();
  std::size_t last_stop = all.size();
  for (std::size_t i = 0; i < all.size(); ++i) {if (all[i] == "HandStop") {last_stop = i;}}
  ASSERT_LT(last_stop, all.size());
  std::size_t reads_after = 0;
  for (std::size_t i = last_stop + 1; i < all.size(); ++i) {reads_after += all[i] == "HandCurPos";}
  EXPECT_GE(reads_after, 7u);
}

TEST_F(CobottaHandTest, AHandSeenMovingWhileADeactivationCancelsAMoveIsNotLeftReadyAndIsStopped)
{
  fake.set_hand_width_mm(5.0);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  std::thread deactivating;
  std::atomic<bool> deactivated{false};
  // While the sending step reads the width, the pendant moves the fingers and the driver is
  // deactivated (the deactivation is under way before this read is answered).
  fake.on_hand_cur_pos([&](int n) {
      if (n == 2) {
        fake.move_hand_externally(15.0, 5.0);
        deactivating = std::thread([&] {(void)hw->on_deactivate(lifecycle); deactivated = true;});
        std::this_thread::sleep_for(30ms);
      }
    });
  set("request_kind", kMove);
  set("request_width_mm", 20.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  hw->write(time, period);
  const auto until = std::chrono::steady_clock::now() + 5s;
  while (!deactivated && std::chrono::steady_clock::now() < until) {std::this_thread::sleep_for(5ms);}
  if (deactivating.joinable()) {deactivating.join();}
  fake.on_hand_cur_pos(nullptr);
  ASSERT_TRUE(deactivated);
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
  EXPECT_GE(fake.count("HandStop"), 1u);  // seen moving: told to stop on the way out
}

TEST_F(CobottaHandTest, AWidthChangedWithoutBusyWhileADeactivationCancelsAMoveIsStopped)
{
  // HandBusyState says still, but the width read in the sending step is not the one known before:
  // the hand moved. The deactivation taken meanwhile stops it on the way out.
  fake.set_hand_width_mm(5.0);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  std::thread deactivating;
  std::atomic<bool> deactivated{false};
  fake.on_hand_cur_pos([&](int n) {
      if (n == 2) {
        fake.set_hand_width_mm(15.0);
        deactivating = std::thread([&] {(void)hw->on_deactivate(lifecycle); deactivated = true;});
        std::this_thread::sleep_for(30ms);
      }
    });
  set("request_kind", kMove);
  set("request_width_mm", 20.0);
  set("request_speed_mm_s", 20.0);
  set("request_seq", 1.0);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  hw->write(time, period);
  const auto until = std::chrono::steady_clock::now() + 5s;
  while (!deactivated && std::chrono::steady_clock::now() < until) {std::this_thread::sleep_for(5ms);}
  if (deactivating.joinable()) {deactivating.join();}
  fake.on_hand_cur_pos(nullptr);
  ASSERT_TRUE(deactivated);
  EXPECT_EQ(fake.count("HandMoveA"), 0u);
  EXPECT_GE(fake.count("HandStop"), 1u);
}

TEST_F(CobottaHandTest, AClosingStopRefusedThenTakenOnDeactivationKeepsItBlockedNotFaulted)
{
  fake.set_hand_width_mm(5.0);
  fake.hand_full_speed_mm_s = 5.0;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  fake.refuse_hand_stops = 1000000;
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 25.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.move_hand_externally(2.0, 5.0);
  ASSERT_TRUE(cycle_until([&] {return get("status") == 2.0;}));  // found, its stops refused
  // From now HandStop is taken: the deactivation's (the worker may send one more before it ends,
  // also taken; either way one was taken and nothing faults).
  fake.refuse_hand_stops = 0;
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_EQ(get("faulted"), 0.0);
  EXPECT_FALSE(board->hand_faulted());
  ASSERT_EQ(hw->on_activate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_EQ(get("status"), 2.0);  // still blocked
}

TEST_F(CobottaHandTest, AWidthChangedAfterAMoveThatWasNotSentIsSeen)
{
  fake.set_hand_width_mm(20.0);
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  EXPECT_EQ(request(kMove, 10.0, 20.0), code(HandResult::kWouldClose));
  fake.set_hand_width_mm(12.0);  // the pendant, say: still again, at another width
  // The idle watch goes on from the still read the move ended on, so the change is seen.
  EXPECT_TRUE(cycle_until([&] {return get("status") != 1.0;}, 2000ms));
}

TEST_F(CobottaHandTest, AClosingStopTakenOnTheWorkersWayOutIsNotFaultedWhenTheLastIsRefused)
{
  fake.set_hand_width_mm(5.0);
  fake.hand_full_speed_mm_s = 5.0;
  ASSERT_EQ(init(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(ready());
  fake.refuse_hand_stops = 1000000;
  seq += 1.0;
  set("request_kind", kMove);
  set("request_width_mm", 25.0);
  set("request_speed_mm_s", 5.0);
  set("request_seq", seq);
  ASSERT_TRUE(cycle_until([&] {return fake.hand_moving();}));
  fake.move_hand_externally(2.0, 5.0);
  ASSERT_TRUE(cycle_until([&] {return get("status") == 2.0;}));
  // Refused, then the next taken, then refused again: whichever HandStop the worker or the
  // deactivation sends, one was taken.
  fake.refuse_hand_stops = 0;
  fake.on_hand_stop_taken_refuse_next = true;
  ASSERT_EQ(hw->on_deactivate(lifecycle), CallbackReturn::SUCCESS);
  EXPECT_EQ(get("faulted"), 0.0);
}
