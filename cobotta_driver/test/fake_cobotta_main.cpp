// The fake COBOTTA on its own: serves on 127.0.0.1 until killed, and prints when slave mode is
// entered or left. `fake_cobotta_server [port] [power]` (0 or none: any free port; `power`: Motor,
// MotionPreparation, ManualResetPreparation and ClearError are taken, for the power requests;
// without it they are forbidden). `fake_cobotta_server port power <file>`: while <file> exists,
// MotionPreparation moves joint 1 by 2° (an arm that moves while it is prepared). It
// exits with 2 when it cannot listen. For bringing a whole launch up against it, in a
// container without a network. Never installed.
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <thread>

#include "fake_cobotta.hpp"

namespace
{
volatile std::sig_atomic_t stop = 0;
void on_signal(int) {stop = 1;}
}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  std::unique_ptr<cobotta_driver::FakeCobotta> owned;
  try {
    owned = std::make_unique<cobotta_driver::FakeCobotta>(argc > 1 ? std::atoi(argv[1]) : 0);
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s\n", e.what());
    return 2;
  }
  auto & fake = *owned;
  const bool power = argc > 2 && std::string(argv[2]) == "power";
  const std::string moves_while = argc > 3 ? argv[3] : "";
  // TakeArm is refused while this file exists (a power request refused part-way).
  const std::string refuse_take_arm_while = argc > 4 ? argv[4] : "";
  std::printf("fake COBOTTA (b-CAP) on 127.0.0.1:%d\n", fake.port());
  std::fflush(stdout);
  bool slave = false;
  while (!stop) {
    if (!moves_while.empty()) {
      std::error_code ignored;
      fake.move_on_motion_preparation_deg = std::filesystem::exists(moves_while, ignored) ? 2.0 : 0.0;
    }
    if (!refuse_take_arm_while.empty()) {
      std::error_code ignored;
      fake.refuse_take_arm = std::filesystem::exists(refuse_take_arm_while, ignored);
    }
    if (fake.slave() != slave) {
      slave = fake.slave();
      std::printf("fake COBOTTA: slave mode %s\n", slave ? "entered" : "left");
      std::fflush(stdout);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  // What it was sent that no path may send (design §2).
  int forbidden = 0;
  for (const auto & c : fake.commands()) {
    for (const char * never : {"Motor", "ClearError", "ManualReset", "ResetStoState",
        "MotionPreparation", "ManualResetPreparation", "ExtSpeed", "AutoCal"})
    {
      const bool asked = power && (std::string(never) == "Motor" ||
        std::string(never) == "ClearError" || std::string(never) == "MotionPreparation" ||
        std::string(never) == "ManualResetPreparation");
      if (c == never && !asked) {
        std::printf("fake COBOTTA: FORBIDDEN command received: %s\n", never);
        ++forbidden;
      }
    }
  }
  std::fflush(stdout);
  return forbidden == 0 ? 0 : 3;
}
