// The fake COBOTTA on its own: prints its port and serves until killed. For bringing a whole
// launch up against it, in a container without a network. Never installed.
#include <csignal>
#include <cstdio>
#include <thread>

#include "fake_cobotta.hpp"

namespace
{
volatile std::sig_atomic_t stop = 0;
void on_signal(int) {stop = 1;}
}  // namespace

int main()
{
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  cobotta_driver::FakeCobotta fake;
  std::printf("fake COBOTTA (b-CAP) on 127.0.0.1:%d\n", fake.port());
  std::fflush(stdout);
  while (!stop) {std::this_thread::sleep_for(std::chrono::milliseconds(100));}
  return 0;
}
