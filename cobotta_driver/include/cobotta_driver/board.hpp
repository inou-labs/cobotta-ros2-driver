// What the arm (CobottaSystem) and the hand (CobottaHand) of one COBOTTA tell each other, inside
// one ros2_control node (design §5 "確かめるまでの排他"). Keyed by the controller's address:
// components that name the same robot_ip and port share one board.
//
// - The hand moves only while the arm says it is held (out of slave mode).
// - The arm enters slave mode only while the hand says it is settled (no hand request running,
//   and the hand known to be still).
// - A hand that lost an answer faults the arm too: the whole driver stops (design §5).
// - The IO component (CobottaIo) writes an output only while the arm says it is held, and the arm
//   does not enter slave mode while an output is being written and read back; a lost IO answer
//   faults the arm too.
// - The IO component's power requests (Motor, MotionPreparation, ClearError; 2026-12-22) run only
//   while the arm does not hold the controller's arm (arm_taken false), and the arm does not take
//   it while one runs (power_busy). The same crossing: each says first, then looks.
//
// The two checks are crossed: each side first says what it is about to do, then looks at the
// other (seq_cst atomics), so the hand cannot start while the arm starts entering.
#ifndef COBOTTA_DRIVER__BOARD_HPP_
#define COBOTTA_DRIVER__BOARD_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <set>
#include <string>

namespace cobotta_driver
{

class Board
{
public:
  std::atomic<bool> arm_present{false};
  std::atomic<bool> arm_held{false};
  // Until when (steady clock, ns) arm_held counts: the arm's loop renews it every cycle, so a
  // stalled loop stops vouching for the arm.
  std::atomic<std::int64_t> arm_held_until_ns{0};
  // The arm (CobottaSystem) holds, or is about to take, the controller's arm (TakeArm). Set before
  // TakeArm is sent, cleared only after GiveArm is answered.
  std::atomic<bool> arm_taken{false};
  // A power request (CobottaIo) is running.
  std::atomic<bool> power_busy{false};
  std::atomic<bool> hand_unsettled{false};
  // A hand component has configured for this COBOTTA (it never unregisters).
  std::atomic<bool> hand_registered{false};
  // Until when (steady clock, ns) the hand's newest read counts as current: the hand's state is
  // believed only while its reads keep coming (a stalled reader says nothing).
  std::atomic<std::int64_t> hand_fresh_until_ns{0};

  // An output being written and read back (CobottaIo).
  std::atomic<bool> io_busy{false};
  // An IO component has taken this COBOTTA (one at most: only it clears io_busy).
  std::atomic<bool> io_registered{false};
  // The IO's outputs are not known: not read back since it was activated, or a write read back
  // different. The arm stays out of slave mode meanwhile.
  std::atomic<bool> io_unsettled{false};
  // The IO's worker is believed alive until then (steady ns; pushed by every state read).
  std::atomic<std::int64_t> io_fresh_until_ns{0};
  // Outputs whose last write read back different (kept here, past a CobottaIo's life).
  std::mutex io_mutex;
  std::set<int> io_mismatched;

  void fault_hand(const std::string & why);
  bool hand_faulted() const {return hand_faulted_;}
  std::string hand_fault() const;
  void fault_io(const std::string & why);
  bool io_faulted() const {return io_faulted_;}
  std::string io_fault() const;

private:
  std::atomic<bool> hand_faulted_{false};
  std::atomic<bool> io_faulted_{false};
  mutable std::mutex mutex_;
  std::string hand_fault_;
  std::string io_fault_;
};

std::int64_t steady_ns();
std::shared_ptr<Board> board_for(const std::string & robot_ip, std::uint16_t port);

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__BOARD_HPP_
