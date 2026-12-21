#include "cobotta_driver/board.hpp"

#include <chrono>
#include <map>

namespace cobotta_driver
{

void Board::fault_hand(const std::string & why)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (hand_fault_.empty()) {hand_fault_ = why;}
  hand_faulted_ = true;
}

std::string Board::hand_fault() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return hand_fault_;
}

void Board::fault_io(const std::string & why)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (io_fault_.empty()) {io_fault_ = why;}
  io_faulted_ = true;
}

std::string Board::io_fault() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return io_fault_;
}

std::int64_t steady_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::shared_ptr<Board> board_for(const std::string & robot_ip, std::uint16_t port)
{
  static std::mutex mutex;
  static std::map<std::string, std::weak_ptr<Board>> boards;
  std::lock_guard<std::mutex> lock(mutex);
  const std::string key = robot_ip + ":" + std::to_string(port);
  auto board = boards[key].lock();
  if (!board) {
    board = std::make_shared<Board>();
    boards[key] = board;
  }
  return board;
}

}  // namespace cobotta_driver
