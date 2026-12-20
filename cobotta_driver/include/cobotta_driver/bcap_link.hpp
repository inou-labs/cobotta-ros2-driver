// One b-CAP connection with at most ONE call in flight (design §3, §4 "期限は2つ").
//
// send() puts a request on the wire; poll() waits for its reply until a deadline and may be
// called again on a later cycle while the same call is still in flight (a late reply is still
// the reply to THIS call: the serial is checked). call() is send() + poll() for the blocking
// paths (connecting, activating). Replies saying "still executing" (0x0000F001) are skipped.
//
// Anything that makes the order of replies uncertain poisons the link: a malformed frame, a
// serial that is not the one in flight, the peer closing, the call deadline passing. A poisoned
// link is closed and never used again (the caller faults; nothing reconnects).
#ifndef COBOTTA_DRIVER__BCAP_LINK_HPP_
#define COBOTTA_DRIVER__BCAP_LINK_HPP_

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "cobotta_driver/bcap.hpp"
#include "cobotta_driver/tcp_socket.hpp"

namespace cobotta_driver
{

class BcapLink
{
public:
  using Clock = std::chrono::steady_clock;

  enum class Poll { kReply, kWaiting, kFailed };

  bool connect(const std::string & host, std::uint16_t port, int timeout_ms, std::string * why);
  void close();
  bool is_open() const {return socket_.is_open() && !poisoned_;}

  // False (and the link poisoned) when it could not be sent, or when a call is still in flight.
  // Sending may take at most `timeout_ms` (the call's deadline, which starts here: sent_at()).
  bool send(std::int32_t func, const std::vector<bcap::Value> & args, int timeout_ms,
    std::string * why);
  // Waits until `until` for the reply to the call in flight. kReply fills `reply` and frees the
  // link for the next call; kWaiting leaves the call in flight; kFailed poisons the link.
  Poll poll(Clock::time_point until, bcap::Reply * reply, std::string * why);
  // send() then poll() until `timeout_ms`. A timeout poisons the link (the reply would be lost).
  bool call(
    std::int32_t func, const std::vector<bcap::Value> & args, int timeout_ms, bcap::Reply * reply,
    std::string * why);

  bool in_flight() const {return in_flight_;}
  Clock::time_point sent_at() const {return sent_at_;}
  // The function of the call in flight (or of the last one).
  std::int32_t func_in_flight() const {return func_;}

private:
  void poison(std::string * why, const std::string & what);

  TcpSocket socket_;
  std::string pending_;  // bytes received and not yet a whole frame
  std::uint16_t serial_ = 0;
  bool in_flight_ = false;
  bool poisoned_ = false;
  std::int32_t func_ = 0;
  Clock::time_point sent_at_{};
};

}  // namespace cobotta_driver

#endif  // COBOTTA_DRIVER__BCAP_LINK_HPP_
