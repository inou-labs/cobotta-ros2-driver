#include "cobotta_driver/bcap_link.hpp"

#include <algorithm>

namespace cobotta_driver
{

bool BcapLink::connect(
  const std::string & host, std::uint16_t port, int timeout_ms, std::string * why)
{
  close();
  poisoned_ = false;
  if (!socket_.connect(host, port, timeout_ms, why)) {return false;}
  return true;
}

void BcapLink::close()
{
  socket_.close();
  pending_.clear();
  in_flight_ = false;
}

void BcapLink::poison(std::string * why, const std::string & what)
{
  if (why) {*why = what;}
  poisoned_ = true;
  close();
}

bool BcapLink::send(
  std::int32_t func, const std::vector<bcap::Value> & args, int timeout_ms, std::string * why)
{
  if (!is_open()) {
    if (why) {*why = "the b-CAP connection is not open";}
    return false;
  }
  if (in_flight_) {
    if (why) {*why = "a b-CAP call is still in flight";}
    return false;
  }
  // Serial 0 is skipped: the reference starts at 1 and wraps 0xFFFF -> 1.
  serial_ = static_cast<std::uint16_t>(serial_ == 0xFFFF ? 1 : serial_ + 1);
  std::string frame;
  try {
    frame = bcap::encode_request(serial_, 0, func, args);
  } catch (const bcap::Malformed & e) {
    if (why) {*why = e.what();}
    return false;
  }
  // The call's deadline runs from the start of sending: a send that stalls uses it up.
  sent_at_ = Clock::now();
  const auto io = socket_.send_all(frame, timeout_ms);
  if (io != TcpSocket::Io::kOk) {
    poison(why, "the b-CAP request could not be sent within " + std::to_string(timeout_ms) + " ms");
    return false;
  }
  in_flight_ = true;
  func_ = func;
  return true;
}

BcapLink::Poll BcapLink::poll(Clock::time_point until, bcap::Reply * reply, std::string * why)
{
  if (!is_open() || !in_flight_) {
    if (why) {*why = "no b-CAP call in flight";}
    return Poll::kFailed;
  }
  while (true) {
    // A whole frame already here?
    try {
      if (auto n = bcap::frame_length(pending_); n && pending_.size() >= *n) {
        const std::string frame = pending_.substr(0, *n);
        pending_.erase(0, *n);
        bcap::Reply r = bcap::decode_reply(frame);
        if (r.serial != serial_) {
          poison(
            why, "a b-CAP reply with serial " + std::to_string(r.serial) + " came while " +
            std::to_string(serial_) + " was in flight");
          return Poll::kFailed;
        }
        if (r.hresult == bcap::kExecuting) {continue;}
        in_flight_ = false;
        *reply = std::move(r);
        return Poll::kReply;
      }
    } catch (const bcap::Malformed & e) {
      poison(why, e.what());
      return Poll::kFailed;
    }
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      until - Clock::now()).count();
    if (left < 0) {return Poll::kWaiting;}
    std::uint8_t buffer[4096];
    std::size_t received = 0;
    const auto io = socket_.receive(
      buffer, sizeof(buffer), &received, static_cast<int>(std::max<long>(left, 0)));
    if (io == TcpSocket::Io::kTimedOut) {
      if (Clock::now() >= until) {return Poll::kWaiting;}
      continue;
    }
    if (io != TcpSocket::Io::kOk) {
      poison(why, "the b-CAP connection closed or failed while a reply was awaited");
      return Poll::kFailed;
    }
    pending_.append(reinterpret_cast<const char *>(buffer), received);
  }
}

bool BcapLink::call(
  std::int32_t func, const std::vector<bcap::Value> & args, int timeout_ms, bcap::Reply * reply,
  std::string * why)
{
  if (!send(func, args, timeout_ms, why)) {return false;}
  const auto until = sent_at_ + std::chrono::milliseconds(timeout_ms);
  switch (poll(until, reply, why)) {
    case Poll::kReply:
      // Read after the deadline (the thread was late): the call already counts as lost.
      if (Clock::now() > until) {
        poison(why, "the b-CAP reply was taken after " + std::to_string(timeout_ms) + " ms");
        return false;
      }
      return true;
    case Poll::kWaiting:
      poison(why, "no b-CAP reply within " + std::to_string(timeout_ms) + " ms");
      return false;
    case Poll::kFailed: return false;
  }
  return false;
}

}  // namespace cobotta_driver
