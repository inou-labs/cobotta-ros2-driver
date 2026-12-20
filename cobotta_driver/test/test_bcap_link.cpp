// BcapLink against a scripted server on 127.0.0.1: replies are matched to their call by serial,
// may arrive in pieces, and "still executing" replies are passed over.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "cobotta_driver/bcap.hpp"
#include "cobotta_driver/bcap_link.hpp"

using namespace cobotta_driver;
using namespace std::chrono_literals;

namespace
{
std::string bytes_of_hex(const std::string & text)
{
  std::string out;
  for (std::size_t i = 0; i + 1 < text.size(); i += 2) {
    out.push_back(static_cast<char>(std::stoi(text.substr(i, 2), nullptr, 16)));
  }
  return out;
}

// Accepts one connection, reads one request, then writes `pieces` with a pause between them.
class ScriptedServer
{
public:
  explicit ScriptedServer(std::vector<std::string> pieces)
  {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t len = sizeof(a);
    EXPECT_EQ(::bind(fd_, reinterpret_cast<sockaddr *>(&a), sizeof(a)), 0);
    EXPECT_EQ(::listen(fd_, 1), 0);
    ::getsockname(fd_, reinterpret_cast<sockaddr *>(&a), &len);
    port_ = ntohs(a.sin_port);
    thread_ = std::thread([this, pieces] {
        const int c = ::accept(fd_, nullptr, nullptr);
        char buffer[4096];
        (void)::recv(c, buffer, sizeof(buffer), 0);
        for (const auto & piece : pieces) {
          (void)::send(c, piece.data(), piece.size(), MSG_NOSIGNAL);
          std::this_thread::sleep_for(5ms);
        }
        std::this_thread::sleep_for(200ms);
        ::close(c);
      });
  }
  ~ScriptedServer()
  {
    thread_.join();
    ::close(fd_);
  }
  std::uint16_t port() const {return port_;}

private:
  int fd_ = -1;
  std::uint16_t port_ = 0;
  std::thread thread_;
};

// What poll() makes of the server's answer to the first call (serial 1).
BcapLink::Poll first_call(const std::vector<std::string> & pieces, bcap::Reply * reply)
{
  ScriptedServer server(pieces);
  BcapLink link;
  std::string why;
  EXPECT_TRUE(link.connect("127.0.0.1", server.port(), 1000, &why)) << why;
  EXPECT_TRUE(link.send(bcap::kRobotExecute, {bcap::ui4(1), bcap::bstr("CurJnt"), bcap::empty()},
    100, &why)) << why;
  return link.poll(std::chrono::steady_clock::now() + 150ms, reply, &why);
}

// A reply to serial 7, written by hand from the b-CAP layout (a request's, with the HRESULT where
// the function id is), carrying DENSO's own encoding of the doubles
// [10.5, -20.25, 0, 90, 0.5, -0.125] (the argument of the robot_move vector in test_bcap.cpp).
const char * kReplySerial7 =
  "014a000000" "0700" "0000" "00000000" "0100"
  "36000000" "0520" "06000000"
  "0000000000002540" "00000000004034c0" "0000000000000000"
  "0000000000805640" "000000000000e03f" "000000000000c0bf"
  "04";

std::string with_serial(std::string frame, std::uint16_t serial)
{
  frame[5] = static_cast<char>(serial & 0xff);
  frame[6] = static_cast<char>(serial >> 8);
  return frame;
}
}  // namespace

TEST(BcapReplyBytes, DecodesAHandWrittenReply)
{
  auto r = bcap::decode_reply(bytes_of_hex(kReplySerial7));
  EXPECT_EQ(r.serial, 7);
  EXPECT_EQ(r.hresult, 0);
  ASSERT_EQ(r.values.size(), 1u);
  EXPECT_TRUE(r.values[0].array);
  EXPECT_EQ(r.values[0].vt, bcap::kR8);
  EXPECT_EQ(r.values[0].numbers, (std::vector<double>{10.5, -20.25, 0.0, 90.0, 0.5, -0.125}));
}

TEST(BcapLinkReplies, TakesItsOwnReplyEvenInPieces)
{
  const std::string reply = with_serial(bytes_of_hex(kReplySerial7), 1);
  bcap::Reply r;
  ASSERT_EQ(first_call({reply.substr(0, 3), reply.substr(3, 20), reply.substr(23)}, &r),
    BcapLink::Poll::kReply);
  EXPECT_EQ(r.serial, 1);
  EXPECT_EQ(r.values.at(0).numbers.size(), 6u);
}

TEST(BcapLinkReplies, RefusesAReplyToAnotherCall)
{
  bcap::Reply r;
  EXPECT_EQ(first_call({bytes_of_hex(kReplySerial7)}, &r), BcapLink::Poll::kFailed);
}

TEST(BcapLinkReplies, PassesOverStillExecuting)
{
  const std::string executing = bcap::encode_reply(1, bcap::kExecuting, {});
  const std::string reply = with_serial(bytes_of_hex(kReplySerial7), 1);
  bcap::Reply r;
  ASSERT_EQ(first_call({executing, reply}, &r), BcapLink::Poll::kReply);
  EXPECT_EQ(r.hresult, 0);
  EXPECT_EQ(r.values.at(0).numbers.size(), 6u);
}
