#include "fake_cobotta.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "cobotta_driver/bcap.hpp"

namespace cobotta_driver
{

namespace
{
constexpr std::int32_t kEFail = static_cast<std::int32_t>(0x80004005);
constexpr std::int64_t kCycleNs = 8000000;

std::int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

FakeCobotta::FakeCobotta(int port)
{
  listen_fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  if (listen_fd_ < 0) {throw std::runtime_error("fake COBOTTA: no socket");}
  int one = 1;
  ::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  a.sin_port = htons(static_cast<std::uint16_t>(port));
  socklen_t len = sizeof(a);
  if (::bind(listen_fd_, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0 ||
    ::listen(listen_fd_, 4) != 0 ||
    ::getsockname(listen_fd_, reinterpret_cast<sockaddr *>(&a), &len) != 0)
  {
    // Something else holds the port: the fake does not start, so nothing is pointed at it.
    ::close(listen_fd_);
    throw std::runtime_error("fake COBOTTA: cannot listen on 127.0.0.1:" + std::to_string(port));
  }
  port_ = ntohs(a.sin_port);
  thread_ = std::thread([this] {serve();});
}

FakeCobotta::~FakeCobotta()
{
  running_ = false;
  ::shutdown(listen_fd_, SHUT_RDWR);
  ::close(listen_fd_);
  if (thread_.joinable()) {thread_.join();}
}

std::size_t FakeCobotta::count(const std::string & command) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::size_t n = 0;
  for (const auto & c : commands_) {n += c == command;}
  return n;
}

std::vector<std::string> FakeCobotta::commands() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return commands_;
}

void FakeCobotta::forget_commands()
{
  std::lock_guard<std::mutex> lock(mutex_);
  commands_.clear();
}

std::array<double, 8> FakeCobotta::joints_deg() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return joints_deg_;
}

void FakeCobotta::set_joints_deg(const std::array<double, 8> & j)
{
  std::lock_guard<std::mutex> lock(mutex_);
  joints_deg_ = j;
}

void FakeCobotta::serve()
{
  while (running_) {
    pollfd p{listen_fd_, POLLIN, 0};
    if (::poll(&p, 1, 100) <= 0) {continue;}
    const int fd = ::accept4(listen_fd_, nullptr, nullptr, SOCK_CLOEXEC);
    if (fd < 0) {continue;}
    int one = 1;
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    session(fd);
    ::close(fd);
    slave_ = false;
  }
}

void FakeCobotta::session(int fd)
{
  std::string pending;
  while (running_) {
    pollfd p{fd, POLLIN, 0};
    const int rc = ::poll(&p, 1, 100);
    if (rc == 0) {continue;}
    if (rc < 0) {return;}
    char buffer[4096];
    const ssize_t n = ::recv(fd, buffer, sizeof(buffer), 0);
    if (n <= 0) {return;}
    pending.append(buffer, static_cast<std::size_t>(n));
    while (true) {
      std::optional<std::uint32_t> length;
      try {
        length = bcap::frame_length(pending);
      } catch (const bcap::Malformed &) {
        return;
      }
      if (!length || pending.size() < *length) {break;}
      const std::string frame = pending.substr(0, *length);
      pending.erase(0, *length);
      bool close = false;
      const std::string reply = answer(frame, &close);
      if (close) {return;}
      if (swallow_replies) {continue;}
      if (reply_delay_ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(reply_delay_ms.load()));
      }
      if (!reply.empty()) {::send(fd, reply.data(), reply.size(), MSG_NOSIGNAL);}
    }
  }
}

std::string FakeCobotta::answer(const std::string & frame, bool * close)
{
  bcap::Reply request;
  try {
    request = bcap::decode_request(frame);
  } catch (const bcap::Malformed &) {
    *close = true;
    return "";
  }
  const std::uint16_t serial = request.serial;
  const std::int32_t func = request.hresult;
  auto ok = [&](std::vector<bcap::Value> v = {}) {return bcap::encode_reply(serial, 0, v);};
  auto fail = [&]() {return bcap::encode_reply(serial, kEFail, {});};
  auto command_of = [&]() -> std::string {
      if (request.values.size() >= 2 && request.values[1].vt == bcap::kBstr &&
        !request.values[1].strings.empty())
      {
        return request.values[1].strings[0];
      }
      return "";
    };
  switch (func) {
    case bcap::kServiceStart:
    case bcap::kServiceStop:
    case bcap::kControllerDisconnect:
    case bcap::kRobotRelease:
      return ok();
    case bcap::kControllerConnect: return ok({bcap::ui4(1)});
    case bcap::kControllerGetRobot: return ok({bcap::ui4(2)});
    case bcap::kControllerExecute: {
        const std::string c = command_of();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          commands_.push_back(c);
        }
        if (c == "SysState") {
          std::lock_guard<std::mutex> lock(mutex_);
          joints_deg_[0] += move_on_sys_state_deg;
          return ok({bcap::i4(motors_on ? 0x4 : 0x0)});
        }
        if (c == "GetCurErrorCount") {
          bcap::Value n = bcap::i4(errors);
          if (bool_error_count) {n.vt = bcap::kBool; n.numbers = {0.0};}
          return ok({n});
        }
        return fail();
      }
    case bcap::kRobotExecute: {
        const std::string c = command_of();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          commands_.push_back(c);
        }
        if (c == "GetRobotTypeName") {return ok({bcap::bstr(robot_type_name)});}
        if (c == "TakeArm") {
          if (swallow_take_arm) {return "";}
          return refuse_take_arm ? fail() : ok();
        }
        if (c == "GiveArm") {return fail_give_arm ? fail() : ok();}
        if (c == "slvRecvFormat" && fail_recv_format) {return fail();}
        if (c == "slvSendFormat" || c == "slvRecvFormat") {return ok();}
        if (c == "CurJnt") {
          auto j = joints_deg();
          std::vector<double> v(j.begin(), j.end());
          if (nan_in_cur_jnt) {v[2] = std::numeric_limits<double>::quiet_NaN();}
          bcap::Value answer = bcap::r8_array(v);
          if (bool_cur_jnt) {
            answer.vt = bcap::kBool;
            for (double & x : answer.numbers) {x = 1.0;}
          }
          return ok({answer});
        }
        if (c == "slvChangeMode") {
          auto mode = request.values.size() >= 3 ? bcap::numbers_of(request.values[2]) : std::nullopt;
          if (!mode || mode->size() != 1) {return fail();}
          if ((*mode)[0] == 0) {
            if (fail_leave) {return fail();}
            slave_ = false;
            return swallow_leave ? "" : ok();
          }
          if (!motors_on || errors > 0) {return fail();}
          slave_ = true;
          next_tick_ns_ = now_ns();
          return ok();
        }
        if (c == "slvMove") {
          if (close_on_slv_move) {
            *close = true;
            return "";
          }
          if (!slave_ || fail_slv_move) {return fail();}
          auto target = request.values.size() >= 3 ? bcap::numbers_of(request.values[2]) :
            std::nullopt;
          if (!target || target->size() != 8) {return fail();}
          // Synchronous: answered at the next tick of the controller's 8 ms clock.
          next_tick_ns_ += kCycleNs;
          const std::int64_t wait = next_tick_ns_ - now_ns();
          if (wait > 0) {std::this_thread::sleep_for(std::chrono::nanoseconds(wait));} else {
            next_tick_ns_ = now_ns();
          }
          std::lock_guard<std::mutex> lock(mutex_);
          for (std::size_t i = 0; i < 8; ++i) {
            joints_deg_[i] = (*target)[i];
          }
          return ok({bcap::r8_array(std::vector<double>(joints_deg_.begin(), joints_deg_.end()))});
        }
        return fail();
      }
    default:
      return fail();
  }
}

}  // namespace cobotta_driver
