#include <thread>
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
// Set by answer() when the command it carried out is one whose reply is lost (per session thread).
thread_local bool drop_reply = false;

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
  for (auto & s : sessions_) {
    if (s.joinable()) {s.join();}
  }
}

void FakeCobotta::advance_hand(std::int64_t t)
{
  if (hand_speed_mm_s_ <= 0.0) {return;}
  const double travelled = hand_speed_mm_s_ * static_cast<double>(t - hand_started_ns_) * 1e-9;
  const double span = hand_to_mm_ - hand_from_mm_;
  if (travelled >= std::fabs(span)) {
    hand_width_mm_ = hand_to_mm_;
    hand_speed_mm_s_ = 0.0;
  } else {
    hand_width_mm_ = hand_from_mm_ + std::copysign(travelled, span);
  }
}

double FakeCobotta::hand_width_mm() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const_cast<FakeCobotta *>(this)->advance_hand(now_ns());
  return hand_width_mm_;
}

void FakeCobotta::set_hand_width_mm(double w)
{
  std::lock_guard<std::mutex> lock(mutex_);
  hand_width_mm_ = hand_from_mm_ = hand_to_mm_ = w;
  hand_speed_mm_s_ = 0.0;
}

bool FakeCobotta::hand_moving() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  const_cast<FakeCobotta *>(this)->advance_hand(now_ns());
  return hand_speed_mm_s_ > 0.0;
}

void FakeCobotta::move_hand_externally(double to_mm, double speed_mm_s)
{
  std::lock_guard<std::mutex> lock(mutex_);
  advance_hand(now_ns());
  hand_from_mm_ = hand_width_mm_;
  hand_to_mm_ = to_mm;
  hand_speed_mm_s_ = speed_mm_s;
  hand_started_ns_ = now_ns();
}

void FakeCobotta::jump_hand_keeping_target(double w)
{
  std::lock_guard<std::mutex> lock(mutex_);
  advance_hand(now_ns());
  const bool moving = hand_speed_mm_s_ > 0.0;
  hand_width_mm_ = hand_from_mm_ = w;
  if (moving) {hand_started_ns_ = now_ns();} else {hand_to_mm_ = w;}
}

void FakeCobotta::swallow(const std::string & command)
{
  std::lock_guard<std::mutex> lock(mutex_);
  swallow_command_ = command;
}

bcap::Value FakeCobotta::last_args(const std::string & command) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = last_args_.find(command);
  return it == last_args_.end() ? bcap::Value{} : it->second;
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
    sessions_.emplace_back([this, fd] {
        session(fd);
        ::close(fd);
      });
  }
}

void FakeCobotta::session(int fd)
{
  bool entered_slave = false;
  struct Leave
  {
    FakeCobotta * self; bool * entered;
    int fd;
    ~Leave()
    {
      if (*entered) {self->slave_ = false;}
      std::lock_guard<std::mutex> lock(self->mutex_);
      if (self->arm_holder_ == fd) {self->arm_holder_ = -1;}  // a closed connection lets go
    }
  } leave{this, &entered_slave, fd};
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
      drop_reply = false;
      const std::string reply = answer(frame, &close, &entered_slave, fd);
      if (close) {return;}
      if (swallow_replies || drop_reply) {continue;}
      if (reply_delay_ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(reply_delay_ms.load()));
      }
      if (!reply.empty()) {::send(fd, reply.data(), reply.size(), MSG_NOSIGNAL);}
    }
  }
}

bool FakeCobotta::io(int number) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = io_.find(number);
  return it != io_.end() && it->second;
}

void FakeCobotta::set_io(int number, bool value)
{
  std::lock_guard<std::mutex> lock(mutex_);
  io_[number] = value;
}

std::size_t FakeCobotta::io_writes() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return io_writes_;
}

bool FakeCobotta::arm_held_by_someone() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return arm_holder_ >= 0;
}

std::string FakeCobotta::answer(
  const std::string & frame, bool * close, bool * entered_slave, int session)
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
          last_args_[c] = request.values.size() >= 3 ? request.values[2] : bcap::Value{};
          // Carried out below as usual; only the reply is lost (as when the link drops after the
          // controller acted).
          drop_reply = !swallow_command_.empty() && c == swallow_command_;
        }
        if (c == "HandStop" && hand_stop_delay_ms > 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(hand_stop_delay_ms.load()));
        }
        if (c == "HandCurPos") {
          std::function<void(int)> hook;
          int n = 0;
          {
            std::lock_guard<std::mutex> lock(hook_mutex_);
            hook = hand_cur_pos_hook_;
            n = ++hand_cur_pos_count_;
          }
          if (hook) {hook(n);}
        }
        if (c.rfind("Hand", 0) == 0) {
          std::lock_guard<std::mutex> lock(mutex_);
          const std::int64_t t = now_ns();
          advance_hand(t);
          const bcap::Value args = request.values.size() >= 3 ? request.values[2] : bcap::Value{};
          if (c == "HandCurPos") {return ok({bcap::r8(hand_width_mm_)});}
          if (c == "HandBusyState") {
            // Ends early, like the real hand: false shortly before the fingers stop.
            bool busy = hand_speed_mm_s_ > 0.0;
            if (busy && hand_busy_ends_early_ms > 0) {
              const double left_s = std::fabs(hand_to_mm_ - hand_width_mm_) / hand_speed_mm_s_;
              busy = left_s * 1000.0 > hand_busy_ends_early_ms;
            }
            return ok({bcap::boolean(busy)});
          }
          if (c == "HandStop") {
            if (refuse_hand_stops > 0) {
              refuse_hand_stops -= 1;
              return fail();
            }
            if (on_hand_stop_taken_refuse_next.exchange(false)) {refuse_hand_stops = 1000000;}
            if (ignore_hand_stop) {return ok();}
            hand_to_mm_ = hand_from_mm_ = hand_width_mm_;
            hand_speed_mm_s_ = 0.0;
            return ok();
          }
          auto start = [&](double to_mm, double speed) {
              const double object = hand_object_mm;
              // Closing onto something: stops at it.
              if (object >= 0.0 && to_mm < object && hand_width_mm_ >= object) {to_mm = object;}
              // Opening onto something (held from inside, say): stops at it too.
              if (object >= 0.0 && to_mm > object && hand_width_mm_ <= object) {to_mm = object;}
              hand_from_mm_ = hand_width_mm_;
              hand_to_mm_ = to_mm;
              hand_speed_mm_s_ = speed;
              hand_started_ns_ = t;
            };
          if (args.vt != bcap::kVariant || !args.array || args.variants.size() != 3) {return fail();}
          const auto & a = args.variants;
          if (c == "HandMoveA") {
            if (refuse_hand || a[0].vt != bcap::kR8 || a[1].vt != bcap::kI4 ||
              a[2].vt != bcap::kBstr || a[1].numbers[0] < 1 || a[1].numbers[0] > 100)
            {
              return fail();
            }
            start(a[0].numbers[0], hand_full_speed_mm_s * a[1].numbers[0] / 100.0);
            return ok();
          }
          if (c == "HandMoveH") {
            if (refuse_hand || a[0].vt != bcap::kI4 || a[1].vt != bcap::kBool ||
              a[2].vt != bcap::kBstr || a[0].numbers[0] < 1)
            {
              return fail();
            }
            start(a[1].numbers[0] != 0.0 ? 0.0 : 29.91, hand_grip_speed_mm_s);
            return ok();
          }
          return fail();
        }
        if (c == "SysState") {
          std::lock_guard<std::mutex> lock(mutex_);
          joints_deg_[0] += move_on_sys_state_deg;
          return ok({bcap::i4(motors_on ? 0x4 : 0x0)});
        }
        if (c == "GetCurErrorInfo") {
          return ok({bcap::variant_array({bcap::i4(error_code), bcap::bstr("fake error")})});
        }
        if (c == "GetErrorDescription") {return ok({bcap::bstr("a fake error's text")});}
        if (c == "ManualResetPreparation") {return ok();}
        if (c == "ClearError") {
          if (power_reply_delay_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(power_reply_delay_ms.load()));
          }
          if (refuse_clear_error) {return fail();}
          if (!ignore_clear_error) {errors = 0;}
          return ok();
        }
        if (c == "GetCurErrorCount") {
          bcap::Value n = bcap::i4(errors);
          if (bool_error_count) {n.vt = bcap::kBool; n.numbers = {0.0};}
          return ok({n});
        }
        return fail();
      }
    case bcap::kControllerGetVariable: {
        const std::string name = command_of();
        ++io_variables_asked;
        if (refuse_io || name.rfind("IO", 0) != 0 || name.size() < 3) {return fail();}
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint32_t h = next_variable_++;
        variables_[h] = std::stoi(name.substr(2));
        return ok({bcap::ui4(h)});
      }
    case bcap::kVariableGetValue:
    case bcap::kVariablePutValue:
    case bcap::kVariableRelease: {
        if (request.values.empty()) {return fail();}
        const auto h = static_cast<std::uint32_t>(request.values[0].numbers.at(0));
        std::lock_guard<std::mutex> lock(mutex_);
        auto it = variables_.find(h);
        if (it == variables_.end()) {return fail();}
        if (func == bcap::kVariableRelease) {
          variables_.erase(it);
          return ok();
        }
        if (func == bcap::kVariableGetValue) {
          if (refuse_io_reads || (refuse_io_read_after_write && io_writes_ > 0)) {return fail();}
          return ok({bcap::boolean(io_[it->second])});
        }
        if (request.values.size() < 2 || request.values[1].vt != bcap::kBool) {return fail();}
        ++io_writes_;
        if (!ignore_io_write) {io_[it->second] = request.values[1].numbers.at(0) != 0.0;}
        drop_reply = swallow_io_write;
        return ok();
      }
    case bcap::kRobotExecute: {
        const std::string c = command_of();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          commands_.push_back(c);
        }
        if (c == "GetRobotTypeName") {return ok({bcap::bstr(robot_type_name)});}
        {
          std::lock_guard<std::mutex> lock(mutex_);
          drop_reply = !swallow_command_.empty() && c == swallow_command_;
        }
        if (c == "TakeArm") {
          if (swallow_take_arm) {return "";}
          if (refuse_take_arm) {return fail();}
          std::lock_guard<std::mutex> lock(mutex_);
          if (arm_holder_ >= 0 && arm_holder_ != session) {return fail();}  // another holds it
          arm_holder_ = session;
          return ok();
        }
        if (c == "GiveArm") {
          if (fail_give_arm) {return fail();}
          std::lock_guard<std::mutex> lock(mutex_);
          if (arm_holder_ == session) {arm_holder_ = -1;}
          return ok();
        }
        if (c == "ManualResetPreparation") {return ok();}
        if (c == "MotionPreparation" || c == "Motor") {
          if (power_reply_delay_ms > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(power_reply_delay_ms.load()));
          }
        }
        if (c == "MotionPreparation") {
          if (refuse_motion_preparation) {return fail();}
          std::lock_guard<std::mutex> lock(mutex_);
          joints_deg_[0] += move_on_motion_preparation_deg;
          return ok();
        }
        if (c == "Motor") {
          auto a = request.values.size() >= 3 ? bcap::numbers_of(request.values[2]) : std::nullopt;
          if (!a || a->size() != 2 || refuse_motor) {return fail();}
          {
            std::lock_guard<std::mutex> lock(mutex_);
            if (arm_holder_ != session) {return fail();}  // Motor needs TakeArm
          }
          const bool on = (*a)[0] == 1.0;
          if (on && errors > 0) {return fail();}
          if (!ignore_motor) {motors_on = on;}
          return ok();
        }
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
          *entered_slave = true;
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

void FakeCobotta::on_hand_cur_pos(std::function<void(int)> hook)
{
  std::lock_guard<std::mutex> lock(hook_mutex_);
  hand_cur_pos_hook_ = std::move(hook);
  hand_cur_pos_count_ = 0;
}

}  // namespace cobotta_driver
