#include "cobotta_driver/tcp_socket.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstring>

namespace cobotta_driver
{

TcpSocket::~TcpSocket() {close();}

void TcpSocket::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool TcpSocket::connect(
  const std::string & host, std::uint16_t port, int timeout_ms, std::string * why)
{
  close();
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  if (::inet_pton(AF_INET, host.c_str(), &address.sin_addr) != 1) {
    if (why) {*why = "\"" + host + "\" is not an IPv4 address";}
    return false;
  }
  fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (fd_ < 0) {
    if (why) {*why = std::string("socket: ") + std::strerror(errno);}
    return false;
  }
  int one = 1;
  ::setsockopt(fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  int rc = ::connect(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address));
  if (rc != 0 && errno != EINPROGRESS) {
    if (why) {*why = std::string("connect: ") + std::strerror(errno);}
    close();
    return false;
  }
  if (rc != 0) {
    pollfd p{fd_, POLLOUT, 0};
    rc = ::poll(&p, 1, timeout_ms);
    if (rc <= 0) {
      if (why) {*why = "no connection within " + std::to_string(timeout_ms) + " ms";}
      close();
      return false;
    }
    int error = 0;
    socklen_t length = sizeof(error);
    ::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &length);
    if (error != 0) {
      if (why) {*why = std::string("connect: ") + std::strerror(error);}
      close();
      return false;
    }
  }
  return true;
}

TcpSocket::Io TcpSocket::send_all(const std::string & data, int timeout_ms)
{
  if (fd_ < 0) {return Io::kFailed;}
  // ONE deadline for the whole sentence: a peer that takes it a few bytes at a time must not
  // get a fresh timeout for each (Codex, on #3).
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  std::size_t sent = 0;
  while (sent < data.size()) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {return Io::kTimedOut;}
    // Rounded up: what is left of the last millisecond is still waited for.
    const auto left = std::chrono::ceil<std::chrono::milliseconds>(deadline - now).count();
    pollfd p{fd_, POLLOUT, 0};
    int rc = ::poll(&p, 1, static_cast<int>(left));
    if (rc == 0) {return Io::kTimedOut;}
    if (rc < 0) {
      if (errno == EINTR) {continue;}
      return Io::kFailed;
    }
    ssize_t n = ::send(fd_, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) {continue;}
      return errno == EPIPE || errno == ECONNRESET ? Io::kClosed : Io::kFailed;
    }
    sent += static_cast<std::size_t>(n);
  }
  return Io::kOk;
}

TcpSocket::Io TcpSocket::receive(
  std::uint8_t * buffer, std::size_t capacity, std::size_t * received, int timeout_ms)
{
  *received = 0;
  if (fd_ < 0) {return Io::kFailed;}
  while (true) {
    pollfd p{fd_, POLLIN, 0};
    int rc = ::poll(&p, 1, timeout_ms);
    if (rc == 0) {return Io::kTimedOut;}
    // Interrupted: handed back as a timeout, so the caller waits only for what is left of its
    // deadline rather than the whole timeout again.
    if (rc < 0) {return errno == EINTR ? Io::kTimedOut : Io::kFailed;}
    ssize_t n = ::recv(fd_, buffer, capacity, 0);
    if (n == 0) {return Io::kClosed;}
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) {return Io::kTimedOut;}
      return errno == ECONNRESET ? Io::kClosed : Io::kFailed;
    }
    *received = static_cast<std::size_t>(n);
    return Io::kOk;
  }
}

}  // namespace cobotta_driver
