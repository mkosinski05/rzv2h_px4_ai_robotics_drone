// RAII wrapper around a non-blocking-ish UDP receive socket. recv_timeout
// is honoured via SO_RCVTIMEO so the receive thread can exit promptly.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

namespace gesture_bridge {

class UdpSocket {
public:
  UdpSocket(const std::string& bind_addr, uint16_t port,
            std::chrono::milliseconds recv_timeout)
      : fd_(-1) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) throw std::runtime_error("socket() failed");

    int one = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    timeval tv;
    tv.tv_sec  = recv_timeout.count() / 1000;
    tv.tv_usec = (recv_timeout.count() % 1000) * 1000;
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    if (::inet_pton(AF_INET, bind_addr.c_str(), &addr.sin_addr) != 1) {
      ::close(fd_);
      throw std::runtime_error("invalid bind address: " + bind_addr);
    }
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      const int err = errno;
      ::close(fd_);
      throw std::runtime_error("bind() failed: " + std::string(std::strerror(err)));
    }
  }

  UdpSocket(const UdpSocket&) = delete;
  UdpSocket& operator=(const UdpSocket&) = delete;

  ~UdpSocket() {
    if (fd_ >= 0) ::close(fd_);
  }

  // Returns number of bytes received, or -1 on timeout/error (caller can
  // treat as "no packet this round" — errno=EAGAIN/EWOULDBLOCK is normal).
  ssize_t recv(void* buf, size_t len) {
    return ::recv(fd_, buf, len, 0);
  }

  void close_now() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

private:
  int fd_;
};

}  // namespace gesture_bridge
