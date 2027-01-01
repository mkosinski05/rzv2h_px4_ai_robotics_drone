// MAVLink UDP I/O wrapper — equivalent of pymavlink's
// `mavutil.mavlink_connection('udpin:0.0.0.0:PORT')` server endpoint.
// Auto-learns the GCS address from the first packet so replies route back.
#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

// MAVLink common dialect (vendored under include/mavlink/).
#include "mavlink/common/mavlink.h"

namespace qgc_track_bridge {

class MavlinkIO {
public:
  using MessageCallback = std::function<void(const mavlink_message_t&)>;

  MavlinkIO(uint16_t bind_port, uint8_t sysid, uint8_t compid)
      : sysid_(sysid), compid_(compid) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) throw std::runtime_error("socket() failed");
    int one = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    timeval tv{0, 500'000};  // 500 ms — matches the Python recv timeout
    ::setsockopt(fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(bind_port);
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      const int err = errno;
      ::close(fd_);
      throw std::runtime_error("MAVLink bind() failed: " +
                               std::string(std::strerror(err)));
    }
  }

  ~MavlinkIO() {
    if (fd_ >= 0) ::close(fd_);
  }

  MavlinkIO(const MavlinkIO&) = delete;
  MavlinkIO& operator=(const MavlinkIO&) = delete;

  // Run recv loop until stop() is called. `on_message` runs in this thread.
  void run(const MessageCallback& on_message, std::atomic<bool>& running) {
    uint8_t buf[2048];
    mavlink_message_t msg;
    mavlink_status_t  status;
    sockaddr_in src{};
    socklen_t   sl;

    while (running.load(std::memory_order_relaxed)) {
      sl = sizeof(src);
      const ssize_t n = ::recvfrom(fd_, buf, sizeof(buf), 0,
                                   reinterpret_cast<sockaddr*>(&src), &sl);
      if (n < 0) continue;  // EAGAIN/EINTR/timeout → just loop
      remember_remote(src);
      for (ssize_t i = 0; i < n; ++i) {
        if (mavlink_parse_char(MAVLINK_COMM_0, buf[i], &msg, &status)) {
          on_message(msg);
        }
      }
    }
  }

  // Pack and send. Returns true on successful sendto. Reads remote_ /
  // have_remote_ under remote_mu_ — the rx thread writes them via
  // remember_remote() under the same mutex, so an unlocked read would be
  // a data race (UB) even though the worst observable effect is a stale
  // address. Copy out under the lock and sendto outside it.
  bool send_message(const mavlink_message_t& msg) {
    sockaddr_in remote_copy;
    {
      std::lock_guard<std::mutex> g(remote_mu_);
      if (!have_remote_) return false;
      remote_copy = remote_;
    }
    uint8_t buf[MAVLINK_MAX_PACKET_LEN];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    return ::sendto(fd_, buf, len, 0,
                    reinterpret_cast<const sockaddr*>(&remote_copy),
                    sizeof(remote_copy)) >= 0;
  }

  uint8_t sysid()  const { return sysid_;  }
  uint8_t compid() const { return compid_; }

private:
  void remember_remote(const sockaddr_in& src) {
    std::lock_guard<std::mutex> g(remote_mu_);
    if (!have_remote_ ||
        std::memcmp(&remote_, &src, sizeof(src)) != 0) {
      remote_ = src;
      have_remote_ = true;
    }
  }

  int fd_{-1};
  uint8_t sysid_;
  uint8_t compid_;

  std::mutex remote_mu_;
  sockaddr_in remote_{};
  bool have_remote_{false};
};

}  // namespace qgc_track_bridge
