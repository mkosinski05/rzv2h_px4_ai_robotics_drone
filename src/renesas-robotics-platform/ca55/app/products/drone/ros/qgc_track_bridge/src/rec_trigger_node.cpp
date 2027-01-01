// rec_trigger_node — arm-gated recording trigger for CustomXRCEAgent.
//
// Subscribes to /fmu/out/vehicle_status and forwards arming-state edges to
// the agent's MP4 recording branch via a 4-byte localhost UDP packet:
//   bytes[0..2] = b"REC"
//   bytes[3]    = 1 if armed else 0
// The agent listens on 127.0.0.1:50030 and toggles its splitmuxsink valve.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

namespace qgc_track_bridge {

class RecTriggerNode : public rclcpp::Node {
public:
  RecTriggerNode() : Node("rec_trigger") {
    declare_parameter<std::string>("host", "127.0.0.1");
    declare_parameter<int>("port", 50030);
    host_ = get_parameter("host").as_string();
    port_ = static_cast<uint16_t>(get_parameter("port").as_int());

    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "rec_trigger socket creation failed");
    } else {
      addr_.sin_family = AF_INET;
      addr_.sin_port   = htons(port_);
      ::inet_pton(AF_INET, host_.c_str(), &addr_.sin_addr);
    }

    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.best_effort().durability_volatile();
    sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status", qos,
        std::bind(&RecTriggerNode::on_status, this, std::placeholders::_1));

    // 1 Hz heartbeat: idempotent on agent side, lets a UDP drop or agent
    // restart recover within one beat.
    heartbeat_ = create_wall_timer(std::chrono::seconds(1),
                                   std::bind(&RecTriggerNode::tick, this));

    RCLCPP_INFO(get_logger(),
        "rec_trigger started: vehicle_status -> udp %s:%u (heartbeat 1.0 Hz)",
        host_.c_str(), port_);
  }

  ~RecTriggerNode() override {
    if (fd_ >= 0) ::close(fd_);
  }

private:
  void send(bool armed) {
    if (fd_ < 0) return;
    uint8_t pkt[4] = {'R', 'E', 'C', static_cast<uint8_t>(armed ? 1 : 0)};
    const ssize_t r = ::sendto(fd_, pkt, sizeof(pkt), 0,
                               reinterpret_cast<const sockaddr*>(&addr_),
                               sizeof(addr_));
    if (r < 0) {
      RCLCPP_WARN(get_logger(), "rec_trigger send failed: %s", std::strerror(errno));
    }
  }

  void on_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
    const bool armed =
        (msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED);
    if (last_sent_.has_value() && armed == armed_) return;
    armed_     = armed;
    last_sent_ = armed;
    send(armed);
    RCLCPP_INFO(get_logger(),
        "arm=%d -> recording %s (udp %s:%u)",
        armed ? 1 : 0, armed ? "ENABLED" : "DISABLED",
        host_.c_str(), port_);
  }

  void tick() {
    if (!last_sent_.has_value()) return;
    send(armed_);
  }

  std::string host_;
  uint16_t port_;
  int fd_{-1};
  sockaddr_in addr_{};
  bool armed_{false};
  std::optional<bool> last_sent_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr heartbeat_;
};

}  // namespace qgc_track_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<qgc_track_bridge::RecTriggerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
