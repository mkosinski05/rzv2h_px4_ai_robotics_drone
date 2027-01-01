// hand_bridge_node — UDP hand landmarks (port 50011) → /perception/hand_landmarks.
//
// Protocol v2h (binary, little-endian):
//   header   : magic(4 = 0x48414E44 'HAND') frame_w(4) frame_h(4)
//              capture_ts_us(8 uint64, CLOCK_REALTIME us)
//   num_hands: 1 byte
//   per-hand : crop_x(4) crop_y(4) crop_size(4) lm[21][3] (252B) = 264 bytes
//
// Landmark lm[i].x/y are crop-normalized in [0,1]; this node maps to pixel
// coordinates: cam_x = crop_x + lm.x * crop_size, similarly cam_y.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rzv2h_human_pose_msgs/msg/hand_keypoints2_d.hpp>
#include <rzv2h_human_pose_msgs/msg/keypoint2_d.hpp>

#include "gesture_bridge/udp_socket.hpp"

namespace gesture_bridge {

namespace {
constexpr uint32_t kHandMagic   = 0x48414E44u;
constexpr uint16_t kDefaultPort = 50011;
constexpr size_t   kHdrSize     = 20;   // magic+fw+fh+ts_us
constexpr size_t   kHandSize    = 264;  // 3i + 63f
constexpr size_t   kMaxHands    = 2;
constexpr double   kLatencyWarnMs = 200.0;

template <typename T>
T read_le(const uint8_t* p) {
  T v;
  std::memcpy(&v, p, sizeof(T));
  return v;
}
}  // namespace

class HandBridgeNode : public rclcpp::Node {
public:
  HandBridgeNode() : Node("hand_bridge") {
    declare_parameter<std::string>("topic_out", "/perception/hand_landmarks");
    declare_parameter<int>("udp_port", kDefaultPort);
    declare_parameter<std::string>("bind_address", "127.0.0.1");
    // Drop a hand UDP frame whose capture→receipt age exceeds this (or is negative = clock
    // skew) — fail-closed against a stalled inference republishing an old frame.
    declare_parameter<double>("max_age_ms", 300.0);

    const std::string topic = get_parameter("topic_out").as_string();
    const int port          = get_parameter("udp_port").as_int();
    const std::string bind  = get_parameter("bind_address").as_string();

    rclcpp::QoS qos(rclcpp::KeepLast(5));
    qos.best_effort().durability_volatile();
    pub_ = create_publisher<rzv2h_human_pose_msgs::msg::HandKeypoints2D>(topic, qos);

    sock_ = std::make_unique<UdpSocket>(
        bind, static_cast<uint16_t>(port),
        std::chrono::milliseconds(1000));

    running_ = true;
    thread_  = std::thread(&HandBridgeNode::recv_loop, this);

    RCLCPP_INFO(get_logger(),
                "HandBridge listening on %s:%d -> %s",
                bind.c_str(), port, topic.c_str());
  }

  ~HandBridgeNode() override {
    // Order matters: signal stop, let the recv timeout (<=1 s) expire,
    // join the thread, THEN drop the socket. Closing fd_ from a
    // different thread while recv() is blocked on it would race with
    // the rx loop and leave fd_=-1 visible mid-call.
    running_ = false;
    if (thread_.joinable()) thread_.join();
    sock_.reset();
  }

private:
  void recv_loop() {
    const double max_age_ms = get_parameter("max_age_ms").as_double();
    std::vector<uint8_t> buf(kHdrSize + 1 + kMaxHands * kHandSize);

    while (running_.load(std::memory_order_relaxed)) {
      const ssize_t n = sock_->recv(buf.data(), buf.size());
      if (n < 0 || static_cast<size_t>(n) < kHdrSize + 1) continue;

      const uint32_t magic     = read_le<uint32_t>(buf.data() + 0);
      const int32_t  frame_w   = read_le<int32_t >(buf.data() + 4);
      const int32_t  frame_h   = read_le<int32_t >(buf.data() + 8);
      const uint64_t cap_ts_us = read_le<uint64_t>(buf.data() + 12);
      (void)frame_w;  // frame_w/h kept in the protocol for symmetry with pose;
      (void)frame_h;  // hand landmarks are emitted in pixel space directly.
      if (magic != kHandMagic) continue;

      const auto recv_ts_us = std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
      const double latency_ms = (static_cast<double>(recv_ts_us) - cap_ts_us) / 1000.0;
      // Fail-closed: drop stale (or clock-skew negative) frames so a stalled inference can't
      // feed old hand landmarks downstream as if fresh.
      if (!(latency_ms >= 0.0 && latency_ms <= max_age_ms)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "Dropping hand frame: age %.1f ms outside [0, %.0f]",
                             latency_ms, max_age_ms);
        continue;
      }
      if (latency_ms > kLatencyWarnMs) {
        RCLCPP_WARN(get_logger(), "Hand UDP latency %.1f ms (>%.0f ms)",
                    latency_ms, kLatencyWarnMs);
      }

      const uint8_t num_hands = buf[kHdrSize];
      if (num_hands == 0) continue;
      const size_t payload_end = kHdrSize + 1 + static_cast<size_t>(num_hands) * kHandSize;
      if (static_cast<size_t>(n) < payload_end) continue;

      size_t off = kHdrSize + 1;
      for (uint8_t h = 0; h < num_hands; ++h) {
        const int32_t crop_x  = read_le<int32_t>(buf.data() + off + 0);
        const int32_t crop_y  = read_le<int32_t>(buf.data() + off + 4);
        const int32_t crop_sz = read_le<int32_t>(buf.data() + off + 8);
        const uint8_t* lm_p   = buf.data() + off + 12;
        off += kHandSize;

        rzv2h_human_pose_msgs::msg::HandKeypoints2D msg;
        msg.header.stamp    = now();
        msg.header.frame_id = "camera";
        msg.track_id        = 0;
        msg.handedness      = rzv2h_human_pose_msgs::msg::HandKeypoints2D::HAND_UNKNOWN;
        msg.confidence      = 1.0f;

        // HandKeypoints2D.keypoints is variable-length (capability ABI) — declare layout + size it.
        msg.keypoint_format = rzv2h_human_pose_msgs::msg::HandKeypoints2D::KEYPOINT_FORMAT_MEDIAPIPE_21;
        msg.keypoints.resize(21);
        for (int k = 0; k < 21; ++k) {
          const float lx = read_le<float>(lm_p + (k * 3 + 0) * 4);
          const float ly = read_le<float>(lm_p + (k * 3 + 1) * 4);
          // lz available at offset +2 but classifier only uses x/y today.
          msg.keypoints[k].x          = static_cast<float>(crop_x) + lx * crop_sz;
          msg.keypoints[k].y          = static_cast<float>(crop_y) + ly * crop_sz;
          msg.keypoints[k].confidence = 1.0f;
        }

        pub_->publish(msg);
      }
    }
  }

  rclcpp::Publisher<rzv2h_human_pose_msgs::msg::HandKeypoints2D>::SharedPtr pub_;
  std::unique_ptr<UdpSocket> sock_;
  std::atomic<bool> running_{false};
  std::thread thread_;
};

}  // namespace gesture_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<gesture_bridge::HandBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
