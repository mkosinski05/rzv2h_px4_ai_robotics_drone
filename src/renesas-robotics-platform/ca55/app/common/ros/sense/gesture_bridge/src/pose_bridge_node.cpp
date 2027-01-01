// pose_bridge_node — UDP pose packets (port 50012) → /perception/poses.
//
// Port of the ament_python implementation that shipped through Phase O3d.
// Protocol v3 (binary, little-endian):
//   header  : magic(4 = 0x44455403) frame_w(4) frame_h(4) model_size(4)
//             capture_ts_us(8 uint64, CLOCK_REALTIME us)
//   num     : 1 byte
//   per-det : x1,y1,x2,y2,conf (5×4B float) class_id(4B int32)
//             kps[17][3] (204B float) = 228 bytes total
//
// Only class_id == 0 (person) detections are forwarded. Keypoint coords
// are scaled from model space [0, model_size] to camera pixel space.

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rzv2h_human_pose_msgs/msg/keypoint2_d.hpp>
#include <rzv2h_human_pose_msgs/msg/human_pose2_d.hpp>
#include <rzv2h_human_pose_msgs/msg/human_pose2_d_array.hpp>

#include "gesture_bridge/tracker.hpp"
#include "gesture_bridge/udp_socket.hpp"

namespace gesture_bridge {

namespace {
constexpr uint32_t kPoseMagic   = 0x44455403u;
constexpr uint16_t kDefaultPort = 50012;
constexpr size_t   kHdrSize     = 24;   // magic+fw+fh+model+ts_us
constexpr size_t   kDetSize     = 228;  // 5f+1i+51f
constexpr size_t   kMaxDets     = 20;
constexpr float    kMinConf     = 0.10f;
constexpr double   kLatencyWarnMs = 200.0;

template <typename T>
T read_le(const uint8_t* p) {
  T v;
  std::memcpy(&v, p, sizeof(T));
  return v;
}
}  // namespace

class PoseBridgeNode : public rclcpp::Node {
public:
  PoseBridgeNode() : Node("pose_bridge") {
    declare_parameter<std::string>("topic_out", "/perception/poses");
    declare_parameter<int>("udp_port", kDefaultPort);
    declare_parameter<std::string>("bind_address", "127.0.0.1");
    declare_parameter<double>("track_iou_threshold", 0.3);
    declare_parameter<double>("track_stale_s", 1.0);
    // Drop a pose UDP frame whose capture→receipt age exceeds this (or is negative = clock
    // skew). The agent stamps capture_ts from the actual inference frame, so a stalled
    // inference republishing an old frame is dropped here instead of treated as fresh.
    declare_parameter<double>("max_age_ms", 300.0);

    const std::string topic = get_parameter("topic_out").as_string();
    const int port          = get_parameter("udp_port").as_int();
    const std::string bind  = get_parameter("bind_address").as_string();
    const double iou_min    = get_parameter("track_iou_threshold").as_double();
    const double stale_s    = get_parameter("track_stale_s").as_double();

    tracker_.set_params(iou_min,
                        std::chrono::duration<double>(stale_s));

    rclcpp::QoS qos(rclcpp::KeepLast(5));
    qos.best_effort().durability_volatile();
    pub_ = create_publisher<rzv2h_human_pose_msgs::msg::HumanPose2DArray>(topic, qos);

    sock_ = std::make_unique<UdpSocket>(
        bind, static_cast<uint16_t>(port),
        std::chrono::milliseconds(1000));

    running_ = true;
    thread_  = std::thread(&PoseBridgeNode::recv_loop, this);

    RCLCPP_INFO(get_logger(),
                "PoseBridge (v3/gesture) listening on %s:%d -> %s",
                bind.c_str(), port, topic.c_str());
  }

  ~PoseBridgeNode() override {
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
    std::vector<uint8_t> buf(kHdrSize + 1 + kMaxDets * kDetSize);

    while (running_.load(std::memory_order_relaxed)) {
      const ssize_t n = sock_->recv(buf.data(), buf.size());
      if (n < 0 || static_cast<size_t>(n) < kHdrSize + 1) continue;

      const uint32_t magic      = read_le<uint32_t>(buf.data() + 0);
      const int32_t  frame_w    = read_le<int32_t >(buf.data() + 4);
      const int32_t  frame_h    = read_le<int32_t >(buf.data() + 8);
      const uint32_t model_szu  = read_le<uint32_t>(buf.data() + 12);
      const uint64_t cap_ts_us  = read_le<uint64_t>(buf.data() + 16);
      if (magic != kPoseMagic) continue;
      // model_size is logically a small positive int (typically 224/640).
      // Treat any value outside (0, kModelSizeMax] as a malformed packet
      // and fall back to the 640 default rather than casting a high-bit
      // wire value into a negative int32 (which would invert the scale).
      constexpr uint32_t kModelSizeMax = 8192;
      const uint32_t model_size =
          (model_szu > 0 && model_szu <= kModelSizeMax) ? model_szu : 640u;

      const auto recv_ts_us = std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
      const double latency_ms = (static_cast<double>(recv_ts_us) - cap_ts_us) / 1000.0;
      // Fail-closed: drop stale (or clock-skew negative) frames so a stalled inference can't
      // feed old detections downstream as if fresh.
      if (!(latency_ms >= 0.0 && latency_ms <= max_age_ms)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "Dropping pose frame: age %.1f ms outside [0, %.0f]",
                             latency_ms, max_age_ms);
        continue;
      }
      if (latency_ms > kLatencyWarnMs) {
        RCLCPP_WARN(get_logger(), "Pose UDP latency %.1f ms (>%.0f ms)",
                    latency_ms, kLatencyWarnMs);
      }

      const uint8_t num = buf[kHdrSize];
      const size_t payload_end = kHdrSize + 1 + static_cast<size_t>(num) * kDetSize;
      if (static_cast<size_t>(n) < payload_end) continue;

      const double sx = frame_w / static_cast<double>(model_size);
      const double sy = frame_h / static_cast<double>(model_size);

      std::vector<rzv2h_human_pose_msgs::msg::HumanPose2D> candidates;
      std::vector<BBox> bboxes;
      candidates.reserve(num);
      bboxes.reserve(num);

      size_t off = kHdrSize + 1;
      for (uint8_t i = 0; i < num; ++i) {
        const float    x1   = read_le<float >(buf.data() + off + 0);
        const float    y1   = read_le<float >(buf.data() + off + 4);
        const float    x2   = read_le<float >(buf.data() + off + 8);
        const float    y2   = read_le<float >(buf.data() + off + 12);
        const float    conf = read_le<float >(buf.data() + off + 16);
        const int32_t  cid  = read_le<int32_t>(buf.data() + off + 20);
        const uint8_t* kp_p = buf.data() + off + 24;
        off += kDetSize;

        if (cid != 0) continue;
        if (conf < kMinConf) continue;

        rzv2h_human_pose_msgs::msg::HumanPose2D pose;
        const int32_t bx = static_cast<int32_t>(x1 * sx);
        const int32_t by = static_cast<int32_t>(y1 * sy);
        const int32_t bw = static_cast<int32_t>((x2 - x1) * sx);
        const int32_t bh = static_cast<int32_t>((y2 - y1) * sy);
        pose.bbox_x = static_cast<uint32_t>(std::max(0, bx));
        pose.bbox_y = static_cast<uint32_t>(std::max(0, by));
        pose.bbox_w = static_cast<uint32_t>(std::max(0, bw));
        pose.bbox_h = static_cast<uint32_t>(std::max(0, bh));
        pose.confidence = conf;

        // HumanPose2D.keypoints is variable-length (capability ABI) — declare layout + size it.
        pose.keypoint_format = rzv2h_human_pose_msgs::msg::HumanPose2D::KEYPOINT_FORMAT_COCO_17;
        pose.keypoints.resize(17);
        for (int k = 0; k < 17; ++k) {
          const float kx = read_le<float>(kp_p + (k * 3 + 0) * 4);
          const float ky = read_le<float>(kp_p + (k * 3 + 1) * 4);
          const float kv = read_le<float>(kp_p + (k * 3 + 2) * 4);
          pose.keypoints[k].x          = kx * static_cast<float>(sx);
          pose.keypoints[k].y          = ky * static_cast<float>(sy);
          pose.keypoints[k].confidence = kv;
        }

        candidates.push_back(std::move(pose));
        bboxes.push_back({static_cast<int32_t>(pose.bbox_x),
                          static_cast<int32_t>(pose.bbox_y),
                          static_cast<int32_t>(pose.bbox_w),
                          static_cast<int32_t>(pose.bbox_h)});
      }

      if (candidates.empty()) continue;

      const auto ids = tracker_.assign(bboxes);
      rzv2h_human_pose_msgs::msg::HumanPose2DArray msg;
      msg.header.stamp    = now();
      msg.header.frame_id = "camera";
      msg.frame_w = static_cast<uint32_t>(frame_w);
      msg.frame_h = static_cast<uint32_t>(frame_h);
      msg.poses.reserve(candidates.size());
      for (size_t i = 0; i < candidates.size(); ++i) {
        candidates[i].header = msg.header;
        candidates[i].track_id = ids[i];
        msg.poses.push_back(std::move(candidates[i]));
      }
      pub_->publish(std::move(msg));
    }
  }

  rclcpp::Publisher<rzv2h_human_pose_msgs::msg::HumanPose2DArray>::SharedPtr pub_;
  std::unique_ptr<UdpSocket> sock_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  IouTracker tracker_{0.3, std::chrono::duration<double>(1.0)};
};

}  // namespace gesture_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<gesture_bridge::PoseBridgeNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
