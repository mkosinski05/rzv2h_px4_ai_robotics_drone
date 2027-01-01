// gesture_classifier — pose-based gesture classifier with debounce, hand
// gating, global/orbit lock gates, and pose-stream staleness watchdog.
//
// Phase 1b unification: C++ port of the prior ament_python implementation.
// Behaviour, parameters, topics, and the UDP broadcast packet format are
// preserved bit-for-bit so downstream consumers (gesture_controller,
// follower_node, qgc_click_lock overlay) see no API change.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <rzv2h_hri_msgs/msg/gesture_observation.hpp>
#include <rzv2h_human_pose_msgs/msg/hand_keypoints2_d.hpp>
#include <rzv2h_human_pose_msgs/msg/human_pose2_d_array.hpp>
#include <std_msgs/msg/u_int32.hpp>

#include "gesture_classifier/gesture_ids.hpp"
#include "gesture_classifier/geometry.hpp"
#include "gesture_classifier/hand_geometry.hpp"
#include "gesture_classifier/rules.hpp"

// Phase 2 SHM fast path (consumed when pose_source:=shm).
#include "rzv2h_shm/pose_shm.hpp"
// IoU tracker reused from the bridge package (header-only).
#include "gesture_bridge/tracker.hpp"

namespace gesture_classifier {

namespace {

using Clock = std::chrono::steady_clock;

struct TrackState {
  uint8_t  gesture{O_NONE};
  uint32_t consecutive{0};
  uint32_t hold_frames{0};
  Clock::time_point last_seen{Clock::now()};
};

// Returns the freshly emitted gesture id if debounce has cleared this tick;
// otherwise std::nullopt. Mirrors the Python TrackState.update.
std::optional<uint8_t> debounce_update(TrackState& s, uint8_t new_g,
                                       uint32_t min_hold) {
  s.last_seen = Clock::now();
  if (new_g == s.gesture) {
    s.consecutive += 1;
  } else {
    s.gesture     = new_g;
    s.consecutive = 1;
    s.hold_frames = 0;
  }
  if (s.consecutive >= min_hold) {
    s.hold_frames += 1;
    return s.gesture;
  }
  return std::nullopt;
}

}  // namespace

class GestureClassifierNode : public rclcpp::Node {
public:
  GestureClassifierNode() : Node("gesture_classifier") {
    declare_runtime_params();
    declare_rule_params();
    reload_params();

    rclcpp::QoS sensor_qos(rclcpp::KeepLast(5));
    sensor_qos.best_effort().durability_volatile();

    rclcpp::QoS cmd_qos(rclcpp::KeepLast(10));
    cmd_qos.reliable().durability_volatile();

    rclcpp::QoS latched_qos(rclcpp::KeepLast(1));
    latched_qos.reliable().transient_local();

    const std::string topic_in   = get_parameter("topic_in").as_string();
    const std::string topic_out  = get_parameter("topic_out").as_string();
    const std::string topic_hand = get_parameter("topic_hand_in").as_string();
    const std::string topic_hand_out = get_parameter("topic_hand_out").as_string();
    const std::string topic_lock = get_parameter("topic_locked_track_id").as_string();
    const std::string pose_src   = get_parameter("pose_source").as_string();
    use_shm_ = (pose_src == "shm");

    pub_ = create_publisher<rzv2h_hri_msgs::msg::GestureObservation>(topic_out, cmd_qos);
    hand_pub_ = create_publisher<rzv2h_human_pose_msgs::msg::HandKeypoints2D>(
        topic_hand_out, sensor_qos);

    if (!use_shm_) {
      sub_pose_ = create_subscription<rzv2h_human_pose_msgs::msg::HumanPose2DArray>(
          topic_in, sensor_qos,
          std::bind(&GestureClassifierNode::on_poses, this, std::placeholders::_1));
      sub_hand_ = create_subscription<rzv2h_human_pose_msgs::msg::HandKeypoints2D>(
          topic_hand, sensor_qos,
          std::bind(&GestureClassifierNode::on_hand, this, std::placeholders::_1));
    } else {
      init_shm();
    }

    sub_locked_ = create_subscription<std_msgs::msg::UInt32>(
        topic_lock, latched_qos,
        std::bind(&GestureClassifierNode::on_locked, this, std::placeholders::_1));

    init_broadcast_socket();

    stale_timer_ = create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&GestureClassifierNode::on_stale_check, this));

    last_pose_ts_ = Clock::now();

    RCLCPP_INFO(get_logger(),
                "gesture_classifier source=%s listening on %s + %s -> publishing on %s",
                pose_src.c_str(), topic_in.c_str(), topic_hand.c_str(),
                topic_out.c_str());
  }

  ~GestureClassifierNode() override {
    if (bcast_fd_ >= 0) ::close(bcast_fd_);
    rzv2h_shm::shm_consumer_close(pose_shm_q_);
    rzv2h_shm::shm_consumer_close(hand_shm_q_);
  }

private:
  // ---- parameter setup ------------------------------------------------

  void declare_runtime_params() {
    declare_parameter<std::string>("topic_in", "/perception/poses");
    declare_parameter<std::string>("topic_out", "/perception/gestures");
    declare_parameter<std::string>("topic_hand_in", "/perception/hand_landmarks");
    declare_parameter<std::string>("topic_hand_out", "/perception/hand_landmarks");
    declare_parameter<std::string>("topic_locked_track_id", "/active_track/locked_track_id");
    // pose_source: "udp" (default) keeps existing bridge→ROS2 path unchanged.
    // "shm" enables Phase 2 fast path: read from POSIX SHM queues, skip the
    // bridge nodes entirely.  Rollback: restart with pose_source:=udp.
    declare_parameter<std::string>("pose_source", "udp");
    declare_parameter<bool>("mirror_x", false);
    declare_parameter<bool>("all_gestures_off", false);
    declare_parameter<int>("min_hold_frames_default", 10);
    declare_parameter<double>("track_stale_s", 1.0);
    declare_parameter<double>("hand_stale_s", 0.5);
    declare_parameter<bool>("require_lock", true);
    declare_parameter<bool>("orbit_require_lock", true);
    declare_parameter<bool>("hand_gate_lock_me", true);
    declare_parameter<bool>("hand_gate_unlock", true);
    declare_parameter<bool>("hand_gate_fail_closed", true);
    declare_parameter<double>("pose_stale_timeout_sec", 3.0);

    // Per-gesture min_hold table (dotted namespace, mirrors Python YAML).
    const int defhold = get_parameter("min_hold_frames_default").as_int();
    for (const auto& [gid, gname] : all_observations()) {
      (void)gid;
      declare_parameter<int>(std::string("min_hold_frames.") + gname, defhold);
    }

    // enabled_gestures: list-of-strings.
    std::vector<std::string> default_enabled;
    default_enabled.reserve(all_observations().size());
    for (const auto& [gid, gname] : all_observations()) {
      (void)gid;
      if (std::string(gname) == "BACKWARD") continue;
      default_enabled.emplace_back(gname);
    }
    declare_parameter<std::vector<std::string>>("enabled_gestures", default_enabled);
  }

  void declare_rule_params() {
    const Params d{};
    declare_parameter<double>("conf_threshold",            d.conf_threshold);
    declare_parameter<double>("hover_arm_extension",       d.hover_arm_extension);
    declare_parameter<double>("hover_y_band",              d.hover_y_band);
    declare_parameter<double>("climb_above_shoulder",      d.climb_above_shoulder);
    declare_parameter<double>("descend_below_hip",         d.descend_below_hip);
    declare_parameter<double>("descend_x_tolerance",       d.descend_x_tolerance);
    declare_parameter<double>("yaw_arm_extension",         d.yaw_arm_extension);
    declare_parameter<double>("yaw_y_band",                d.yaw_y_band);
    declare_parameter<double>("forward_compression_ratio", d.forward_compression_ratio);
    declare_parameter<double>("forward_y_band",            d.forward_y_band);
    declare_parameter<double>("lock_me_head_x_tol",        d.lock_me_head_x_tol);
    declare_parameter<double>("lock_me_head_y_tol",        d.lock_me_head_y_tol);
    declare_parameter<double>("unlock_chest_margin",       d.unlock_chest_margin);
    declare_parameter<double>("land_above_head_margin",    d.land_above_head_margin);
    declare_parameter<double>("rtl_x_tol",                 d.rtl_x_tol);
    declare_parameter<double>("rtl_y_tol",                 d.rtl_y_tol);
    declare_parameter<bool>(  "enable_backward",           d.enable_backward);
    declare_parameter<double>("orbit_elbow_y_band",        d.orbit_elbow_y_band);
    declare_parameter<double>("orbit_upperarm_min_x",      d.orbit_upperarm_min_x);
    declare_parameter<double>("orbit_forearm_min_ratio",   d.orbit_forearm_min_ratio);
    declare_parameter<double>("orbit_axis_dominance",      d.orbit_axis_dominance);
  }

  void reload_params() {
    Params p;
    p.conf_threshold            = get_parameter("conf_threshold").as_double();
    p.hover_arm_extension       = get_parameter("hover_arm_extension").as_double();
    p.hover_y_band              = get_parameter("hover_y_band").as_double();
    p.climb_above_shoulder      = get_parameter("climb_above_shoulder").as_double();
    p.descend_below_hip         = get_parameter("descend_below_hip").as_double();
    p.descend_x_tolerance       = get_parameter("descend_x_tolerance").as_double();
    p.yaw_arm_extension         = get_parameter("yaw_arm_extension").as_double();
    p.yaw_y_band                = get_parameter("yaw_y_band").as_double();
    p.forward_compression_ratio = get_parameter("forward_compression_ratio").as_double();
    p.forward_y_band            = get_parameter("forward_y_band").as_double();
    p.lock_me_head_x_tol        = get_parameter("lock_me_head_x_tol").as_double();
    p.lock_me_head_y_tol        = get_parameter("lock_me_head_y_tol").as_double();
    p.unlock_chest_margin       = get_parameter("unlock_chest_margin").as_double();
    p.land_above_head_margin    = get_parameter("land_above_head_margin").as_double();
    p.rtl_x_tol                 = get_parameter("rtl_x_tol").as_double();
    p.rtl_y_tol                 = get_parameter("rtl_y_tol").as_double();
    p.enable_backward           = get_parameter("enable_backward").as_bool();
    p.orbit_elbow_y_band        = get_parameter("orbit_elbow_y_band").as_double();
    p.orbit_upperarm_min_x      = get_parameter("orbit_upperarm_min_x").as_double();
    p.orbit_forearm_min_ratio   = get_parameter("orbit_forearm_min_ratio").as_double();
    p.orbit_axis_dominance      = get_parameter("orbit_axis_dominance").as_double();
    params_ = p;

    mirror_x_     = get_parameter("mirror_x").as_bool();
    all_off_      = get_parameter("all_gestures_off").as_bool();
    stale_s_      = get_parameter("track_stale_s").as_double();
    hand_stale_s_ = get_parameter("hand_stale_s").as_double();
    hold_default_ = static_cast<uint32_t>(get_parameter("min_hold_frames_default").as_int());

    hold_map_.clear();
    for (const auto& [gid, gname] : all_observations()) {
      const auto v = get_parameter(std::string("min_hold_frames.") + gname).as_int();
      hold_map_[gid] = static_cast<uint32_t>(v);
    }

    const auto names = get_parameter("enabled_gestures").as_string_array();
    enabled_.clear();
    for (const auto& n : names) {
      const uint8_t gid = observation_id_from_name(n);
      if (gid != O_NONE) enabled_.insert(gid);
    }
  }

  // ---- SHM fast path (pose_source:=shm) ---------------------------------

  // Non-blocking SHM open attempt.  Uses ShmOpenErr to distinguish
  // "not ready yet" (retry) from "ABI mismatch" (fatal).
  //
  // On ABI mismatch: throw so systemd restarts this service.  The agent also
  // exits on SHM failure (ai_thread.cpp Stage 3b), which stops
  // custom_xrce_agent.service.  BindsTo= in ros2-gesture.service ties this
  // service's lifetime to the agent's, so both services restart together
  // under their own Restart=on-failure policies.
  //
  // After kMaxRetries (15 s) without a working SHM pair: throw so systemd
  // restarts this service and the agent gets a chance to reinitialise SHM.
  void init_shm() {
    rzv2h_shm::ShmOpenErr perr, herr;
    rzv2h_shm::ShmGuardSnapshot psnap, hsnap;
    pose_shm_q_ = rzv2h_shm::shm_consumer_open<rzv2h_shm::ShmPoseQueue>(
        rzv2h_shm::kPoseShmName, perr, &psnap);
    hand_shm_q_ = rzv2h_shm::shm_consumer_open<rzv2h_shm::ShmHandQueue>(
        rzv2h_shm::kHandShmName, herr, &hsnap);

    // ABI mismatch is fatal — wrong binary deployed; throw so systemd
    // restarts both services together (see BindsTo= in ros2-gesture.service).
    // Use snapshots captured before munmap for useful diagnostic values.
    if (perr == rzv2h_shm::ShmOpenErr::abi_mismatch ||
        herr == rzv2h_shm::ShmOpenErr::abi_mismatch) {
      RCLCPP_FATAL(get_logger(),
                   "SHM ABI mismatch — stale binary, restart both services. "
                   "pose: magic=0x%08x abi=%u qsz=%u cap=%u  "
                   "hand: magic=0x%08x abi=%u qsz=%u cap=%u",
                   psnap.magic, psnap.abi_ver, psnap.queue_sz, psnap.queue_cap,
                   hsnap.magic, hsnap.abi_ver, hsnap.queue_sz, hsnap.queue_cap);
      rzv2h_shm::shm_consumer_close(pose_shm_q_);
      rzv2h_shm::shm_consumer_close(hand_shm_q_);
      throw std::runtime_error("SHM ABI mismatch");
    }

    if (pose_shm_q_ && hand_shm_q_) {
      const uint32_t pep = pose_shm_q_->epoch.load(std::memory_order_acquire);
      const uint32_t hep = hand_shm_q_->epoch.load(std::memory_order_acquire);
      // Odd epoch: producer is mid-reset — close and retry shortly.
      if (!((pep & 1u) || (hep & 1u))) {
        pose_shm_epoch_ = pep;
        hand_shm_epoch_ = hep;
        shm_retries_ = 0;
        RCLCPP_INFO(get_logger(),
                    "SHM queues opened: %s %s (epoch p=%u h=%u)",
                    rzv2h_shm::kPoseShmName, rzv2h_shm::kHandShmName,
                    pose_shm_epoch_, hand_shm_epoch_);
        shm_drain_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&GestureClassifierNode::drain_shm, this));
        return;
      }
    }

    // Not ready (not_ready or odd-epoch) — clean up partial open.
    rzv2h_shm::shm_consumer_close(pose_shm_q_);
    rzv2h_shm::shm_consumer_close(hand_shm_q_);
    pose_shm_q_ = nullptr;
    hand_shm_q_ = nullptr;

    // Throw after kMaxRetries so systemd restarts the classifier.
    // This surfaces the "agent running UDP-only" failure mode instead of
    // silently starving the gesture pipeline.
    constexpr int kMaxRetries = 75;  // 75 × 200 ms = 15 s
    if (++shm_retries_ >= kMaxRetries) {
      RCLCPP_FATAL(get_logger(),
                   "SHM queues unavailable after %d retries — "
                   "agent may be running UDP-only; exiting for restart",
                   kMaxRetries);
      throw std::runtime_error("SHM unavailable");
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                         "Waiting for SHM queues from agent… (%d/%d)",
                         shm_retries_, kMaxRetries);
    shm_retry_timer_ = create_wall_timer(
        std::chrono::milliseconds(200),
        [this]() {
          shm_retry_timer_->cancel();
          init_shm();
        });
  }

  // Called by the 10 ms wall timer when pose_source:=shm.
  void drain_shm() {
    drain_pose_shm();
    drain_hand_shm();
  }

  // Centralised reconnect on epoch change or reopen failure.
  // Cancels the drain timer, closes both queues, resets retries, then calls
  // init_shm() which will either reconnect immediately or schedule a retry
  // timer.  Safe to call from within drain_shm() — cancelling a timer from
  // its own callback is defined behaviour in rclcpp.
  void shm_reconnect(const char* reason) {
    RCLCPP_INFO(get_logger(), "SHM reconnect: %s — restarting init_shm()", reason);
    if (shm_drain_timer_) { shm_drain_timer_->cancel(); shm_drain_timer_.reset(); }
    rzv2h_shm::shm_consumer_close(pose_shm_q_); pose_shm_q_ = nullptr;
    rzv2h_shm::shm_consumer_close(hand_shm_q_); hand_shm_q_ = nullptr;
    shm_retries_ = 0;
    init_shm();
  }

  void drain_pose_shm() {
    if (!pose_shm_q_) return;

    // Seqlock check: odd epoch = producer resetting — skip this tick entirely.
    const uint32_t cur_ep = pose_shm_q_->epoch.load(std::memory_order_acquire);
    if (cur_ep & 1u) return;

    // Detect producer restart (new even epoch) → reconnect via init_shm().
    if (cur_ep != pose_shm_epoch_) {
      RCLCPP_INFO(get_logger(), "SHM pose epoch changed (%u→%u) — reconnecting",
                  pose_shm_epoch_, cur_ep);
      rzv2h_shm::shm_consumer_close(pose_shm_q_);
      pose_shm_q_ = nullptr;
      rzv2h_shm::ShmOpenErr rerr;
      rzv2h_shm::ShmGuardSnapshot rsnap;
      pose_shm_q_ = rzv2h_shm::shm_consumer_open<rzv2h_shm::ShmPoseQueue>(
          rzv2h_shm::kPoseShmName, rerr, &rsnap);
      if (rerr == rzv2h_shm::ShmOpenErr::abi_mismatch) {
        RCLCPP_FATAL(get_logger(),
                     "SHM pose ABI mismatch on reconnect: "
                     "magic=0x%08x abi=%u qsz=%u",
                     rsnap.magic, rsnap.abi_ver, rsnap.queue_sz);
        throw std::runtime_error("SHM ABI mismatch on reconnect");
      }
      if (!pose_shm_q_) {
        shm_reconnect("pose reopen returned not_ready after epoch change");
        return;
      }
      pose_shm_epoch_ = pose_shm_q_->epoch.load(std::memory_order_acquire);
      shm_tracker_ = gesture_bridge::IouTracker{0.3, std::chrono::duration<double>(1.0)};
      return;
    }

    // Minimum confidence to forward — mirrors pose_bridge_node (kMinConf=0.10).
    constexpr float kMinConf     = 0.10f;
    constexpr uint32_t kModelMax = 8192u;

    rzv2h_shm::ShmPoseFrame frame;
    while (pose_shm_q_->pop(frame)) {
      const uint32_t model_size =
          (frame.model_size > 0 && frame.model_size <= kModelMax)
              ? frame.model_size : 640u;
      const double sx = static_cast<double>(frame.frame_w) / model_size;
      const double sy = static_cast<double>(frame.frame_h) / model_size;

      // Clamp before indexing — guards against ABI mismatch or stale SHM.
      const int nd = std::min(static_cast<int>(frame.num_dets),
                              rzv2h_shm::SHM_MAX_DETS);

      // Filter to person (class_id==0) detections above min confidence.
      std::vector<rzv2h_human_pose_msgs::msg::HumanPose2D> candidates;
      std::vector<gesture_bridge::BBox> bboxes;
      for (int i = 0; i < nd; ++i) {
        const auto& d = frame.dets[i];
        if (d.class_id != 0) continue;
        if (d.confidence < kMinConf) continue;

        rzv2h_human_pose_msgs::msg::HumanPose2D pose;
        const int32_t bx = static_cast<int32_t>(d.x1 * sx);
        const int32_t by = static_cast<int32_t>(d.y1 * sy);
        const int32_t bw = static_cast<int32_t>((d.x2 - d.x1) * sx);
        const int32_t bh = static_cast<int32_t>((d.y2 - d.y1) * sy);
        pose.bbox_x     = static_cast<uint32_t>(std::max(0, bx));
        pose.bbox_y     = static_cast<uint32_t>(std::max(0, by));
        pose.bbox_w     = static_cast<uint32_t>(std::max(0, bw));
        pose.bbox_h     = static_cast<uint32_t>(std::max(0, bh));
        pose.confidence = d.confidence;
        pose.keypoint_format = rzv2h_human_pose_msgs::msg::HumanPose2D::KEYPOINT_FORMAT_COCO_17;
        pose.keypoints.resize(17);
        for (int k = 0; k < 17; ++k) {
          pose.keypoints[k].x          = d.kps[k][0] * static_cast<float>(sx);
          pose.keypoints[k].y          = d.kps[k][1] * static_cast<float>(sy);
          pose.keypoints[k].confidence = d.kps[k][2];
        }
        candidates.push_back(std::move(pose));
        bboxes.push_back({static_cast<int32_t>(pose.bbox_x),
                          static_cast<int32_t>(pose.bbox_y),
                          static_cast<int32_t>(pose.bbox_w),
                          static_cast<int32_t>(pose.bbox_h)});
      }
      if (candidates.empty()) continue;

      // Assign sticky track IDs via IoU tracker (mirrors pose_bridge_node).
      const auto ids = shm_tracker_.assign(bboxes);

      auto msg = std::make_shared<rzv2h_human_pose_msgs::msg::HumanPose2DArray>();
      msg->header.stamp    = now();
      msg->header.frame_id = "camera";
      msg->frame_w         = frame.frame_w;
      msg->frame_h         = frame.frame_h;
      msg->poses.reserve(candidates.size());
      for (size_t i = 0; i < candidates.size(); ++i) {
        candidates[i].header   = msg->header;
        candidates[i].track_id = ids[i];
        msg->poses.push_back(std::move(candidates[i]));
      }
      on_poses(msg);
    }
  }

  void drain_hand_shm() {
    if (!hand_shm_q_) return;

    const uint32_t cur_ep = hand_shm_q_->epoch.load(std::memory_order_acquire);
    if (cur_ep & 1u) return;  // producer resetting

    if (cur_ep != hand_shm_epoch_) {
      RCLCPP_INFO(get_logger(), "SHM hand epoch changed (%u→%u) — reconnecting",
                  hand_shm_epoch_, cur_ep);
      rzv2h_shm::shm_consumer_close(hand_shm_q_);
      hand_shm_q_ = nullptr;
      rzv2h_shm::ShmOpenErr rerr;
      rzv2h_shm::ShmGuardSnapshot rsnap;
      hand_shm_q_ = rzv2h_shm::shm_consumer_open<rzv2h_shm::ShmHandQueue>(
          rzv2h_shm::kHandShmName, rerr, &rsnap);
      if (rerr == rzv2h_shm::ShmOpenErr::abi_mismatch) {
        RCLCPP_FATAL(get_logger(),
                     "SHM hand ABI mismatch on reconnect: "
                     "magic=0x%08x abi=%u qsz=%u",
                     rsnap.magic, rsnap.abi_ver, rsnap.queue_sz);
        throw std::runtime_error("SHM ABI mismatch on reconnect");
      }
      if (!hand_shm_q_) {
        shm_reconnect("hand reopen returned not_ready after epoch change");
        return;
      }
      hand_shm_epoch_ = hand_shm_q_->epoch.load(std::memory_order_acquire);
      return;
    }

    rzv2h_shm::ShmHandFrame frame;
    while (hand_shm_q_->pop(frame)) {
      const int nh = std::min(static_cast<int>(frame.num_hands),
                              rzv2h_shm::SHM_MAX_HANDS);
      for (int h = 0; h < nh; ++h) {
        const auto& hd = frame.hands[h];

        auto msg = std::make_shared<rzv2h_human_pose_msgs::msg::HandKeypoints2D>();
        msg->header.stamp    = now();
        msg->header.frame_id = "camera";
        msg->track_id        = 0;
        msg->handedness      = rzv2h_human_pose_msgs::msg::HandKeypoints2D::HAND_UNKNOWN;
        msg->confidence      = 1.0f;
        msg->keypoint_format = rzv2h_human_pose_msgs::msg::HandKeypoints2D::KEYPOINT_FORMAT_MEDIAPIPE_21;
        msg->keypoints.resize(21);
        // Convert crop-normalised [0,1] → camera pixel coords.
        for (int k = 0; k < 21; ++k) {
          msg->keypoints[k].x          =
              static_cast<float>(hd.crop_x) + hd.lm[k].x * hd.crop_size;
          msg->keypoints[k].y          =
              static_cast<float>(hd.crop_y) + hd.lm[k].y * hd.crop_size;
          msg->keypoints[k].confidence = 1.0f;
        }
        hand_pub_->publish(*msg);
        on_hand(msg);
        publish_hand_shape(*msg);
      }
    }
  }

  // ---- UDP broadcast (gesture overlay on PC) -------------------------

  void init_broadcast_socket() {
    bcast_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (bcast_fd_ < 0) {
      RCLCPP_WARN(get_logger(), "gesture broadcast socket creation failed; overlay disabled");
      return;
    }
    int one = 1;
    ::setsockopt(bcast_fd_, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));

    bcast_addr_.sin_family = AF_INET;
    bcast_addr_.sin_port   = htons(50020);
    ::inet_pton(AF_INET, "255.255.255.255", &bcast_addr_.sin_addr);
  }

  void send_overlay_packet(uint8_t gesture, uint32_t track_id) {
    if (bcast_fd_ < 0) return;
    // Packet (big-endian): 'GEST'(4) gesture(u16) locked_id(u16) track_id(u16)
    uint8_t pkt[10];
    std::memcpy(pkt + 0, "GEST", 4);
    const uint16_t g  = htons(static_cast<uint16_t>(gesture));
    const uint16_t lk = htons(static_cast<uint16_t>(locked_track_id_ & 0xFFFFu));
    const uint16_t tk = htons(static_cast<uint16_t>(track_id & 0xFFFFu));
    std::memcpy(pkt + 4, &g,  2);
    std::memcpy(pkt + 6, &lk, 2);
    std::memcpy(pkt + 8, &tk, 2);
    ::sendto(bcast_fd_, pkt, sizeof(pkt), 0,
             reinterpret_cast<const sockaddr*>(&bcast_addr_), sizeof(bcast_addr_));
  }

  // ---- subscriber callbacks ------------------------------------------

  void on_hand(const rzv2h_human_pose_msgs::msg::HandKeypoints2D::SharedPtr msg) {
    last_hand_     = *msg;
    last_hand_ts_  = Clock::now();
    have_hand_     = true;
  }

  void publish_hand_shape(
      const rzv2h_human_pose_msgs::msg::HandKeypoints2D& hand) {
    const std::string shape = classify_hand_shape(hand.keypoints);
    if (shape == "other") return;

    std::string label;
    if (shape == "open_palm") label = "HAND_OPEN_PALM";
    else if (shape == "fist") label = "HAND_FIST";
    else if (shape == "thumbs_up") label = "HAND_THUMBS_UP";
    else if (shape == "thumbs_down") label = "HAND_THUMBS_DOWN";
    else if (shape == "point") label = "HAND_POINT";
    else if (shape == "pinch") label = "HAND_PINCH";
    else return;

    rzv2h_hri_msgs::msg::GestureObservation msg;
    msg.header      = hand.header;
    msg.track_id    = hand.track_id;
    msg.observation = rzv2h_hri_msgs::msg::GestureObservation::OBS_CUSTOM;
    msg.label       = label;
    msg.vocabulary  = "hand_v1";
    msg.body_part   = rzv2h_hri_msgs::msg::GestureObservation::BODY_UNKNOWN;
    msg.confidence  = hand.confidence;
    msg.hold_frames = 1;

    // The controller explicitly maps selected HAND_* labels to actions;
    // the remaining labels stay observations only.
    pub_->publish(msg);
  }

  void on_locked(const std_msgs::msg::UInt32::SharedPtr msg) {
    if (msg->data != locked_track_id_) {
      RCLCPP_INFO(get_logger(), "locked_track_id transition %u -> %u",
                  locked_track_id_, msg->data);
    }
    locked_track_id_ = msg->data;
  }

  void on_poses(const rzv2h_human_pose_msgs::msg::HumanPose2DArray::SharedPtr msg) {
    last_pose_ts_ = Clock::now();
    if (pose_stale_active_) {
      RCLCPP_INFO(get_logger(), "pose stream recovered");
      pose_stale_active_ = false;
    }
    purge_stale_tracks();

    const auto stamp = msg->header.stamp;
    const uint32_t frame_w = msg->frame_w;

    for (const auto& pose : msg->poses) {
      const uint32_t tid = pose.track_id;
      std::vector<KP> kpts = extract_kpts(pose, frame_w);

      const auto ctx = build_ctx(kpts, params_.conf_threshold);
      uint8_t raw = O_NONE;
      if (ctx.has_value() && !all_off_) {
        raw = classify(kpts, ctx, params_, enabled_.empty() ? nullptr : &enabled_);
        raw = apply_global_lock_gate(raw);
        raw = apply_orbit_lock_gate(raw, tid);
        raw = apply_hand_gate(raw);
      }

      TrackState& s = tracks_[tid];
      const uint32_t min_hold = lookup_hold(raw);
      const auto emitted = debounce_update(s, raw, min_hold);
      if (emitted.has_value()) {
        publish_gesture(tid, *emitted, s.hold_frames, stamp);
      }
    }
  }

  // ---- helpers -------------------------------------------------------

  uint32_t lookup_hold(uint8_t gid) const {
    const auto it = hold_map_.find(gid);
    if (it == hold_map_.end()) return hold_default_;
    return it->second;
  }

  std::vector<KP> extract_kpts(const rzv2h_human_pose_msgs::msg::HumanPose2D& pose,
                               uint32_t frame_w) const {
    std::vector<KP> out;
    out.reserve(pose.keypoints.size());
    for (const auto& k : pose.keypoints) {
      out.push_back(KP{static_cast<double>(k.x),
                       static_cast<double>(k.y),
                       static_cast<double>(k.confidence)});
    }
    if (mirror_x_ && frame_w > 0) {
      for (auto& k : out) k.x = static_cast<double>(frame_w) - k.x;
    }
    return out;
  }

  uint8_t apply_global_lock_gate(uint8_t gid) const {
    if (gid == O_NONE || gid == O_OPEN_PALM) return gid;
    if (!get_parameter("require_lock").as_bool()) return gid;
    if (locked_track_id_ == 0) return O_NONE;
    return gid;
  }

  uint8_t apply_orbit_lock_gate(uint8_t gid, uint32_t track_id) const {
    if (!is_forearm_family(gid)) return gid;
    if (!get_parameter("orbit_require_lock").as_bool()) return gid;
    if (locked_track_id_ == 0 || track_id != locked_track_id_) return O_NONE;
    return gid;
  }

  bool hand_fresh() const {
    if (!have_hand_) return false;
    const auto age = std::chrono::duration<double>(Clock::now() - last_hand_ts_).count();
    return age <= hand_stale_s_;
  }

  uint8_t apply_hand_gate(uint8_t gid) const {
    const bool fresh = hand_fresh();
    if (!fresh) {
      if (get_parameter("hand_gate_fail_closed").as_bool() &&
          (gid == O_OPEN_PALM || gid == O_FIST)) {
        return O_NONE;
      }
      return gid;
    }

    // HandKeypoints2D.keypoints is variable-length (capability ABI). Only OPEN_PALM/FIST consult the
    // hand. Require the MediaPipe-21 format, then build_hand_ctx() returns nullopt for a short hand
    // (would otherwise index 0..20 OOB). When the gate is on and the hand can't be validated, fail
    // CLOSED to O_NONE.
    const bool hand_gated =
        (gid == O_OPEN_PALM && get_parameter("hand_gate_lock_me").as_bool()) ||
        (gid == O_FIST && get_parameter("hand_gate_unlock").as_bool());
    std::optional<HandCtx> ctx_opt;
    if (last_hand_.keypoint_format ==
        rzv2h_human_pose_msgs::msg::HandKeypoints2D::KEYPOINT_FORMAT_MEDIAPIPE_21) {
      ctx_opt = build_hand_ctx(last_hand_.keypoints);
    }
    if (!ctx_opt) {
      return hand_gated ? O_NONE : gid;
    }
    const HandCtx& ctx = *ctx_opt;

    if (gid == O_OPEN_PALM && get_parameter("hand_gate_lock_me").as_bool()) {
      if (!is_open_palm(ctx)) return O_NONE;
    }
    if (gid == O_FIST && get_parameter("hand_gate_unlock").as_bool()) {
      if (!is_fist(ctx)) return O_NONE;
    }
    return gid;
  }

  void publish_gesture(uint32_t track_id, uint8_t gesture,
                       uint32_t hold_frames,
                       const builtin_interfaces::msg::Time& stamp) {
    rzv2h_hri_msgs::msg::GestureObservation m;
    m.header.stamp = stamp;
    m.track_id     = track_id;
    // Neutral body-pose OBSERVATION (NOT a robot action). `gesture` is an OBS_* id — values match
    // gesture_ids.hpp 1:1. The observation->action mapping (e.g. ARMS_CROSSED_CHEST->LAND) lives in
    // the product controller (drone gesture_controller), not here.
    m.observation  = gesture;
    m.label        = observation_name(gesture);
    m.vocabulary   = "rzv2h_body_v1";
    m.body_part    = rzv2h_hri_msgs::msg::GestureObservation::BODY_FULL;
    m.hold_frames  = hold_frames;
    const uint32_t min_hold = std::max(1u, lookup_hold(gesture));
    const double overshoot  = std::min(static_cast<double>(hold_frames) / min_hold, 1.0);
    m.confidence = static_cast<float>(0.5 + 0.5 * overshoot);
    pub_->publish(m);

    send_overlay_packet(gesture, track_id);

    const char* tag = is_forearm_family(gesture) ? "ORBIT" : "GEST";
    RCLCPP_INFO(get_logger(), "%s tid=%u gesture=%s hold=%u locked=%u",
                tag, track_id, observation_name(gesture), hold_frames, locked_track_id_);
  }

  void on_stale_check() {
    const double timeout_s = get_parameter("pose_stale_timeout_sec").as_double();
    if (timeout_s <= 0.0) return;
    const auto age = std::chrono::duration<double>(Clock::now() - last_pose_ts_).count();
    if (age <= timeout_s) return;
    if (pose_stale_active_) return;
    pose_stale_active_ = true;
    tracks_.clear();
    RCLCPP_WARN(get_logger(),
                "pose stream stale > %.1fs - publishing NONE (locked_tid=%u)",
                timeout_s, locked_track_id_);
    publish_gesture(locked_track_id_, O_NONE, 0, now());
  }

  void purge_stale_tracks() {
    const auto now_tp = Clock::now();
    for (auto it = tracks_.begin(); it != tracks_.end();) {
      const auto age = std::chrono::duration<double>(now_tp - it->second.last_seen).count();
      if (age > stale_s_) {
        it = tracks_.erase(it);
      } else {
        ++it;
      }
    }
  }

  // ---- members --------------------------------------------------------

  rclcpp::Publisher<rzv2h_hri_msgs::msg::GestureObservation>::SharedPtr pub_;
  rclcpp::Publisher<rzv2h_human_pose_msgs::msg::HandKeypoints2D>::SharedPtr hand_pub_;
  rclcpp::Subscription<rzv2h_human_pose_msgs::msg::HumanPose2DArray>::SharedPtr sub_pose_;
  rclcpp::Subscription<rzv2h_human_pose_msgs::msg::HandKeypoints2D>::SharedPtr sub_hand_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_locked_;
  rclcpp::TimerBase::SharedPtr stale_timer_;
  rclcpp::TimerBase::SharedPtr shm_drain_timer_;
  rclcpp::TimerBase::SharedPtr shm_retry_timer_;

  // Phase 2 SHM fast path
  bool use_shm_{false};
  rzv2h_shm::ShmPoseQueue* pose_shm_q_{nullptr};
  rzv2h_shm::ShmHandQueue* hand_shm_q_{nullptr};
  uint32_t pose_shm_epoch_{0};
  uint32_t hand_shm_epoch_{0};
  int      shm_retries_{0};
  // IoU tracker for track ID assignment (mirrors pose_bridge_node defaults).
  gesture_bridge::IouTracker shm_tracker_{0.3, std::chrono::duration<double>(1.0)};

  Params params_;
  bool mirror_x_{false};
  bool all_off_{false};
  double stale_s_{1.0};
  double hand_stale_s_{0.5};
  uint32_t hold_default_{10};
  std::unordered_map<uint8_t, uint32_t> hold_map_;
  std::set<uint8_t> enabled_;

  std::unordered_map<uint32_t, TrackState> tracks_;
  uint32_t locked_track_id_{0};

  rzv2h_human_pose_msgs::msg::HandKeypoints2D last_hand_{};
  Clock::time_point last_hand_ts_{Clock::now()};
  bool have_hand_{false};

  Clock::time_point last_pose_ts_{Clock::now()};
  bool pose_stale_active_{false};

  int bcast_fd_{-1};
  sockaddr_in bcast_addr_{};
};

}  // namespace gesture_classifier

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<gesture_classifier::GestureClassifierNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
