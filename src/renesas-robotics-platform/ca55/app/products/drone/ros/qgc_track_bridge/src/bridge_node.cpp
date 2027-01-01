// qgc_track_bridge — bridge between QGroundControl's MAVLink Camera Tracking
// Protocol v2 and the active_track ROS 2 pipeline.
//
// Phase 1c unification: C++ port of the prior ament_python implementation.
// Topic schema, MAVLink wire format, overlay packet layout, and parameter
// names are preserved for full compatibility with qgc_click_lock.py on PC,
// the agent's lock_overlay listener, active_track_selector, and px4_follower.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <rzv2h_perception_2d_msgs/msg/track2_d.hpp>
#include <rzv2h_perception_2d_msgs/msg/track2_d_array.hpp>
#include <rzv2h_perception_2d_msgs/srv/set_track2_d_selection.hpp>
#include <rzv2h_hri_msgs/msg/gesture_observation.hpp>
#include <px4_follower/srv/set_follow_enable.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/bool.hpp>

#include "qgc_track_bridge/mavlink_io.hpp"

// MAVLink dialect header pulled in via mavlink_io.hpp; this file uses many
// of its message-pack helpers (camera_information, video_stream_information,
// camera_tracking_image_status, command_ack, heartbeat).

namespace qgc_track_bridge {

namespace {

constexpr uint16_t kDefaultBindPort   = 14560;
constexpr uint8_t  kDefaultSysId      = 1;
constexpr uint8_t  kDefaultCompId     = MAV_COMP_ID_CAMERA;   // 100
constexpr int      kDefaultFrameW     = 640;
constexpr int      kDefaultFrameH     = 480;
constexpr uint16_t kDefaultOverlayPort = 50013;
constexpr uint32_t kOverlayMagic       = 0x4C4B5443u;  // 'CTKL'
constexpr uint16_t kCtrlPort           = 50022;
constexpr uint8_t  kCtrlMagic[4]       = {'O','V','E','C'};
// Agent follow-target (ATGT) input — wire contract mirrors ca55/agent/ai/agent_target.h:
// 28 bytes packed LE: magic(u32) version(u16) flags(u16, bit0=locked) track_id(u32) x1..y2(f32,
// normalized [0,1]). The agent emits it in active_track when a person is locked.
constexpr uint16_t kAgentTargetPort    = 50014;
constexpr uint32_t kAgentTargetMagic   = 0x41544754u;
constexpr uint16_t kAgentTargetVersion = 1;
constexpr int64_t  kAgentTargetStaleMs = 1000;   // no ATGT within this → clear the agent target
                                                 // (covers a lost unlock datagram or a dead agent)
// Agent demo-state (DMOD) input. v1 (8 B packed LE): magic(u32) version(u16) demo_mode(u16).
// v2 (12 B): + force_offboard(u16) reserved(u16). demo_mode mirrors ca55/agent/ai/runtime_config.h
// (0=normal, 1=hand_tilt, 2=active_track). The agent broadcasts at ~5 Hz. Republished as:
//   demo_mode==hand_tilt → /hand_attitude/engage_permit
//   force_offboard (v2)  → /hand_attitude/force_offboard   (bench-arm safety permit, fail-closed)
constexpr uint16_t kDemoStatePort      = 50015;
constexpr uint32_t kDemoStateMagic     = 0x444D4F44u;
constexpr uint16_t kDemoStateVersion   = 1;
constexpr uint16_t kDemoStateVersionV2 = 2;      // adds force_offboard
constexpr uint16_t kDemoHandTilt       = 1;
// Agent control socket (CONTROL_UDP_PORT, default 50020): where the AI agent listens for JSON
// commands (lock / demo_mode / force_offboard). Used to auto-lock the best hand on RC arm in the
// hand-gesture demo. Accepts local senders because CONTROL_PEER is unset (no source pin).
constexpr uint16_t kAgentControlPort   = 50020;
constexpr int64_t  kDemoStaleMs        = 1500;   // no DMOD within this → permit fails closed

constexpr double kRateHeartbeatHz      = 1.0;
constexpr double kRateTrackingStateHz  = 5.0;
constexpr double kRateOverlayHz        = 30.0;
constexpr double kRateCtrlTickHz       = 10.0;

using ::rzv2h_perception_2d_msgs::msg::Track2D;
using ::rzv2h_perception_2d_msgs::msg::Track2DArray;
using SetTargetSelection = ::rzv2h_perception_2d_msgs::srv::SetTrack2DSelection;
using SetFollowEnable    = ::px4_follower::srv::SetFollowEnable;

struct LockState {
  uint32_t track_id{0};
  bool     have_bbox{false};
  // bbox in normalized [0,1] coords.
  double bx{0}, by{0}, bw{0}, bh{0};
};

bool bbox_contains(const Track2D& t, double px, double py) {
  return t.bbox_x <= px && px <= t.bbox_x + t.bbox_w &&
         t.bbox_y <= py && py <= t.bbox_y + t.bbox_h;
}

double bbox_dist2(const Track2D& t, double px, double py) {
  const double cx = t.bbox_x + t.bbox_w * 0.5;
  const double cy = t.bbox_y + t.bbox_h * 0.5;
  const double dx = cx - px;
  const double dy = cy - py;
  return dx * dx + dy * dy;
}

void track_bbox_norm(const Track2D& t, double w, double h,
                     double& bx, double& by, double& bw, double& bh) {
  bx = t.bbox_x / w;
  by = t.bbox_y / h;
  bw = t.bbox_w / w;
  bh = t.bbox_h / h;
}

void pad_into(uint8_t* dst, size_t n, const std::string& s) {
  const size_t copy = std::min(n, s.size());
  std::memcpy(dst, s.data(), copy);
  if (copy < n) std::memset(dst + copy, 0, n - copy);
}

}  // namespace

class QgcTrackBridge : public rclcpp::Node {
public:
  QgcTrackBridge() : Node("qgc_track_bridge") {
    declare_parameter<int>("bind_port",     kDefaultBindPort);
    declare_parameter<int>("system_id",     kDefaultSysId);
    declare_parameter<int>("component_id",  kDefaultCompId);
    declare_parameter<int>("frame_width",   kDefaultFrameW);
    declare_parameter<int>("frame_height",  kDefaultFrameH);
    declare_parameter<std::string>("overlay_host", "127.0.0.1");
    declare_parameter<int>("overlay_port",  kDefaultOverlayPort);
    declare_parameter<std::string>("video_uri",   "rtp://0.0.0.0:5600");
    declare_parameter<std::string>("vendor_name", "Renesas");
    declare_parameter<std::string>("model_name",  "RZ/V2H ActiveTrack");
    // RC-only demo: when the RC arm switch is flipped ON (disarmed→armed) and no
    // target is currently locked, auto-lock the best target of auto_lock_class_id
    // by auto_lock_policy — no QGC click needed. A manual QGC lock present at arm
    // time is preserved. An auto-acquired lock is released on disarm so each arm
    // cycle re-picks the best target; a manual lock is left untouched on disarm.
    declare_parameter<bool>("auto_lock_on_arm", true);
    declare_parameter<bool>("auto_lock_person_on_arm", false);  // active-track = manual click; true = auto-lock best person
    declare_parameter<int>("auto_lock_class_id", 0);                        // 0 = person
    declare_parameter<std::string>("auto_lock_policy", "highest_confidence");

    bind_port_   = static_cast<uint16_t>(get_parameter("bind_port").as_int());
    sysid_       = static_cast<uint8_t>(get_parameter("system_id").as_int());
    compid_      = static_cast<uint8_t>(get_parameter("component_id").as_int());
    frame_w_     = get_parameter("frame_width").as_int();
    frame_h_     = get_parameter("frame_height").as_int();
    video_uri_   = get_parameter("video_uri").as_string();
    vendor_name_ = get_parameter("vendor_name").as_string();
    model_name_  = get_parameter("model_name").as_string();

    overlay_host_ = get_parameter("overlay_host").as_string();
    overlay_port_ = static_cast<uint16_t>(get_parameter("overlay_port").as_int());
    auto_lock_on_arm_   = get_parameter("auto_lock_on_arm").as_bool();
    auto_lock_person_on_arm_ = get_parameter("auto_lock_person_on_arm").as_bool();
    auto_lock_class_id_ = static_cast<uint32_t>(get_parameter("auto_lock_class_id").as_int());
    auto_lock_policy_   = get_parameter("auto_lock_policy").as_string();

    setup_overlay_socket();
    setup_ros();
    setup_mavlink();

    boot_ms_origin_ = std::chrono::steady_clock::now();

    timer_hb_   = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / kRateHeartbeatHz)),
        std::bind(&QgcTrackBridge::send_heartbeat, this));
    timer_ts_   = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / kRateTrackingStateHz)),
        std::bind(&QgcTrackBridge::send_tracking_state, this));
    timer_ovl_  = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / kRateOverlayHz)),
        std::bind(&QgcTrackBridge::send_overlay, this));
    timer_ctrl_ = create_wall_timer(
        std::chrono::milliseconds(static_cast<int>(1000.0 / kRateCtrlTickHz)),
        std::bind(&QgcTrackBridge::ctrl_tick, this));

    RCLCPP_INFO(get_logger(),
        "qgc_track_bridge ready: udp:%u sysid=%u compid=%u frame=%dx%d overlay=%s:%u",
        bind_port_, sysid_, compid_, frame_w_, frame_h_,
        overlay_host_.c_str(), overlay_port_);
  }

  ~QgcTrackBridge() override {
    running_ = false;
    if (mav_rx_thread_.joinable())  mav_rx_thread_.join();
    if (ctrl_rx_thread_.joinable()) ctrl_rx_thread_.join();
    if (atgt_rx_thread_.joinable()) atgt_rx_thread_.join();
    if (demo_rx_thread_.joinable()) demo_rx_thread_.join();
    if (overlay_fd_ >= 0) ::close(overlay_fd_);
    if (ctrl_fd_    >= 0) ::close(ctrl_fd_);
    if (atgt_fd_    >= 0) ::close(atgt_fd_);
    if (demo_fd_    >= 0) ::close(demo_fd_);
  }

private:
  // ---- setup ---------------------------------------------------------

  void setup_overlay_socket() {
    overlay_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (overlay_fd_ < 0) {
      RCLCPP_WARN(get_logger(), "overlay socket creation failed");
      return;
    }
    overlay_addr_.sin_family = AF_INET;
    overlay_addr_.sin_port   = htons(overlay_port_);
    ::inet_pton(AF_INET, overlay_host_.c_str(), &overlay_addr_.sin_addr);
  }

  void setup_ros() {
    rclcpp::QoS qos_be(rclcpp::KeepLast(5));
    qos_be.best_effort();
    rclcpp::QoS qos_latched(rclcpp::KeepLast(1));
    qos_latched.reliable().transient_local();

    sub_tracks_ = create_subscription<Track2DArray>(
        "/active_track/tracks", qos_be,
        std::bind(&QgcTrackBridge::on_tracks, this, std::placeholders::_1));
    sub_locked_ = create_subscription<std_msgs::msg::UInt32>(
        "/active_track/locked_track_id", qos_latched,
        std::bind(&QgcTrackBridge::on_locked_id, this, std::placeholders::_1));
    cli_set_target_ = create_client<SetTargetSelection>("/active_track/set_target");

    // B5-3: republish the agent's demo_mode==hand_tilt as an engage permit for the
    // hand_attitude_controller (an additive, opt-in engage gate on its side). VOLATILE (not
    // transient_local) on purpose: a late-joining controller must NOT inherit a stale latched
    // "true" — it waits for the next live publish (this node republishes every ctrl_tick), and a
    // dead bridge produces no samples so the controller's receipt-time freshness gate fails closed.
    rclcpp::QoS qos_permit(rclcpp::KeepLast(1));
    qos_permit.reliable();   // durability stays VOLATILE (default)
    pub_engage_permit_ = create_publisher<std_msgs::msg::Bool>(
        "/hand_attitude/engage_permit", qos_permit);
    // Bench-arm permit (agent force_offboard, fail-closed). Same VOLATILE rationale as the engage
    // permit: a late joiner must not inherit a stale latched true, and a dead bridge → no samples →
    // the controller's receipt-time freshness gate denies the force-arm bypass.
    pub_force_offboard_ = create_publisher<std_msgs::msg::Bool>(
        "/hand_attitude/force_offboard", qos_permit);

    // Bench-arm permit → PX4. The MAV_CMD_USER_1 heartbeat used to be sent only by hand_attitude,
    // but the demo-arbiter stops that node outside the hand demo — so active-tracking (and any
    // force-arm-into-OFFBOARD indoors) had no permit and Commander denied the arm. This always-on
    // bridge now forwards the permit for EVERY demo whenever force_offboard is fresh.
    pub_cmd_ = create_publisher<px4_msgs::msg::VehicleCommand>(
        "/fmu/in/vehicle_command", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

    pub_gesture_ = create_publisher<rzv2h_hri_msgs::msg::GestureObservation>(
        "/perception/gestures", 10);
    sub_gesture_ = create_subscription<rzv2h_hri_msgs::msg::GestureObservation>(
        "/perception/gestures", 10,
        std::bind(&QgcTrackBridge::on_gesture, this, std::placeholders::_1));
    cli_follow_ = create_client<SetFollowEnable>("/px4_follower/set_follow_enable");

    // Auto-lock-on-arm (RC-only demo): watch the arm switch via vehicle_status.
    // /fmu/out/* is published BEST_EFFORT by the uXRCE agent → match it.
    rclcpp::QoS qos_status(rclcpp::KeepLast(1));
    qos_status.best_effort();
    sub_vehicle_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
        "/fmu/out/vehicle_status", qos_status,
        std::bind(&QgcTrackBridge::on_vehicle_status, this, std::placeholders::_1));
  }

  void setup_mavlink() {
    mav_ = std::make_unique<MavlinkIO>(bind_port_, sysid_, compid_);
    running_ = true;
    mav_rx_thread_ = std::thread([this] {
      mav_->run([this](const mavlink_message_t& m) { on_mavlink(m); }, running_);
    });
    ctrl_rx_thread_ = std::thread(&QgcTrackBridge::ctrl_rx_loop, this);
    atgt_rx_thread_ = std::thread(&QgcTrackBridge::atgt_rx_loop, this);
    demo_rx_thread_ = std::thread(&QgcTrackBridge::demo_rx_loop, this);
  }

  // ---- ROS callbacks -------------------------------------------------

  void on_tracks(const Track2DArray::SharedPtr msg) {
    std::lock_guard<std::mutex> g(tracks_mu_);
    last_tracks_ = msg->tracks;
    if (lock_.track_id != 0) {
      lock_.have_bbox = false;  // clear first; only set if track still present
      for (const auto& t : last_tracks_) {
        if (t.track_id == lock_.track_id) {
          track_bbox_norm(t, frame_w_, frame_h_,
                          lock_.bx, lock_.by, lock_.bw, lock_.bh);
          lock_.have_bbox = true;
          break;
        }
      }
    }
  }

  void on_locked_id(const std_msgs::msg::UInt32::SharedPtr msg) {
    std::lock_guard<std::mutex> g(tracks_mu_);
    if (msg->data == 0) {
      lock_ = LockState{};
    } else {
      lock_ = LockState{};
      lock_.track_id = msg->data;
      for (const auto& t : last_tracks_) {
        if (t.track_id == msg->data) {
          track_bbox_norm(t, frame_w_, frame_h_,
                          lock_.bx, lock_.by, lock_.bw, lock_.bh);
          lock_.have_bbox = true;
          break;
        }
      }
    }
  }

  // Auto-lock the best target when the RC arm switch is flipped ON, so the demo
  // needs only the RC (no QGC click). Preserves a manual QGC lock if one exists at
  // arm time; releases an auto-acquired lock on disarm so each arm re-picks.
  void on_vehicle_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
    const bool armed =
        (msg->arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED);
    const bool offboard =
        (msg->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD);

    if (!auto_lock_on_arm_) { prev_armed_ = armed; return; }

    int demo;
    { std::lock_guard<std::mutex> g(demo_mu_); demo = have_demo_ ? demo_mode_ : -1; }
    const bool hand_demo = (demo == kDemoHandTilt);

    // Hand-gesture RC demo: a "wait for best hand" session, active while armed AND OFFBOARD AND
    // hand-tilt. The agent (hand_await) auto-locks and re-locks the highest-score hand for the whole
    // session, so a hand hidden past the grace hands control to the next hand instead of dying.
    // Edge-detected on EVERY status message (not just arm edges) so the session also collapses when
    // the pilot changes flight mode (nav_state leaves OFFBOARD) or kills/disarms — the only ways out.
    const bool hand_session = armed && offboard && hand_demo;
    if (hand_session != hand_session_active_) {
      hand_session_active_ = hand_session;
      RCLCPP_INFO(get_logger(), "Hand demo: %s wait-for-best-hand (armed=%d offboard=%d)",
                  hand_session ? "START" : "STOP", (int)armed, (int)offboard);
      // START: begin auto-lock/re-lock. STOP: end it AND unlock the current hand so the overlay and
      // the controller release immediately (don't wait for the agent grace to lapse).
      send_agent_ctrl(hand_session ? "{\"hand_await\":true}"
                                    : "{\"hand_await\":false,\"unlock\":true}");
    }

    // Person / active-track: OPTIONAL auto-lock of the best person on the RC arm edge. Default OFF
    // (auto_lock_person_on_arm=false) — active-tracking is a MANUAL demo: the operator clicks the
    // person to lock in QGC (call_set_target), then px4-follower-enable auto-engages the follow.
    // Set the param true to restore the hand-style auto-lock-best-on-arm for person too.
    if (armed != prev_armed_) {
      prev_armed_ = armed;
      if (!hand_demo && auto_lock_person_on_arm_) {
        if (armed) {
          uint32_t cur;
          { std::lock_guard<std::mutex> g(tracks_mu_); cur = lock_.track_id; }
          if (cur != 0) {
            RCLCPP_INFO(get_logger(),
                "RC arm: keeping existing manual lock track_id=%u (auto-lock skipped)", cur);
          } else {
            RCLCPP_INFO(get_logger(),
                "RC arm: auto-locking best target (class=%u, policy=%s)",
                auto_lock_class_id_, auto_lock_policy_.c_str());
            call_set_target(SetTargetSelection::Request::MODE_CLASS_FILTER, 0,
                            auto_lock_class_id_, auto_lock_policy_);
            auto_locked_ = true;
          }
        } else if (auto_locked_) {
          RCLCPP_INFO(get_logger(), "Disarm: releasing auto-acquired lock");
          call_set_target(SetTargetSelection::Request::MODE_CLEAR, 0);
          auto_locked_ = false;
        }
      }
    }
  }

  void on_gesture(const rzv2h_hri_msgs::msg::GestureObservation::SharedPtr msg) {
    if (msg->observation != rzv2h_hri_msgs::msg::GestureObservation::OBS_FIST) return;
    uint32_t tid;
    {
      std::lock_guard<std::mutex> g(tracks_mu_);
      tid = lock_.track_id;
    }
    if (tid == 0) return;
    RCLCPP_INFO(get_logger(),
                "UNLOCK gesture from track_id=%u — clearing lock", msg->track_id);
    call_set_target(SetTargetSelection::Request::MODE_CLEAR, 0);
  }

  // ---- MAVLink RX dispatch ------------------------------------------

  void on_mavlink(const mavlink_message_t& m) {
    switch (m.msgid) {
      case MAVLINK_MSG_ID_COMMAND_LONG: {
        mavlink_command_long_t c;
        mavlink_msg_command_long_decode(&m, &c);
        handle_command(m, c.command,
                       c.param1, c.param2, c.param3, c.param4);
        break;
      }
      case MAVLINK_MSG_ID_COMMAND_INT: {
        mavlink_command_int_t c;
        mavlink_msg_command_int_decode(&m, &c);
        if (c.command == MAV_CMD_CAMERA_TRACK_POINT) {
          handle_track_point(c.param1, c.param2, c.param3, m, c.command);
        } else if (c.command == MAV_CMD_CAMERA_STOP_TRACKING) {
          handle_stop_tracking(m, c.command);
        }
        break;
      }
      default:
        break;
    }
  }

  void handle_command(const mavlink_message_t& src, uint16_t cmd,
                      float p1, float p2, float p3, float p4) {
    switch (cmd) {
      case MAV_CMD_REQUEST_MESSAGE:
        handle_request_message(static_cast<int>(p1), src, cmd);
        break;
      case MAV_CMD_REQUEST_CAMERA_INFORMATION:
        send_camera_information();
        send_ack(src, cmd, MAV_RESULT_ACCEPTED);
        break;
      case MAV_CMD_REQUEST_VIDEO_STREAM_INFORMATION:
        send_video_stream_information();
        send_ack(src, cmd, MAV_RESULT_ACCEPTED);
        break;
      case MAV_CMD_SET_MESSAGE_INTERVAL:
        // We don't honour the interval; ack so QGC doesn't pop "no response".
        send_ack(src, cmd, MAV_RESULT_ACCEPTED);
        break;
      case MAV_CMD_CAMERA_TRACK_POINT:
        handle_track_point(p1, p2, p3, src, cmd);
        break;
      case MAV_CMD_CAMERA_TRACK_RECTANGLE: {
        const float cx = 0.5f * (p1 + p3);
        const float cy = 0.5f * (p2 + p4);
        handle_track_point(cx, cy, 0.0f, src, cmd);
        break;
      }
      case MAV_CMD_CAMERA_STOP_TRACKING:
        handle_stop_tracking(src, cmd);
        break;
      default:
        return;
    }
  }

  void handle_request_message(int msg_id, const mavlink_message_t& src,
                              uint16_t cmd) {
    if (msg_id == MAVLINK_MSG_ID_CAMERA_INFORMATION) {
      send_camera_information();
      send_ack(src, cmd, MAV_RESULT_ACCEPTED);
    } else if (msg_id == MAVLINK_MSG_ID_VIDEO_STREAM_INFORMATION) {
      send_video_stream_information();
      send_ack(src, cmd, MAV_RESULT_ACCEPTED);
    } else {
      send_ack(src, cmd, MAV_RESULT_UNSUPPORTED);
    }
  }

  // Resolve a normalized point [0,1] to a track id (0 = no match). Prefers the smallest bbox that
  // contains the point; if none contains it AND radius >= 0, falls back to the nearest track within
  // `radius` (normalized). radius < 0 = CONTAINMENT-ONLY (no nearest fallback) — used by the agent
  // follow-target path, where the locked bbox center should land inside its own track and a nearest
  // fallback could otherwise snap to a different person in a crowd.
  uint32_t resolve_track_id(double xn, double yn, float radius, size_t* n_tracks = nullptr) {
    const double px = xn * frame_w_;
    const double py = yn * frame_h_;
    std::vector<Track2D> tracks;
    {
      std::lock_guard<std::mutex> g(tracks_mu_);
      tracks = last_tracks_;
    }
    if (n_tracks) *n_tracks = tracks.size();

    const Track2D* chosen = nullptr;
    double best_area = std::numeric_limits<double>::infinity();
    for (const auto& t : tracks) {
      if (t.track_id == 0) continue;
      if (!bbox_contains(t, px, py)) continue;
      const double area = static_cast<double>(t.bbox_w) * t.bbox_h;
      if (area < best_area) { chosen = &t; best_area = area; }
    }
    if (chosen == nullptr && radius >= 0.0f && !tracks.empty()) {
      const double diag = std::hypot(frame_w_, frame_h_);
      const double r_px = std::max(radius * diag, 32.0);
      double best_d2 = std::numeric_limits<double>::infinity();
      const Track2D* best = nullptr;
      for (const auto& t : tracks) {
        const double d2 = bbox_dist2(t, px, py);
        if (d2 < best_d2) { best_d2 = d2; best = &t; }
      }
      if (best && best_d2 <= r_px * r_px) chosen = best;
    }
    return chosen ? chosen->track_id : 0;
  }

  void handle_track_point(float xn, float yn, float radius,
                          const mavlink_message_t& src, uint16_t cmd) {
    if (xn < 0.0f || xn > 1.0f || yn < 0.0f || yn > 1.0f) {
      RCLCPP_WARN(get_logger(), "TRACK_POINT out of range: (%.3f, %.3f)", xn, yn);
      send_ack(src, cmd, MAV_RESULT_DENIED);
      return;
    }
    size_t n = 0;
    const uint32_t tid = resolve_track_id(xn, yn, radius, &n);
    if (tid == 0) {
      RCLCPP_INFO(get_logger(),
                  "TRACK_POINT (%.3f,%.3f) — no track match (have %zu tracks)", xn, yn, n);
      send_ack(src, cmd, MAV_RESULT_FAILED);
      return;
    }
    RCLCPP_INFO(get_logger(), "TRACK_POINT (%.3f,%.3f) — track_id=%u", xn, yn, tid);
    call_set_target(SetTargetSelection::Request::MODE_TRACK_ID, tid);
    send_ack(src, cmd, MAV_RESULT_ACCEPTED);
  }

  void handle_stop_tracking(const mavlink_message_t& src, uint16_t cmd) {
    RCLCPP_INFO(get_logger(), "STOP_TRACKING received");
    call_set_target(SetTargetSelection::Request::MODE_CLEAR, 0);
    send_ack(src, cmd, MAV_RESULT_ACCEPTED);
  }

  // Fire-and-forget a JSON command to the AI agent's control socket (127.0.0.1:kAgentControlPort).
  // One-shot socket (arm/disarm is rare); UDP, best-effort — the agent RX is idempotent.
  void send_agent_ctrl(const char *json) {
    int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) { RCLCPP_WARN(get_logger(), "agent-ctrl socket failed"); return; }
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port   = htons(kAgentControlPort);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    const ssize_t r = ::sendto(fd, json, std::strlen(json), 0,
                               reinterpret_cast<sockaddr*>(&a), sizeof(a));
    if (r < 0) RCLCPP_WARN(get_logger(), "agent-ctrl send failed: %s", std::strerror(errno));
    ::close(fd);
  }

  void call_set_target(int mode, uint32_t track_id,
                       uint32_t class_id = 0, const std::string& policy = "") {
    if (!cli_set_target_->service_is_ready()) {
      RCLCPP_WARN(get_logger(), "/active_track/set_target not ready — call deferred");
    }
    auto req = std::make_shared<SetTargetSelection::Request>();
    req->mode     = mode;
    req->track_id = track_id;
    req->class_id = class_id;
    req->policy   = policy;
    cli_set_target_->async_send_request(req,
        [this](rclcpp::Client<SetTargetSelection>::SharedFuture fut) {
          try {
            auto res = fut.get();
            if (res && !res->success) {
              RCLCPP_WARN(get_logger(), "set_target failed: %s", res->message.c_str());
            }
          } catch (const std::exception& exc) {
            RCLCPP_WARN(get_logger(), "set_target exception: %s", exc.what());
          }
        });
  }

  // ---- MAVLink TX ----------------------------------------------------

  uint32_t boot_ms() const {
    const auto d = std::chrono::steady_clock::now() - boot_ms_origin_;
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(d).count() & 0xFFFFFFFFu);
  }

  void send_heartbeat() {
    mavlink_message_t m;
    mavlink_msg_heartbeat_pack(sysid_, compid_, &m,
                               MAV_TYPE_CAMERA, MAV_AUTOPILOT_INVALID,
                               0, 0, MAV_STATE_ACTIVE);
    mav_->send_message(m);
  }

  void send_camera_information() {
    uint8_t vendor[32], model[32];
    pad_into(vendor, sizeof(vendor), vendor_name_);
    pad_into(model,  sizeof(model),  model_name_);

    const uint32_t cap_flags =
        CAMERA_CAP_FLAGS_HAS_VIDEO_STREAM |
        CAMERA_CAP_FLAGS_HAS_TRACKING_POINT |
        CAMERA_CAP_FLAGS_HAS_TRACKING_RECTANGLE |
        CAMERA_CAP_FLAGS_HAS_TRACKING_GEO_STATUS;

    // cam_definition_uri is a fixed-size 140-char field on the wire; pass a
    // zero-filled buffer rather than "" so the C pack helper does not read
    // past the literal when it memcpys the whole field width.
    char cam_def_uri[140];
    std::memset(cam_def_uri, 0, sizeof(cam_def_uri));

    mavlink_message_t m;
    mavlink_msg_camera_information_pack(
        sysid_, compid_, &m,
        boot_ms(),
        vendor, model,
        (0u << 24) | (1u << 16) | (0u << 8) | 0u,  // firmware_version
        0.0f,        // focal_length
        0.0f, 0.0f,  // sensor_size_h, sensor_size_v
        static_cast<uint16_t>(frame_w_),
        static_cast<uint16_t>(frame_h_),
        0,           // lens_id
        cap_flags,
        0,           // cam_definition_version
        cam_def_uri, // cam_definition_uri (empty)
        0,           // gimbal_device_id
        0);          // camera_device_id
    mav_->send_message(m);
  }

  void send_video_stream_information() {
    uint8_t name[32]; pad_into(name, sizeof(name), std::string("ActiveTrack"));
    char uri[160];
    {
      const size_t n = std::min(sizeof(uri) - 1, video_uri_.size());
      std::memcpy(uri, video_uri_.data(), n);
      uri[n] = '\0';
      if (n + 1 < sizeof(uri)) std::memset(uri + n, 0, sizeof(uri) - n);
    }

    mavlink_message_t m;
    mavlink_msg_video_stream_information_pack(
        sysid_, compid_, &m,
        1,                              // stream_id
        1,                              // count
        VIDEO_STREAM_TYPE_RTPUDP,
        VIDEO_STREAM_STATUS_FLAGS_RUNNING,
        30.0f,
        static_cast<uint16_t>(frame_w_),
        static_cast<uint16_t>(frame_h_),
        4'000'000,
        0,                              // rotation
        0,                              // hfov
        reinterpret_cast<const char*>(name),
        uri,
        0,                              // encoding (unspecified)
        0);                             // camera_device_id
    mav_->send_message(m);
  }

  void send_tracking_state() {
    LockState st;
    {
      std::lock_guard<std::mutex> g(tracks_mu_);
      st = lock_;
    }
    uint8_t tracking_status;
    uint8_t tracking_mode;
    float x = 0, y = 0, radius = 0;
    float rec_top_x = 0, rec_top_y = 0;
    float rec_bottom_x = 0, rec_bottom_y = 0;
    if (st.track_id == 0 || !st.have_bbox) {
      tracking_status = CAMERA_TRACKING_STATUS_FLAGS_IDLE;
      tracking_mode   = CAMERA_TRACKING_MODE_NONE;
    } else {
      tracking_status = CAMERA_TRACKING_STATUS_FLAGS_ACTIVE;
      tracking_mode   = CAMERA_TRACKING_MODE_RECTANGLE;
      x = static_cast<float>(st.bx);
      y = static_cast<float>(st.by);
      rec_top_x    = x;
      rec_top_y    = y;
      rec_bottom_x = static_cast<float>(st.bx + st.bw);
      rec_bottom_y = static_cast<float>(st.by + st.bh);
    }

    mavlink_message_t m;
    mavlink_msg_camera_tracking_image_status_pack(
        sysid_, compid_, &m,
        tracking_status,
        tracking_mode,
        0,                       // CAMERA_TRACKING_TARGET_DATA_NONE
        x, y, radius,
        rec_top_x, rec_top_y,
        rec_bottom_x, rec_bottom_y,
        0);                      // camera_device_id
    mav_->send_message(m);
  }

  void send_ack(const mavlink_message_t& src, uint16_t cmd, uint8_t result) {
    mavlink_message_t m;
    mavlink_msg_command_ack_pack(sysid_, compid_, &m,
                                 cmd, result,
                                 0, 0,
                                 src.sysid, src.compid);
    mav_->send_message(m);
  }

  // ---- Overlay sidecar (UDP 50013) ----------------------------------

  void send_overlay() {
    LockState st;
    {
      std::lock_guard<std::mutex> g(tracks_mu_);
      st = lock_;
    }
    uint16_t flags = 0;
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    if (st.track_id != 0 && st.have_bbox) {
      flags |= 1;
      x1 = static_cast<float>(st.bx * frame_w_);
      y1 = static_cast<float>(st.by * frame_h_);
      x2 = static_cast<float>(x1 + st.bw * frame_w_);
      y2 = static_cast<float>(y1 + st.bh * frame_h_);
    }
    // Little-endian: magic u32, version u16, flags u16, track_id u32, 4×f32.
    uint8_t pkt[28];
    auto put_u32 = [&](size_t off, uint32_t v) { std::memcpy(pkt + off, &v, 4); };
    auto put_u16 = [&](size_t off, uint16_t v) { std::memcpy(pkt + off, &v, 2); };
    auto put_f32 = [&](size_t off, float v)    { std::memcpy(pkt + off, &v, 4); };
    put_u32(0,  kOverlayMagic);
    put_u16(4,  1);
    put_u16(6,  flags);
    put_u32(8,  st.track_id);
    put_f32(12, x1);
    put_f32(16, y1);
    put_f32(20, x2);
    put_f32(24, y2);

    if (overlay_fd_ < 0) return;
    const ssize_t r = ::sendto(overlay_fd_, pkt, sizeof(pkt), 0,
                               reinterpret_cast<const sockaddr*>(&overlay_addr_),
                               sizeof(overlay_addr_));
    if (r < 0) {
      ++overlay_err_count_;
      if (overlay_err_count_ == 1 || overlay_err_count_ % 300 == 0) {
        RCLCPP_WARN(get_logger(),
                    "overlay sendto %s:%u failed (#%u): %s",
                    overlay_host_.c_str(), overlay_port_,
                    overlay_err_count_, std::strerror(errno));
      }
    } else {
      overlay_err_count_ = 0;
    }
  }

  // ---- Control channel (PC → board) ---------------------------------

  void ctrl_rx_loop() {
    ctrl_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (ctrl_fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "ctrl-rx socket creation failed");
      return;
    }
    int one = 1;
    ::setsockopt(ctrl_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    timeval tv{1, 0};
    ::setsockopt(ctrl_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(kCtrlPort);
    if (::bind(ctrl_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      RCLCPP_ERROR(get_logger(), "ctrl-rx bind failed: %s", std::strerror(errno));
      return;
    }
    RCLCPP_INFO(get_logger(), "ctrl-rx listening on UDP :%u", kCtrlPort);

    uint8_t buf[16];
    while (running_.load(std::memory_order_relaxed)) {
      const ssize_t n = ::recv(ctrl_fd_, buf, sizeof(buf), 0);
      if (n < 6) continue;
      if (std::memcmp(buf, kCtrlMagic, 4) != 0) continue;
      const uint8_t gesture_id = buf[4];
      const uint8_t follow_cmd = buf[5];
      std::lock_guard<std::mutex> g(ctrl_mu_);
      ctrl_gesture_ = gesture_id;
      ctrl_gesture_fresh_ = true;
      if (follow_cmd == 1)      ctrl_follow_pending_ = std::optional<bool>(true);
      else if (follow_cmd == 2) ctrl_follow_pending_ = std::optional<bool>(false);
    }
  }

  // Agent follow-target receiver (active_track): the agent publishes the locked person's
  // normalized bbox; we keep only the latest and act on it from ctrl_tick (executor thread).
  void atgt_rx_loop() {
    atgt_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (atgt_fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "atgt-rx socket creation failed");
      return;
    }
    int one = 1;
    ::setsockopt(atgt_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    timeval tv{1, 0};
    ::setsockopt(atgt_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(kAgentTargetPort);
    if (::bind(atgt_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      RCLCPP_ERROR(get_logger(), "atgt-rx bind failed: %s", std::strerror(errno));
      return;
    }
    RCLCPP_INFO(get_logger(), "atgt-rx listening on UDP :%u", kAgentTargetPort);

    struct __attribute__((packed)) Pkt {
      uint32_t magic; uint16_t version; uint16_t flags; uint32_t track_id;
      float x1, y1, x2, y2;
    } p;
    while (running_.load(std::memory_order_relaxed)) {
      const ssize_t n = ::recv(atgt_fd_, &p, sizeof(p), 0);
      if (n < static_cast<ssize_t>(sizeof(p))) continue;
      if (p.magic != kAgentTargetMagic) continue;
      if (p.version != kAgentTargetVersion) {
        RCLCPP_WARN_ONCE(get_logger(), "ATGT version %u != %u — ignoring", p.version, kAgentTargetVersion);
        continue;
      }
      const bool locked = (p.flags & 0x1u) != 0;
      // Coords must be finite and normalized; a corrupt/foreign datagram must not steer the target.
      if (!std::isfinite(p.x1) || !std::isfinite(p.y1) || !std::isfinite(p.x2) || !std::isfinite(p.y2) ||
          p.x1 < 0.f || p.x1 > 1.f || p.y1 < 0.f || p.y1 > 1.f ||
          p.x2 < 0.f || p.x2 > 1.f || p.y2 < 0.f || p.y2 > 1.f) {
        RCLCPP_WARN_ONCE(get_logger(), "ATGT coords out of range — ignoring");
        continue;
      }
      const double cx = std::clamp(0.5 * (p.x1 + p.x2), 0.0, 1.0);
      const double cy = std::clamp(0.5 * (p.y1 + p.y2), 0.0, 1.0);
      std::lock_guard<std::mutex> g(atgt_mu_);
      atgt_locked_ = locked;
      atgt_cx_ = cx; atgt_cy_ = cy;
      atgt_fresh_ = true;
      atgt_rx_ = std::chrono::steady_clock::now();
    }
  }

  // Agent demo-state (DMOD) receiver: keep the latest demo_mode + arrival time; ctrl_tick turns
  // it into the engage permit with a freshness gate (fail closed if the agent stops broadcasting).
  void demo_rx_loop() {
    demo_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (demo_fd_ < 0) {
      RCLCPP_ERROR(get_logger(), "demo-rx socket creation failed");
      return;
    }
    int one = 1;
    ::setsockopt(demo_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    timeval tv{1, 0};
    ::setsockopt(demo_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family      = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port        = htons(kDemoStatePort);
    if (::bind(demo_fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
      RCLCPP_ERROR(get_logger(), "demo-rx bind failed: %s", std::strerror(errno));
      return;
    }
    RCLCPP_INFO(get_logger(), "demo-rx listening on UDP :%u", kDemoStatePort);

    // v2 superset layout; recv reads up to 12 B. A v1 broadcaster sends 8 B (force_offboard/reserved
    // stay zero from the {}-init) — version field drives which fields are valid, not the byte count.
    struct __attribute__((packed)) Pkt {
      uint32_t magic; uint16_t version; uint16_t demo_mode;
      uint16_t force_offboard; uint16_t reserved;
    };
    while (running_.load(std::memory_order_relaxed)) {
      Pkt p{};
      const ssize_t n = ::recv(demo_fd_, &p, sizeof(p), 0);
      if (n < 8) continue;                          // smaller than the v1 header → ignore
      if (p.magic != kDemoStateMagic) continue;
      bool fo = false;
      if (p.version == kDemoStateVersion) {
        // v1: demo_mode only; force_offboard stays false (fails closed for v1 agents)
      } else if (p.version == kDemoStateVersionV2) {
        if (n < 10) continue;                        // v2 must carry the force_offboard field
        fo = (p.force_offboard != 0);
      } else {
        RCLCPP_WARN_ONCE(get_logger(), "DMOD version %u unsupported — ignoring", p.version);
        continue;
      }
      if (p.demo_mode > 2) {   // 0=normal,1=hand_tilt,2=active_track
        RCLCPP_WARN_ONCE(get_logger(), "DMOD demo_mode %u out of range — ignoring", p.demo_mode);
        continue;
      }
      int new_mode;
      {
        std::lock_guard<std::mutex> g(demo_mu_);
        demo_mode_      = p.demo_mode;
        force_offboard_ = fo;
        demo_rx_        = std::chrono::steady_clock::now();
        have_demo_      = true;
        new_mode        = demo_mode_;
      }
      // demo-arbiter hook: on a demo change, publish the selection to a state file so the root
      // demo-arbiter (systemd path unit) starts/stops the matching setpoint-publisher stack. The
      // three demos (normal / hand_tilt / active_track) are mutually exclusive on /fmu/in/*.
      if (new_mode != last_written_demo_) {
        last_written_demo_ = new_mode;
        write_demo_mode_file(new_mode);
      }
    }
  }

  // Publish the selected demo to /run/rzv2h/demo_mode (atomic write+rename so the arbiter's
  // PathModified trigger only fires on a complete file). Best-effort — a failure just leaves the
  // arbiter on the previous mode (the graph guard is still the ultimate cross-publisher safety net).
  void write_demo_mode_file(int mode) {
    const char *s = (mode == 1) ? "hand_tilt" : (mode == 2) ? "active_track" : "normal";
    ::mkdir("/run/rzv2h", 0755);
    const char *tmp = "/run/rzv2h/.demo_mode.tmp";
    const int fd = ::open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
      RCLCPP_WARN(get_logger(), "demo_mode file open failed: %s", std::strerror(errno));
      return;
    }
    dprintf(fd, "%s\n", s);
    ::close(fd);
    if (::rename(tmp, "/run/rzv2h/demo_mode") != 0)
      RCLCPP_WARN(get_logger(), "demo_mode file rename failed: %s", std::strerror(errno));
    else
      RCLCPP_INFO(get_logger(), "demo_mode → %s (arbiter file updated)", s);
  }

  // Publish the engage permit (hand_tilt && fresh). Called from ctrl_tick.
  void publish_engage_permit() {
    bool permit = false;
    {
      std::lock_guard<std::mutex> g(demo_mu_);
      if (have_demo_) {
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - demo_rx_).count();
        permit = (demo_mode_ == kDemoHandTilt) && (age <= kDemoStaleMs);
      }
    }
    std_msgs::msg::Bool m;
    m.data = permit;
    pub_engage_permit_->publish(m);
  }

  // Publish the bench-arm permit (agent force_offboard && fresh DMOD). Fails closed: a stale DMOD,
  // a v1 agent, or a dead agent → false, so the controller can never keep a force-arm bypass alive
  // on a lost link. SAFETY: this is the only path that authorizes the bench arm/OFFBOARD bypass.
  void publish_force_offboard() {
    bool permit = false;
    {
      std::lock_guard<std::mutex> g(demo_mu_);
      if (have_demo_) {
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - demo_rx_).count();
        permit = force_offboard_ && (age <= kDemoStaleMs);
      }
    }
    std_msgs::msg::Bool m;
    m.data = permit;
    pub_force_offboard_->publish(m);
  }

  // Forward the bench-arm permit to PX4 as MAV_CMD_USER_1 (31010, param1=1) when force_offboard is
  // fresh. Lets the COM_FORCE_OF_ARM RC-into-OFFBOARD bypass work in EVERY demo (Commander gates its
  // 2 s freshness on receipt). Idempotent with hand_attitude's own send in the hand demo; no
  // motion/mode side-effect. force_offboard off / stale DMOD → no permit → stock arming.
  void publish_bench_permit() {
    bool permit = false;
    {
      std::lock_guard<std::mutex> g(demo_mu_);
      if (have_demo_) {
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::steady_clock::now() - demo_rx_).count();
        permit = force_offboard_ && (age <= kDemoStaleMs);
      }
    }
    if (!permit) return;
    px4_msgs::msg::VehicleCommand m;
    m.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
    m.command = 31010u;   // MAV_CMD_USER_1 — must match kRzvBenchArmPermitCmd in PX4 Commander.cpp
    m.param1 = 1.0f;
    m.target_system = 1;
    m.target_component = 1;
    m.source_system = sysid_;
    m.source_component = compid_;
    m.from_external = true;
    pub_cmd_->publish(m);
  }

  void ctrl_tick() {
    publish_engage_permit();
    publish_force_offboard();
    // Forward the bench-arm permit to PX4 at ~2 Hz (every 5th 10 Hz tick) so force-arm-into-OFFBOARD
    // works in EVERY demo, not just the hand demo (the arbiter stops hand_attitude otherwise).
    if (++permit_tick_div_ >= 5) { permit_tick_div_ = 0; publish_bench_permit(); }
    uint8_t gid;
    bool fresh;
    std::optional<bool> follow_pending;
    {
      std::lock_guard<std::mutex> g(ctrl_mu_);
      gid   = ctrl_gesture_;
      fresh = ctrl_gesture_fresh_;
      ctrl_gesture_fresh_ = false;  // consume — publish at most once per tick for fresh UDP input
      follow_pending = ctrl_follow_pending_;
      ctrl_follow_pending_.reset();
    }
    uint32_t tid;
    {
      std::lock_guard<std::mutex> g(tracks_mu_);
      tid = lock_.track_id;
    }

    if (fresh && gid != 0 && tid != 0) {
      rzv2h_hri_msgs::msg::GestureObservation m;
      m.header.stamp  = now();
      m.track_id      = tid;
      m.observation       = gid;
      m.confidence    = 1.0f;
      m.hold_frames   = 5;
      pub_gesture_->publish(m);
    }

    if (follow_pending.has_value()) {
      auto req = std::make_shared<SetFollowEnable::Request>();
      req->enable           = *follow_pending;
      req->capture_distance = *follow_pending;
      if (cli_follow_->service_is_ready()) {
        cli_follow_->async_send_request(req,
            [this](rclcpp::Client<SetFollowEnable>::SharedFuture fut) {
              try {
                auto res = fut.get();
                if (res && !res->success) {
                  RCLCPP_WARN(get_logger(),
                              "set_follow_enable failed: %s", res->message.c_str());
                }
              } catch (const std::exception& exc) {
                RCLCPP_WARN(get_logger(), "set_follow_enable exception: %s", exc.what());
              }
            });
      } else {
        RCLCPP_WARN(get_logger(),
                    "set_follow_enable not ready — follow=%d dropped",
                    static_cast<int>(*follow_pending));
      }
    }

    // Agent follow-target (active_track): map the latest locked bbox center to a track id and
    // drive the selector. Only act on a CHANGE (track id, or lock→clear) to avoid spamming the
    // service at the ATGT send rate.
    bool atgt_fresh; bool atgt_locked; double acx, acy; int64_t atgt_age_ms;
    {
      std::lock_guard<std::mutex> g(atgt_mu_);
      atgt_fresh = atgt_fresh_;
      atgt_locked = atgt_locked_;
      acx = atgt_cx_; acy = atgt_cy_;
      atgt_fresh_ = false;
      atgt_age_ms = atgt_rx_.time_since_epoch().count() == 0
          ? INT64_MAX
          : std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - atgt_rx_).count();
    }
    if (atgt_fresh && atgt_locked) {
      // Containment-only (radius<0): the locked bbox center must land inside its own track.
      const uint32_t tid = resolve_track_id(acx, acy, -1.0f);
      if (tid != 0 && tid != last_agent_tid_) {
        RCLCPP_INFO(get_logger(), "ATGT lock (%.3f,%.3f) — track_id=%u", acx, acy, tid);
        call_set_target(SetTargetSelection::Request::MODE_TRACK_ID, tid);
        last_agent_tid_ = tid;
      }
    } else if (last_agent_tid_ != 0 &&
               ((atgt_fresh && !atgt_locked) || atgt_age_ms > kAgentTargetStaleMs)) {
      // Explicit unlock, OR no ATGT within the stale window (a lost unlock datagram or a dead
      // agent) → clear the follow target so px4_follower stops chasing a stale lock.
      RCLCPP_INFO(get_logger(), "ATGT clear (%s) — clearing follow target",
                  atgt_fresh ? "unlock" : "stale");
      call_set_target(SetTargetSelection::Request::MODE_CLEAR, 0);
      last_agent_tid_ = 0;
    }
  }

  // ---- members --------------------------------------------------------

  uint16_t bind_port_;
  uint8_t  sysid_, compid_;
  int      frame_w_, frame_h_;
  std::string overlay_host_;
  uint16_t overlay_port_;
  std::string video_uri_, vendor_name_, model_name_;

  std::atomic<bool> running_{false};
  std::unique_ptr<MavlinkIO> mav_;
  std::thread mav_rx_thread_;
  std::thread ctrl_rx_thread_;
  std::thread atgt_rx_thread_;

  int overlay_fd_{-1};
  sockaddr_in overlay_addr_{};
  uint32_t overlay_err_count_{0};
  int ctrl_fd_{-1};
  int atgt_fd_{-1};

  std::mutex atgt_mu_;
  bool   atgt_fresh_{false};
  bool   atgt_locked_{false};
  double atgt_cx_{0.0}, atgt_cy_{0.0};
  std::chrono::steady_clock::time_point atgt_rx_{};  // last ATGT arrival (stale-timeout)
  uint32_t last_agent_tid_{0};   // last track id pushed from the agent path (0 = cleared)

  int        demo_fd_{-1};
  std::thread demo_rx_thread_;
  std::mutex  demo_mu_;
  bool        have_demo_{false};
  uint16_t    demo_mode_{0};
  bool        force_offboard_{false};   // latest agent force_offboard (DMOD v2); fail-closed via freshness
  int         last_written_demo_{-2};   // last demo_mode written to /run/rzv2h/demo_mode (arbiter hook)
  std::chrono::steady_clock::time_point demo_rx_{};

  std::mutex tracks_mu_;
  std::vector<Track2D> last_tracks_;
  LockState lock_;

  std::mutex ctrl_mu_;
  uint8_t ctrl_gesture_{0};
  bool ctrl_gesture_fresh_{false};
  std::optional<bool> ctrl_follow_pending_;

  // Auto-lock-on-arm state/config.
  bool        auto_lock_on_arm_{true};
  bool        auto_lock_person_on_arm_{false};  // person auto-lock on arm (active-track); default manual
  uint32_t    auto_lock_class_id_{0};
  std::string auto_lock_policy_{"highest_confidence"};
  bool        prev_armed_{false};   // last seen arm state (edge-detect the RC arm switch)
  bool        auto_locked_{false};      // true if a PERSON lock was auto-acquired on arm (selector)
  bool        hand_session_active_{false}; // RC hand-demo wait-for-best-hand session (armed+OFFBOARD)

  rclcpp::Subscription<Track2DArray>::SharedPtr sub_tracks_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr sub_locked_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr sub_vehicle_status_;
  rclcpp::Subscription<rzv2h_hri_msgs::msg::GestureObservation>::SharedPtr sub_gesture_;
  rclcpp::Publisher<rzv2h_hri_msgs::msg::GestureObservation>::SharedPtr pub_gesture_;
  rclcpp::Client<SetTargetSelection>::SharedPtr cli_set_target_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_engage_permit_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_force_offboard_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_cmd_;  // bench-arm permit → PX4
  int permit_tick_div_{0};   // decimates the 10 Hz ctrl_tick to ~2 Hz permit sends
  rclcpp::Client<SetFollowEnable>::SharedPtr    cli_follow_;

  rclcpp::TimerBase::SharedPtr timer_hb_, timer_ts_, timer_ovl_, timer_ctrl_;

  std::chrono::steady_clock::time_point boot_ms_origin_;
};

}  // namespace qgc_track_bridge

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<qgc_track_bridge::QgcTrackBridge>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
