#include "follower_node.hpp"

#include <chrono>
#include <cmath>
#include <limits>

namespace px4_follower {

namespace {

constexpr double kDeg2Rad = M_PI / 180.0;
const double kNan = std::numeric_limits<double>::quiet_NaN();

const char* state_name(State s) {
  switch (s) {
    case State::IDLE:      return "IDLE";
    case State::TAKEOFF:   return "TAKEOFF";
    case State::ENGAGE:    return "ENGAGE";
    case State::FOLLOW:    return "FOLLOW";
    case State::HOLD:      return "HOLD";
    case State::DISENGAGE: return "DISENGAGE";
  }
  return "?";
}

}  // namespace

FollowerNode::FollowerNode() : rclcpp::Node("px4_follower") {
  declare_parameters();
  load_parameters();

  // QoS: PX4's uxrce_dds_client uses RELIABLE on /fmu/in/* subscriptions, so our
  // publishers must also be RELIABLE to match. For /fmu/out/* the PX4 client
  // publishes RELIABLE, so BEST_EFFORT subscribers are compatible.
  rclcpp::QoS qos_be(rclcpp::KeepLast(5));
  qos_be.best_effort();
  rclcpp::QoS qos_pub(rclcpp::KeepLast(10));  // RELIABLE + VOLATILE (defaults)

  sub_target_ = create_subscription<rzv2h_perception_2d_msgs::msg::Track2D>(
      "/active_track/target", qos_be,
      std::bind(&FollowerNode::on_target, this, std::placeholders::_1));
  sub_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status", qos_be,
      std::bind(&FollowerNode::on_status, this, std::placeholders::_1));
  sub_local_pos_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position", qos_be,
      std::bind(&FollowerNode::on_local_position, this, std::placeholders::_1));
  sub_attitude_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
      "/fmu/out/vehicle_attitude", qos_be,
      std::bind(&FollowerNode::on_attitude, this, std::placeholders::_1));

  // Phase O3 — orbit overlay: gesture_classifier publishes RELIABLE so we
  // match QoS. Late-joining is fine; we latch the latest message and gate
  // by orbit_intent_max_age_ms_ in the tick.
  rclcpp::QoS qos_reliable(rclcpp::KeepLast(10));
  sub_gesture_ = create_subscription<rzv2h_hri_msgs::msg::GestureObservation>(
      "/perception/gestures", qos_reliable,
      std::bind(&FollowerNode::on_gesture, this, std::placeholders::_1));

  pub_offb_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", qos_pub);
  pub_traj_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", qos_pub);

  srv_enable_ = create_service<px4_follower::srv::SetFollowEnable>(
      "~/set_follow_enable",
      std::bind(&FollowerNode::on_set_enable, this,
                std::placeholders::_1, std::placeholders::_2));

  const auto period = std::chrono::duration<double>(1.0 / setpoint_rate_hz_);
  timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&FollowerNode::on_tick, this));

  state_entered_ = now();
  last_tick_ = now();

  RCLCPP_INFO(get_logger(),
              "px4_follower started: distance=%.1fm height=%.1fm rate=%.0fHz",
              desired_distance_m_, desired_height_m_, setpoint_rate_hz_);
}

void FollowerNode::declare_parameters() {
  declare_parameter<int>("camera.width", 640);
  declare_parameter<int>("camera.height", 480);
  declare_parameter<double>("camera.fx", 525.0);
  declare_parameter<double>("camera.fy", 525.0);
  declare_parameter<double>("camera.cx", 320.0);
  declare_parameter<double>("camera.cy", 240.0);

  declare_parameter<double>("camera_to_body.pitch_deg", 10.0);
  declare_parameter<double>("camera_to_body.yaw_deg", 0.0);
  declare_parameter<double>("camera_to_body.roll_deg", 0.0);

  declare_parameter<double>("target.assumed_height_m", 1.7);
  declare_parameter<double>("target.max_age_ms", 200.0);

  declare_parameter<double>("desired_distance_m", 10.0);
  declare_parameter<double>("desired_height_m", 7.0);
  declare_parameter<double>("desired_distance_m_min", 3.0);
  declare_parameter<double>("desired_distance_m_max", 30.0);
  declare_parameter<double>("desired_height_m_min", 2.0);
  declare_parameter<double>("desired_height_m_max", 30.0);

  declare_parameter<double>("forward.kp", 0.6);
  declare_parameter<double>("forward.ki", 0.05);
  declare_parameter<double>("forward.deadband_m", 0.5);
  declare_parameter<double>("forward.v_max", 5.0);
  declare_parameter<double>("forward.a_max", 2.0);

  declare_parameter<double>("yaw.kp", 1.2);
  declare_parameter<double>("yaw.ki", 0.0);
  declare_parameter<double>("yaw.deadband_rad", 0.035);
  declare_parameter<double>("yaw.rate_max_rad", 1.05);

  declare_parameter<double>("vertical.kp", 0.8);
  declare_parameter<double>("vertical.ki", 0.1);
  declare_parameter<double>("vertical.deadband_m", 0.3);
  declare_parameter<double>("vertical.v_max", 2.0);

  declare_parameter<double>("distance.lpf_tau_s", 0.3);
  declare_parameter<double>("distance.min_m", 1.0);
  declare_parameter<double>("distance.max_m", 30.0);

  // Distance estimation method.
  //   "height" — pinhole + pitch-corrected, depends on target.assumed_height_m.
  //   "ground" — flat-ground homography from bbox foot + drone altitude.
  //   "fused"  — ground when valid, else height fallback (recommended).
  declare_parameter<std::string>("distance.method", "fused");
  // Ground-homography preconditions.
  declare_parameter<double>("distance.ground_min_altitude_m", 1.0);
  declare_parameter<double>("distance.ground_min_foot_pitch_deg", 5.0);
  declare_parameter<double>("distance.ground_max_foot_frac", 0.95);

  declare_parameter<double>("target_loss_grace_s", 1.5);
  declare_parameter<double>("target_loss_disengage_s", 5.0);
  declare_parameter<double>("engage_ramp_s", 1.0);
  declare_parameter<double>("setpoint_rate_hz", 50.0);

  // Set false for indoor/no-GPS testing: skip xy_valid/v_xy_valid gate.
  // When false, yaw tracking works; forward velocity still commands but EKF2
  // may drift horizontally. Re-enable (true) for outdoor GPS flight.
  declare_parameter<bool>("require_xy_valid", true);

  // Indoor test mode (no GPS, no optical flow):
  //   true  — drop xy velocity command so mc_pos_control's _inputValid() check
  //           passes despite NaN xy velocity state. Setpoint becomes
  //           vel={NaN,NaN,vz}, acc={0,0,NaN}: drone yaws toward target,
  //           holds altitude, but does NOT command forward velocity. Used to
  //           verify the perception → DDS → PX4 chain end-to-end without GPS.
  //   false — full xy/yaw/altitude velocity command (default outdoor mode).
  // WARNING: indoor_test_mode=true does NOT auto-hold xy position; the drone
  // can drift in horizontal due to attitude noise. Pilot must keep RC ready.
  declare_parameter<bool>("indoor_test_mode", true);

  // Auto-takeoff: when true, entering OFFBOARD+armed near ground automatically
  // climbs to takeoff_altitude_m before engaging the follow state machine.
  // Requires enabled=true (call set_follow_enable) before or after arming.
  declare_parameter<bool>("auto_takeoff", false);
  declare_parameter<double>("takeoff_altitude_m", 2.5);
  declare_parameter<double>("takeoff_speed_m_s", 0.8);

  // Phase O3 — orbit overlay (driven by /perception/gestures ORBIT family).
  // Active only in FOLLOW state when the gesture's track_id matches the
  // currently-followed target. Adds tangential velocity (LEFT=CCW=+vy_body,
  // RIGHT=CW=-vy_body) and a vertical NED override (UP=climb, DOWN=descend).
  // ORBIT_UP is gated when the target bbox bottom approaches the frame edge.
  declare_parameter<double>("orbit.tangential_speed_mps", 0.6);
  declare_parameter<double>("orbit.climb_speed_mps", 0.3);
  declare_parameter<double>("orbit.descend_speed_mps", 0.3);
  declare_parameter<double>("orbit.bottom_edge_stop_norm", 0.85);
  declare_parameter<double>("orbit.intent_max_age_ms", 200.0);

  // Phase O3+ — orbit extensions.
  // freeze_forward: zero forward PI so drone holds position while still
  //   allowing lateral orbit motion. Requires indoor_test_mode=false.
  declare_parameter<bool>("freeze_forward", false);
  // yaw_as_orbit: map YAW_LEFT→ORBIT_LEFT and YAW_RIGHT→ORBIT_RIGHT so
  //   the easier YAW arm gesture drives lateral orbit.
  declare_parameter<bool>("yaw_as_orbit", false);
}

void FollowerNode::load_parameters() {
  intr_.width = static_cast<uint32_t>(get_parameter("camera.width").as_int());
  intr_.height = static_cast<uint32_t>(get_parameter("camera.height").as_int());
  intr_.fx = get_parameter("camera.fx").as_double();
  intr_.fy = get_parameter("camera.fy").as_double();
  intr_.cx = get_parameter("camera.cx").as_double();
  intr_.cy = get_parameter("camera.cy").as_double();

  mount_.pitch_rad = get_parameter("camera_to_body.pitch_deg").as_double() * kDeg2Rad;
  mount_.yaw_rad = get_parameter("camera_to_body.yaw_deg").as_double() * kDeg2Rad;
  mount_.roll_rad = get_parameter("camera_to_body.roll_deg").as_double() * kDeg2Rad;

  camera_ = std::make_unique<CameraModel>(intr_, mount_);

  assumed_height_m_ = get_parameter("target.assumed_height_m").as_double();
  target_max_age_ms_ = get_parameter("target.max_age_ms").as_double();
  desired_distance_m_ = get_parameter("desired_distance_m").as_double();
  desired_height_m_ = get_parameter("desired_height_m").as_double();
  desired_distance_min_ = get_parameter("desired_distance_m_min").as_double();
  desired_distance_max_ = get_parameter("desired_distance_m_max").as_double();
  desired_height_min_ = get_parameter("desired_height_m_min").as_double();
  desired_height_max_ = get_parameter("desired_height_m_max").as_double();

  PIGains gf{
      get_parameter("forward.kp").as_double(),
      get_parameter("forward.ki").as_double(),
      get_parameter("forward.deadband_m").as_double(),
      -get_parameter("forward.v_max").as_double(),
      get_parameter("forward.v_max").as_double(),
      -get_parameter("forward.v_max").as_double(),
      get_parameter("forward.v_max").as_double(),
  };
  forward_a_max_ = get_parameter("forward.a_max").as_double();
  pi_forward_ = std::make_unique<PIController>(gf);

  PIGains gy{
      get_parameter("yaw.kp").as_double(),
      get_parameter("yaw.ki").as_double(),
      get_parameter("yaw.deadband_rad").as_double(),
      -get_parameter("yaw.rate_max_rad").as_double(),
      get_parameter("yaw.rate_max_rad").as_double(),
      -get_parameter("yaw.rate_max_rad").as_double(),
      get_parameter("yaw.rate_max_rad").as_double(),
  };
  pi_yaw_ = std::make_unique<PIController>(gy);

  PIGains gv{
      get_parameter("vertical.kp").as_double(),
      get_parameter("vertical.ki").as_double(),
      get_parameter("vertical.deadband_m").as_double(),
      -get_parameter("vertical.v_max").as_double(),
      get_parameter("vertical.v_max").as_double(),
      -get_parameter("vertical.v_max").as_double(),
      get_parameter("vertical.v_max").as_double(),
  };
  pi_vertical_ = std::make_unique<PIController>(gv);

  dist_lpf_tau_s_ = get_parameter("distance.lpf_tau_s").as_double();
  dist_min_m_ = get_parameter("distance.min_m").as_double();
  dist_max_m_ = get_parameter("distance.max_m").as_double();
  distance_method_ = get_parameter("distance.method").as_string();
  if (distance_method_ != "height" && distance_method_ != "ground" &&
      distance_method_ != "fused") {
    RCLCPP_WARN(get_logger(),
                "distance.method='%s' unknown; falling back to 'fused'",
                distance_method_.c_str());
    distance_method_ = "fused";
  }
  ground_min_altitude_m_ =
      get_parameter("distance.ground_min_altitude_m").as_double();
  ground_min_foot_pitch_rad_ =
      get_parameter("distance.ground_min_foot_pitch_deg").as_double() * kDeg2Rad;
  ground_max_foot_frac_ =
      get_parameter("distance.ground_max_foot_frac").as_double();

  target_loss_grace_s_ = get_parameter("target_loss_grace_s").as_double();
  target_loss_disengage_s_ = get_parameter("target_loss_disengage_s").as_double();
  engage_ramp_s_ = get_parameter("engage_ramp_s").as_double();
  setpoint_rate_hz_ = get_parameter("setpoint_rate_hz").as_double();
  require_xy_valid_  = get_parameter("require_xy_valid").as_bool();
  indoor_test_mode_  = get_parameter("indoor_test_mode").as_bool();
  auto_takeoff_      = get_parameter("auto_takeoff").as_bool();
  takeoff_altitude_m_ = get_parameter("takeoff_altitude_m").as_double();
  takeoff_speed_m_s_  = get_parameter("takeoff_speed_m_s").as_double();

  orbit_tangential_speed_mps_  = get_parameter("orbit.tangential_speed_mps").as_double();
  orbit_climb_speed_mps_       = get_parameter("orbit.climb_speed_mps").as_double();
  orbit_descend_speed_mps_     = get_parameter("orbit.descend_speed_mps").as_double();
  orbit_bottom_edge_stop_norm_ = get_parameter("orbit.bottom_edge_stop_norm").as_double();
  orbit_intent_max_age_ms_     = get_parameter("orbit.intent_max_age_ms").as_double();
  freeze_forward_ = get_parameter("freeze_forward").as_bool();
  yaw_as_orbit_   = get_parameter("yaw_as_orbit").as_bool();
}

double FollowerNode::estimate_target_distance_m(
    const rzv2h_perception_2d_msgs::msg::Track2D& tgt) const {
  // Height-based: pinhole back-projection, then project the slant range onto
  // the horizontal ground plane using the camera mount pitch and the bbox
  // center vertical bearing.
  const double bbox_h_px = static_cast<double>(tgt.bbox_h);
  const double slant = bbox_distance_m(bbox_h_px, intr_.fy, assumed_height_m_);
  const double pitch_center_cam =
      camera_ ? camera_->bearing_pitch(tgt.bbox_cy_norm) : 0.0;
  const double pitch_center_total = mount_.pitch_rad + pitch_center_cam;
  const double d_height = horizontal_range_m(slant, pitch_center_total);

  // Ground homography: requires drone altitude estimate and a foot point that
  // is below the horizon and not truncated at the bottom of the frame.
  double d_ground = std::nan("");
  if (last_local_pos_) {
    // VehicleLocalPosition.z is down-positive in NED; height above origin
    // (taken as the takeoff/home ground level) is -z. EKF2 may flag this
    // invalid; gate on z_valid to avoid feeding garbage into the homography.
    const bool z_valid = last_local_pos_->z_valid;
    const double altitude_m = -static_cast<double>(last_local_pos_->z);

    const double bottom_y_px =
        static_cast<double>(tgt.bbox_y) + static_cast<double>(tgt.bbox_h);
    const double half_h = 0.5 * static_cast<double>(intr_.height);
    const double bottom_norm =
        half_h > 0.0 ? (bottom_y_px - intr_.cy) / half_h : 0.0;
    const double pitch_foot_cam =
        camera_ ? camera_->bearing_pitch(bottom_norm) : 0.0;
    const double pitch_foot_total = mount_.pitch_rad + pitch_foot_cam;

    const double frame_h = static_cast<double>(intr_.height);
    const bool foot_in_frame =
        frame_h > 0.0 && bottom_y_px < frame_h * ground_max_foot_frac_;

    if (z_valid && altitude_m > ground_min_altitude_m_ &&
        pitch_foot_total > ground_min_foot_pitch_rad_ && foot_in_frame) {
      d_ground = ground_range_from_foot_m(pitch_foot_total, altitude_m);
    }
  }

  if (distance_method_ == "ground") {
    return d_ground;
  }
  if (distance_method_ == "height") {
    return d_height;
  }
  // "fused" — prefer the geometry-based ground estimate, fall back to height.
  return std::isfinite(d_ground) ? d_ground : d_height;
}

void FollowerNode::on_target(const rzv2h_perception_2d_msgs::msg::Track2D::SharedPtr msg) {
  last_target_ = *msg;
  last_target_stamp_ = now();
  // Refresh the "real lock" stamp only on fresh detector hits, NOT on
  // tracker predictions. The grace timer below depends on this distinction.
  if (msg->track_id != 0 && !msg->is_predicted) {
    last_locked_target_stamp_ = last_target_stamp_;
  }

  // Log every detection so we can see the AI output in context with commands.
  // cx_norm: -1.0=left edge, 0=center, +1.0=right edge of frame.
  // bbox_h : bounding-box height in pixels — proxy for distance (taller = closer).
  // is_predicted=yes means tracker extrapolated (no fresh detection this frame).
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
      "[DET] id=%u  cx=%+.3f(%s)  bbox_h=%u px  predicted=%s  state=%s",
      msg->track_id,
      msg->bbox_cx_norm,
      msg->bbox_cx_norm > 0.05 ? "R" : (msg->bbox_cx_norm < -0.05 ? "L" : "C"),
      msg->bbox_h,
      msg->is_predicted ? "yes" : "no",
      state_name(state_));
}

void FollowerNode::on_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
  last_status_ = *msg;
}

void FollowerNode::on_local_position(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
  last_local_pos_ = *msg;
  current_yaw_rad_ = msg->heading;
}

void FollowerNode::on_attitude(const px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
  // Fallback for yaw if VehicleLocalPosition.heading is stale.
  // Quaternion in PX4 (w, x, y, z) ordering.
  const double w = msg->q[0];
  const double x = msg->q[1];
  const double y = msg->q[2];
  const double z = msg->q[3];
  // Yaw (heading) from quaternion in NED.
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);
  if (!last_local_pos_) {
    current_yaw_rad_ = yaw;
  }
}

void FollowerNode::on_gesture(const rzv2h_hri_msgs::msg::GestureObservation::SharedPtr msg) {
  // Latch the latest gesture; the tick computes the orbit overlay using
  // last_gesture_stamp_ to gate by age and last_target_ for track-id matching.
  last_gesture_ = *msg;
  last_gesture_stamp_ = now();
}

bool FollowerNode::orbit_overlay(const rclcpp::Time& t_now,
                                 double& vy_body_orbit,
                                 double& vz_ned_orbit,
                                 bool& block_climb) {
  vy_body_orbit = 0.0;
  vz_ned_orbit  = 0.0;
  block_climb   = false;
  if (!last_gesture_) return false;
  if (!last_target_)  return false;

  const double age_ms = (t_now - last_gesture_stamp_).seconds() * 1000.0;
  if (age_ms > orbit_intent_max_age_ms_) return false;

  // Only act when the gesture's track_id matches the currently followed
  // target. This is what keeps a bystander from steering the drone when
  // the active target is someone else.
  if (last_gesture_->track_id == 0) return false;
  if (last_gesture_->track_id != last_target_->track_id) return false;

  using G = rzv2h_hri_msgs::msg::GestureObservation;
  switch (last_gesture_->observation) {
    case G::OBS_RIGHT_FOREARM_ACROSS_CHEST:
      // CCW around target: drone slides image-RIGHT in body frame +
      // yaw-to-target is already provided by the existing yaw PI.
      vy_body_orbit = +orbit_tangential_speed_mps_;
      return true;
    case G::OBS_RIGHT_FOREARM_OUT:
      vy_body_orbit = -orbit_tangential_speed_mps_;
      return true;
    // YAW_LEFT/RIGHT remapped to lateral orbit when yaw_as_orbit=true.
    // The easier YAW arm pose drives the same CCW/CW orbit as ORBIT_LEFT/RIGHT.
    case G::OBS_LEFT_ARM_EXTENDED:
      if (!yaw_as_orbit_) return false;
      vy_body_orbit = +orbit_tangential_speed_mps_;
      return true;
    case G::OBS_RIGHT_ARM_EXTENDED:
      if (!yaw_as_orbit_) return false;
      vy_body_orbit = -orbit_tangential_speed_mps_;
      return true;
    case G::OBS_RIGHT_FOREARM_UP: {
      // Bottom-edge gate: when target bbox bottom approaches the frame edge
      // (bbox_cy_norm > threshold ≈ +0.85), climbing further would lose the
      // controller from the camera view. Hold altitude instead.
      // bbox_cy_norm: -1=top edge, 0=center, +1=bottom edge.
      const double cy = last_target_->bbox_cy_norm;
      if (cy > orbit_bottom_edge_stop_norm_) {
        block_climb = true;
        vz_ned_orbit = 0.0;
      } else {
        vz_ned_orbit = -orbit_climb_speed_mps_;  // NED: up is negative
      }
      return true;
    }
    case G::OBS_RIGHT_FOREARM_DOWN:
      vz_ned_orbit = +orbit_descend_speed_mps_;
      return true;
    case G::OBS_T_POSE:
      vy_body_orbit = 0.0;
      vz_ned_orbit  = 0.0;
      return true;
    default:
      return false;
  }
}

void FollowerNode::on_set_enable(
    const std::shared_ptr<px4_follower::srv::SetFollowEnable::Request> req,
    std::shared_ptr<px4_follower::srv::SetFollowEnable::Response> res) {
  // 0.0 (the ROS message default) means "keep current value".
  if (std::isfinite(req->desired_distance_m) && req->desired_distance_m > 0.0) {
    if (req->desired_distance_m < desired_distance_min_ ||
        req->desired_distance_m > desired_distance_max_) {
      res->success = false;
      res->message = "desired_distance_m out of allowed range";
      return;
    }
    desired_distance_m_ = req->desired_distance_m;
  }
  if (std::isfinite(req->desired_height_m) && req->desired_height_m > 0.0) {
    if (req->desired_height_m < desired_height_min_ ||
        req->desired_height_m > desired_height_max_) {
      res->success = false;
      res->message = "desired_height_m out of allowed range";
      return;
    }
    desired_height_m_ = req->desired_height_m;
  }
  enabled_ = req->enable;
  pending_capture_ = req->enable && req->capture_distance;
  if (!req->enable) {
    transition_to(State::IDLE);
    pi_forward_->reset();
    pi_yaw_->reset();
    pi_vertical_->reset();
    dist_lpf_init_ = false;
    last_vx_body_cmd_ = 0.0;
  }
  res->success = true;
  res->message = req->enable ? "follower enabled" : "follower disabled";
  RCLCPP_INFO(get_logger(),
              "set_follow_enable: enable=%d distance=%.1fm height=%.1fm capture=%d",
              req->enable, desired_distance_m_, desired_height_m_,
              req->capture_distance);
}

bool FollowerNode::target_fresh(const rclcpp::Time& now) const {
  if (!last_target_) return false;
  const double age_ms = (now - last_target_stamp_).seconds() * 1e3;
  return age_ms <= target_max_age_ms_;
}

bool FollowerNode::state_ok_for_setpoint() const {
  if (!last_status_) return false;
  if (last_status_->nav_state != px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
    return false;
  }
  if (!last_local_pos_) return false;
  if (require_xy_valid_) {
    if (!last_local_pos_->xy_valid || !last_local_pos_->v_xy_valid) return false;
  }
  // z_valid not required: altitude hold uses velocity[2]=0 (not absolute position Z).
  return true;
}

void FollowerNode::transition_to(State next) {
  if (next != state_) {
    RCLCPP_INFO(get_logger(), "state %s -> %s", state_name(state_), state_name(next));
    state_ = next;
    state_entered_ = now();
  }
}

bool FollowerNode::is_armed() const {
  if (!last_status_) return false;
  return last_status_->arming_state ==
         px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED;
}

bool FollowerNode::is_on_ground() const {
  // NED z-down: on ground → z ≈ 0, altitude = -z.
  if (!last_local_pos_) return true;  // assume ground if no data
  return (-last_local_pos_->z) < 0.5;
}

void FollowerNode::publish_climb_setpoint(double vz_ned) {
  px4_msgs::msg::TrajectorySetpoint m;
  m.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  m.position = {static_cast<float>(kNan), static_cast<float>(kNan),
                static_cast<float>(kNan)};
  m.jerk     = {static_cast<float>(kNan), static_cast<float>(kNan),
                static_cast<float>(kNan)};
  m.yaw      = static_cast<float>(kNan);
  m.yawspeed = 0.0f;
  if (indoor_test_mode_) {
    m.velocity     = {static_cast<float>(kNan), static_cast<float>(kNan),
                      static_cast<float>(vz_ned)};
    m.acceleration = {0.0f, 0.0f, static_cast<float>(kNan)};
  } else {
    m.velocity     = {0.0f, 0.0f, static_cast<float>(vz_ned)};
    m.acceleration = {static_cast<float>(kNan), static_cast<float>(kNan),
                      static_cast<float>(kNan)};
  }
  pub_traj_->publish(m);
}

void FollowerNode::publish_heartbeat(bool enable_position, bool enable_velocity,
                                     bool enable_acceleration) {
  px4_msgs::msg::OffboardControlMode m;
  m.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  m.position = enable_position;
  m.velocity = enable_velocity;
  m.acceleration = enable_acceleration;
  m.attitude = false;
  m.body_rate = false;
  m.thrust_and_torque = false;
  m.direct_actuator = false;
  pub_offb_->publish(m);
}

void FollowerNode::publish_setpoint(double vx_ned, double vy_ned, double yaw_rate,
                                    bool hold_altitude,
                                    double vz_ned_override, bool override_vz) {
  px4_msgs::msg::TrajectorySetpoint m;
  m.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  m.position = {static_cast<float>(kNan), static_cast<float>(kNan),
                static_cast<float>(kNan)};
  m.jerk = {static_cast<float>(kNan), static_cast<float>(kNan),
            static_cast<float>(kNan)};
  m.yaw = static_cast<float>(kNan);
  m.yawspeed = static_cast<float>(yaw_rate);

  // vz: orbit override > hold-altitude > free (NaN).
  const float vz_cmd = override_vz
      ? static_cast<float>(vz_ned_override)
      : (hold_altitude ? 0.0f : static_cast<float>(kNan));

  if (indoor_test_mode_) {
    // Indoor / no-GPS: EKF2 has NaN xy velocity state (no GPS, no optical
    // flow). PositionControl::_inputValid() requires _vel(i) finite when
    // vel_sp(i) is finite. Workaround: leave vel xy NaN and command zero
    // horizontal acceleration so each axis still has a setpoint (the "every
    // axis needs some setpoint" check) without referencing the NaN vel state.
    m.velocity = {static_cast<float>(kNan), static_cast<float>(kNan), vz_cmd};
    m.acceleration = {0.0f, 0.0f, static_cast<float>(kNan)};
  } else {
    // Outdoor / GPS available: full velocity-only mode.
    m.velocity = {static_cast<float>(vx_ned), static_cast<float>(vy_ned), vz_cmd};
    m.acceleration = {static_cast<float>(kNan), static_cast<float>(kNan),
                      static_cast<float>(kNan)};
  }
  pub_traj_->publish(m);
}

void FollowerNode::on_tick() {
  const auto t_now = now();
  const double dt = (last_tick_.nanoseconds() == 0)
                        ? (1.0 / setpoint_rate_hz_)
                        : (t_now - last_tick_).seconds();
  last_tick_ = t_now;

  // Always publish heartbeat unless we are in DISENGAGE.
  //   Outdoor (indoor_test_mode_=false): velocity-only — position=false avoids
  //     mc_pos_control rejecting setpoint as "invalid" when position[0/1]=NaN.
  //   Indoor  (indoor_test_mode_=true):  velocity (z) + acceleration (xy=0) —
  //     declares acceleration so PX4 accepts the acc xy=0 component used to
  //     bypass the NaN xy velocity state check.
  if (state_ != State::DISENGAGE) {
    publish_heartbeat(/*position=*/false, /*velocity=*/true,
                      /*acceleration=*/indoor_test_mode_);
  }

  // Top-level state machine entry.
  const bool enabled = enabled_.load();
  const bool fresh = target_fresh(t_now);
  const bool target_locked =
      fresh && last_target_->track_id != 0 && !last_target_->is_predicted;
  const bool ok = state_ok_for_setpoint();

  switch (state_) {
    case State::IDLE: {
      // Hold zero velocity, hold-altitude only if we have a valid local pos.
      if (ok) {
        publish_setpoint(0.0, 0.0, 0.0, /*hold_altitude=*/true);
      }
      // Auto-takeoff: if enabled + armed + OFFBOARD + near ground → climb.
      if (auto_takeoff_ && enabled && is_armed() && ok && is_on_ground()) {
        transition_to(State::TAKEOFF);
        break;
      }
      // Status log every 2 s so you can see why IDLE isn't transitioning to ENGAGE.
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "[IDLE] offboard=%s  enabled=%s  target_locked=%s  "
          "fresh=%s  armed=%s  on_ground=%s  nav_state=%u",
          ok ? "yes" : "no",
          enabled ? "yes" : "no",
          target_locked ? "yes" : "no",
          fresh ? "yes" : "no",
          is_armed() ? "yes" : "no",
          is_on_ground() ? "yes" : "no",
          last_status_ ? last_status_->nav_state : 255u);
      if (enabled && target_locked && ok) {
        // Capture the current measured distance as the target distance at
        // engage time, if requested via /set_follow_enable.capture_distance.
        if (pending_capture_.exchange(false)) {
          const double dist_raw = estimate_target_distance_m(*last_target_);
          if (std::isfinite(dist_raw)) {
            const double dist_m = std::clamp(dist_raw, dist_min_m_, dist_max_m_);
            const double clamped =
                std::clamp(dist_m, desired_distance_min_, desired_distance_max_);
            desired_distance_m_ = clamped;
            RCLCPP_INFO(get_logger(),
                        "captured initial distance=%.2fm (method=%s, raw=%.2f, clamped=%.2f)",
                        dist_m, distance_method_.c_str(), dist_raw, clamped);
          } else {
            RCLCPP_WARN(get_logger(),
                        "capture_distance requested but estimate (method=%s, bbox_h=%u) "
                        "was non-finite; keeping desired_distance_m=%.1f",
                        distance_method_.c_str(), last_target_->bbox_h,
                        desired_distance_m_);
          }
        }
        transition_to(State::ENGAGE);
        pi_forward_->reset();
        pi_yaw_->reset();
        pi_vertical_->reset();
        dist_lpf_init_ = false;
        last_vx_body_cmd_ = 0.0;
      }
      break;
    }

    case State::TAKEOFF: {
      // Keep publishing heartbeat (velocity + optional acceleration for indoor).
      publish_heartbeat(/*position=*/false, /*velocity=*/true,
                        /*acceleration=*/indoor_test_mode_);

      if (!enabled || !is_armed() || !ok) {
        // Disarmed, disabled, or lost OFFBOARD — abort climb.
        transition_to(State::IDLE);
        break;
      }
      const double alt = last_local_pos_ ? -last_local_pos_->z : 0.0;
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
          "[TAKEOFF] alt=%.2fm / %.2fm  vz=%.1fm/s",
          alt, takeoff_altitude_m_, takeoff_speed_m_s_);
      if (alt >= takeoff_altitude_m_) {
        RCLCPP_INFO(get_logger(),
                    "[TAKEOFF] target altitude %.1fm reached — hovering",
                    takeoff_altitude_m_);
        transition_to(State::IDLE);
        break;
      }
      // Climb: negative vz in NED = upward.
      publish_climb_setpoint(-takeoff_speed_m_s_);
      break;
    }

    case State::ENGAGE:
    case State::FOLLOW: {
      if (!enabled) {
        transition_to(State::IDLE);
        break;
      }
      if (!ok) {
        // Lost OFFBOARD mode or position estimate — drop to IDLE; don't fight pilot.
        transition_to(State::IDLE);
        break;
      }
      if (!target_locked) {
        // Grace period: stay in FOLLOW for a short window so a
        // brief detection drop or predicted-only frame doesn't immediately
        // collapse the state machine. Stop motion (vx=yaw=0) while we wait,
        // hold altitude. After target_loss_grace_s_ elapse, drop to HOLD.
        // Use last_locked_target_stamp_ — NOT last_target_stamp_ — so a
        // tracker that keeps publishing predicted-only frames cannot keep
        // resetting the timer.
        const double since = (t_now - last_locked_target_stamp_).seconds();
        // Reset slew memory + PI integrators so when we re-acquire the slew
        // limiter doesn't ramp from the stale pre-loss vx.
        last_vx_body_cmd_ = 0.0;
        if (since > target_loss_grace_s_) {
          pi_forward_->reset();
          pi_yaw_->reset();
          transition_to(State::HOLD);
          publish_setpoint(0.0, 0.0, 0.0, /*hold_altitude=*/true);
          break;
        }
        publish_setpoint(0.0, 0.0, 0.0, /*hold_altitude=*/true);
        break;
      }

      // Horizontal ground-projected distance to the target. See
      // estimate_target_distance_m() for the geometry (height vs ground-plane
      // homography vs fused). NaN falls back to the min clamp so the PI loop
      // sees a definite value (and the deadband keeps it quiet near it).
      const double dist_raw = estimate_target_distance_m(*last_target_);
      double dist_m;
      if (!std::isfinite(dist_raw)) {
        dist_m = dist_min_m_;
      } else {
        dist_m = std::clamp(dist_raw, dist_min_m_, dist_max_m_);
      }
      if (!dist_lpf_init_) {
        dist_lpf_state_ = dist_m;
        dist_lpf_init_ = true;
      } else {
        dist_lpf_state_ = lpf_update(dist_lpf_state_, dist_m, dt, dist_lpf_tau_s_);
      }

      // Errors.
      const double dist_err = dist_lpf_state_ - desired_distance_m_;
      const double yaw_cam = camera_->bearing_yaw(last_target_->bbox_cx_norm);
      const double yaw_err = camera_->body_frame_yaw(yaw_cam);
      const double height_now = -last_local_pos_->z;
      const double height_err = height_now - desired_height_m_;

      // PI outputs. Altitude is held by position-Z in TrajectorySetpoint
      // (mixed-mode), so the vertical PI is unused at runtime — height_err
      // and the vertical limits are still surfaced through parameters for
      // diagnostics and a future axis-velocity mode.
      (void)height_err;
      double v_forward = pi_forward_->step(dist_err, dt);
      double yaw_rate = pi_yaw_->step(yaw_err, dt);

      // ENGAGE smoothing ramp.
      if (state_ == State::ENGAGE) {
        const double ramp =
            std::clamp((t_now - state_entered_).seconds() / std::max(engage_ramp_s_, 1e-3),
                       0.0, 1.0);
        v_forward *= ramp;
        yaw_rate *= ramp;
        if (ramp >= 1.0) {
          transition_to(State::FOLLOW);
        }
      }

      // Forward acceleration limit.
      v_forward = slew(last_vx_body_cmd_, v_forward, forward_a_max_, dt);
      last_vx_body_cmd_ = v_forward;

      // Phase O3 — orbit overlay from /perception/gestures.
      double vy_body_orbit = 0.0;
      double vz_ned_orbit  = 0.0;
      bool   block_climb   = false;
      const bool orbit_active =
          orbit_overlay(t_now, vy_body_orbit, vz_ned_orbit, block_climb);

      // freeze_forward: zero the PI forward output while keeping orbit lateral.
      // Use with indoor_test_mode=false so vy (orbit) still reaches PX4.
      if (freeze_forward_) v_forward = 0.0;

      // Body -> NED rotation. Lateral body velocity comes from the orbit
      // overlay (zero when no orbit gesture is active).
      const Vec2 v_ned = body_to_ned_xy(v_forward, vy_body_orbit, current_yaw_rad_);

      // ── Trace: AI detection → controller → PX4 command ─────────────────────
      // Three lines printed together every 200 ms so you can read the full chain
      // at a glance in journalctl / ros2 topic echo.
      //
      //  [CTRL] — what the controller computed from the detection
      //    cx    : human horizontal position in frame (-1=left, 0=center, +1=right)
      //    yaw_err : angular error between camera axis and human  → drives yaw
      //    dist    : estimated distance (lpf-filtered) and setpoint error → drives vx
      //    yaw_rate: PI output for yaw  [rad/s]  (positive = turn right / CW)
      //    vx_body : PI output for forward speed  [m/s]  (positive = fly toward target)
      //
      //  [→PX4] — TrajectorySetpoint actually queued to /fmu/in/trajectory_setpoint
      //    vx_ned, vy_ned: NED frame velocity after body→NED rotation [m/s]
      //    yaw_rate: same as above (already in NED/body-Z convention)
      //    heading : current drone yaw [°] used for the body→NED rotation
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
          "[CTRL] cx=%+.3f(%s)  yaw_err=%+.1f°  dist=%.1fm(des=%.1f err=%+.1f)  "
          "yaw_rate=%+.2f°/s  vx_body=%+.2fm/s",
          last_target_->bbox_cx_norm,
          last_target_->bbox_cx_norm > 0.05 ? "R" : (last_target_->bbox_cx_norm < -0.05 ? "L" : "C"),
          yaw_err * 180.0 / M_PI,
          dist_lpf_state_, desired_distance_m_, dist_err,
          yaw_rate * 180.0 / M_PI,
          v_forward);
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
          "[→PX4] vx_ned=%+.2f  vy_ned=%+.2f  yaw_rate=%+.2f°/s  heading=%.1f°  state=%s",
          v_ned.x, v_ned.y,
          yaw_rate * 180.0 / M_PI,
          current_yaw_rad_ * 180.0 / M_PI,
          state_name(state_));

      // When orbit_active and vz override is non-zero, publish vz override;
      // otherwise hold altitude. block_climb (ORBIT_UP at frame bottom edge)
      // is logged so the user gets visible feedback that climb is intentionally
      // suppressed for framing safety.
      if (orbit_active) {
        const bool override_vz = (vz_ned_orbit != 0.0) || block_climb;
        if (block_climb) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 500,
              "[ORBIT] climb blocked — target near frame bottom (cy=%.2f > %.2f)",
              last_target_->bbox_cy_norm, orbit_bottom_edge_stop_norm_);
        }
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
            "[ORBIT] gesture=%u  vy_body=%+.2f  vz_ned=%+.2f  block_climb=%s",
            static_cast<unsigned>(last_gesture_->observation),
            vy_body_orbit, vz_ned_orbit, block_climb ? "yes" : "no");
        publish_setpoint(v_ned.x, v_ned.y, yaw_rate, /*hold_altitude=*/true,
                         vz_ned_orbit, override_vz);
      } else {
        publish_setpoint(v_ned.x, v_ned.y, yaw_rate, /*hold_altitude=*/true);
      }
      break;
    }

    case State::HOLD: {
      if (!enabled || !ok) {
        transition_to(State::IDLE);
        break;
      }
      if (target_locked) {
        // Reset distance LPF + slew memory on reacquire so a stale pre-loss
        // distance doesn't bias the first FOLLOW tick.
        dist_lpf_init_ = false;
        last_vx_body_cmd_ = 0.0;
        transition_to(State::FOLLOW);
        break;
      }
      const double held_s = (t_now - state_entered_).seconds();
      // Show countdown so you can see the hold→disengage progress.
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
          "[HOLD] target lost for %.1fs / %.1fs before DISENGAGE  "
          "(fresh=%s predicted=%s)",
          held_s, target_loss_disengage_s_,
          fresh ? "yes" : "no",
          (last_target_ && last_target_->is_predicted) ? "yes" : "no");
      if (held_s > target_loss_disengage_s_) {
        RCLCPP_WARN(get_logger(),
                    "target lost > %.1fs; disengaging (PX4 will fall back per COM_OBL_RC_ACT)",
                    target_loss_disengage_s_);
        transition_to(State::DISENGAGE);
        break;
      }
      publish_setpoint(0.0, 0.0, 0.0, /*hold_altitude=*/true);
      break;
    }

    case State::DISENGAGE: {
      // Stop publishing entirely (heartbeat suppressed above). Wait for re-enable.
      if (enabled && target_locked && ok) {
        transition_to(State::ENGAGE);
        pi_forward_->reset();
        pi_yaw_->reset();
        pi_vertical_->reset();
        dist_lpf_init_ = false;
        last_vx_body_cmd_ = 0.0;
      } else if (!enabled) {
        transition_to(State::IDLE);
      } else if (!ok) {
        // Drone left OFFBOARD (failsafe or pilot override). Resume heartbeat
        // publishing in IDLE so PX4 can accept the next OFFBOARD switch attempt.
        // Without this, DISENGAGE with enabled=true and no offboard mode is a
        // deadlock: no heartbeats → can't switch to offboard → never recovers.
        transition_to(State::IDLE);
      }
      break;
    }
  }
}

}  // namespace px4_follower
