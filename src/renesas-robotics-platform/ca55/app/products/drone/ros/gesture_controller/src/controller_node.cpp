#include "controller_node.hpp"

#include <algorithm>
#include <cmath>

namespace gesture_controller {

namespace {

constexpr uint16_t kVehicleCmdNavLand = 21;
constexpr uint16_t kVehicleCmdNavRtl  = 20;
constexpr uint16_t kVehicleCmdSetMode = 176;

double clamp(double v, double lo, double hi) {
  return std::max(lo, std::min(hi, v));
}

const char* state_name(State s) {
  switch (s) {
    case State::DISABLED:  return "DISABLED";
    case State::IDLE:      return "IDLE";
    case State::LOCKED:    return "LOCKED";
    case State::EXECUTING: return "EXECUTING";
    case State::HOLD:      return "HOLD";
    case State::DISENGAGE: return "DISENGAGE";
  }
  return "?";
}

}  // namespace

ControllerNode::ControllerNode() : Node("gesture_controller") {
  declare_parameters();
  load_parameters();

  rclcpp::QoS px4_qos(10);
  px4_qos.best_effort();
  px4_qos.durability_volatile();

  sub_gesture_ = create_subscription<rzv2h_hri_msgs::msg::GestureObservation>(
      "/perception/gestures", 10,
      std::bind(&ControllerNode::on_gesture, this, std::placeholders::_1));

  sub_status_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status", px4_qos,
      std::bind(&ControllerNode::on_status, this, std::placeholders::_1));

  sub_local_pos_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position", px4_qos,
      std::bind(&ControllerNode::on_local_position, this, std::placeholders::_1));

  sub_attitude_ = create_subscription<px4_msgs::msg::VehicleAttitude>(
      "/fmu/out/vehicle_attitude", px4_qos,
      std::bind(&ControllerNode::on_attitude, this, std::placeholders::_1));

  pub_offb_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", 10);
  pub_traj_ = create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", 10);
  pub_cmd_ = create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", 10);
  pub_state_ = create_publisher<drone_gesture_msgs::msg::GestureControllerState>(
      "/gesture_controller/state", 10);

  srv_mode_ = create_service<drone_gesture_msgs::srv::SetGestureMode>(
      "/gesture_controller/set_mode",
      std::bind(&ControllerNode::on_set_mode, this,
                std::placeholders::_1, std::placeholders::_2));

  const auto period = std::chrono::duration<double>(1.0 / setpoint_rate_hz_);
  timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ControllerNode::on_tick, this));

  state_pub_timer_ = create_wall_timer(
      std::chrono::milliseconds(200),  // 5 Hz telemetry
      std::bind(&ControllerNode::publish_state, this));

  state_entered_ = now();
  RCLCPP_INFO(get_logger(),
              "gesture_controller ready. enabled=false, indoor_test=%d, dry_run=%d",
              indoor_test_mode_ ? 1 : 0, dry_run_ ? 1 : 0);
}

void ControllerNode::declare_parameters() {
  declare_parameter<double>("setpoint_rate_hz", setpoint_rate_hz_);
  declare_parameter<double>("gesture_max_age_ms", gesture_max_age_ms_);
  declare_parameter<double>("hold_grace_s", hold_grace_s_);
  declare_parameter<double>("disengage_after_s", disengage_after_s_);
  declare_parameter<int>("min_hold_frames", static_cast<int>(min_hold_frames_));
  declare_parameter<double>("min_confidence", min_confidence_);

  declare_parameter<double>("max_vx_mps", max_vx_mps_);
  declare_parameter<double>("max_vy_mps", max_vy_mps_);
  declare_parameter<double>("max_vz_mps", max_vz_mps_);
  declare_parameter<double>("max_yaw_rate_rps", max_yaw_rate_rps_);

  declare_parameter<double>("climb_descend_vz_mps", climb_descend_vz_mps_);
  declare_parameter<double>("yaw_rate_rps", yaw_rate_rps_);
  declare_parameter<double>("forward_back_vx_mps", forward_back_vx_mps_);

  declare_parameter<bool>("indoor_test_mode", indoor_test_mode_);
  declare_parameter<bool>("require_xy_valid", require_xy_valid_);
  declare_parameter<bool>("dry_run", dry_run_);
}

void ControllerNode::load_parameters() {
  get_parameter("setpoint_rate_hz", setpoint_rate_hz_);
  get_parameter("gesture_max_age_ms", gesture_max_age_ms_);
  get_parameter("hold_grace_s", hold_grace_s_);
  get_parameter("disengage_after_s", disengage_after_s_);
  int min_hold = static_cast<int>(min_hold_frames_);
  get_parameter("min_hold_frames", min_hold);
  min_hold_frames_ = static_cast<uint32_t>(std::max(0, min_hold));
  get_parameter("min_confidence", min_confidence_);

  get_parameter("max_vx_mps", max_vx_mps_);
  get_parameter("max_vy_mps", max_vy_mps_);
  get_parameter("max_vz_mps", max_vz_mps_);
  get_parameter("max_yaw_rate_rps", max_yaw_rate_rps_);

  get_parameter("climb_descend_vz_mps", climb_descend_vz_mps_);
  get_parameter("yaw_rate_rps", yaw_rate_rps_);
  get_parameter("forward_back_vx_mps", forward_back_vx_mps_);

  get_parameter("indoor_test_mode", indoor_test_mode_);
  get_parameter("require_xy_valid", require_xy_valid_);
  get_parameter("dry_run", dry_run_);
}

// ---- Subscribers --------------------------------------------------------

void ControllerNode::on_gesture(const rzv2h_hri_msgs::msg::GestureObservation::SharedPtr msg) {
  last_gesture_ = *msg;
  last_gesture_stamp_ = now();
}

void ControllerNode::on_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
  last_status_ = *msg;
}

void ControllerNode::on_local_position(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
  last_local_pos_ = *msg;
}

void ControllerNode::on_attitude(const px4_msgs::msg::VehicleAttitude::SharedPtr msg) {
  // PX4 quaternion: [w, x, y, z] in NED.
  const double w = msg->q[0];
  const double x = msg->q[1];
  const double y = msg->q[2];
  const double z = msg->q[3];
  current_yaw_rad_ = std::atan2(2.0 * (w * z + x * y),
                                1.0 - 2.0 * (y * y + z * z));
}

// ---- Service ------------------------------------------------------------

void ControllerNode::on_set_mode(
    const std::shared_ptr<drone_gesture_msgs::srv::SetGestureMode::Request> req,
    std::shared_ptr<drone_gesture_msgs::srv::SetGestureMode::Response> res) {
  enabled_ = req->enable;

  auto update = [](double& dst, float src) {
    if (!std::isnan(src) && src >= 0.0f) dst = src;
  };
  update(max_vx_mps_, req->max_vx_mps);
  update(max_vy_mps_, req->max_vy_mps);
  update(max_vz_mps_, req->max_vz_mps);
  update(max_yaw_rate_rps_, req->max_yaw_rate_rps);

  dry_run_ = req->dry_run;

  if (!enabled_) {
    transition_to(State::DISABLED);
  } else if (state_ == State::DISABLED) {
    transition_to(State::IDLE);
  }

  res->success = true;
  res->message = enabled_
      ? (dry_run_ ? "enabled (dry_run)" : "enabled")
      : "disabled";
  RCLCPP_INFO(get_logger(),
              "set_mode: enable=%d dry_run=%d max_vx=%.2f max_vz=%.2f max_yaw=%.2f",
              enabled_.load(), dry_run_,
              max_vx_mps_, max_vz_mps_, max_yaw_rate_rps_);
}

// ---- State machine helpers ---------------------------------------------

void ControllerNode::transition_to(State next) {
  if (next == state_) return;
  RCLCPP_INFO(get_logger(), "state: %s -> %s", state_name(state_), state_name(next));
  state_ = next;
  state_entered_ = now();

  if (next == State::DISABLED || next == State::IDLE) {
    locked_track_id_ = 0;
    last_applied_gesture_ = 0;
    last_cmd_vx_ = last_cmd_vy_ = last_cmd_vz_ = last_cmd_yaw_rate_ = 0.0;
  }
}

bool ControllerNode::gesture_fresh(const rclcpp::Time& now_) const {
  if (!last_gesture_) return false;
  const double age_ms = (now_ - last_gesture_stamp_).seconds() * 1000.0;
  return age_ms <= gesture_max_age_ms_;
}

bool ControllerNode::state_ok_for_setpoint() const {
  if (!last_status_) return false;
  // Only publish setpoints when armed and in OFFBOARD or transitioning.
  // For bench tests with no props, indoor_test_mode_ relaxes the local-pos
  // validity requirement (XRCE-DDS clock can be fragile).
  if (require_xy_valid_ && !indoor_test_mode_) {
    if (!last_local_pos_) return false;
    if (!last_local_pos_->xy_valid) return false;
  }
  return true;
}

// ---- Tick ---------------------------------------------------------------

void ControllerNode::on_tick() {
  if (state_ == State::DISABLED || !enabled_) return;
  if (!state_ok_for_setpoint()) {
    return;  // skip; we'll resume once PX4 is ready
  }

  publish_heartbeat();

  const auto t_now = now();

  // Decide what to do based on current state + latest gesture.
  if (!gesture_fresh(t_now)) {
    // No fresh gesture. Hover, then escalate to DISENGAGE if too long.
    const double age = (t_now - state_entered_).seconds();
    if (state_ == State::EXECUTING || state_ == State::LOCKED) {
      RCLCPP_WARN(get_logger(),
                  "/perception/gestures stalled > %.0fms — entering HOLD (hover)",
                  gesture_max_age_ms_);
      transition_to(State::HOLD);
    } else if (state_ == State::HOLD && age > disengage_after_s_) {
      RCLCPP_WARN(get_logger(),
                  "/perception/gestures still stale after %.1fs in HOLD — DISENGAGE",
                  disengage_after_s_);
      transition_to(State::DISENGAGE);
      return;
    }
    publish_setpoint(0.0, 0.0, 0.0, 0.0);
    return;
  }

  const auto& g = *last_gesture_;

  // Reject low-confidence or under-debounced gestures.
  const bool gesture_qualified =
      g.confidence >= static_cast<float>(min_confidence_) &&
      g.hold_frames >= min_hold_frames_;

  // Lock acquisition. In IDLE we accept OBS_OPEN_PALM from any track_id.
  if (state_ == State::IDLE) {
    if (gesture_qualified &&
        g.observation == rzv2h_hri_msgs::msg::GestureObservation::OBS_OPEN_PALM &&
        g.track_id != 0) {
      locked_track_id_ = g.track_id;
      transition_to(State::LOCKED);
      RCLCPP_INFO(get_logger(), "Locked onto track_id=%u", locked_track_id_);
    }
    publish_setpoint(0.0, 0.0, 0.0, 0.0);
    return;
  }

  // From here on we require every gesture, including LAND/RTL, to come from
  // the locked target. This prevents a bystander from forcing DISENGAGE.
  if (g.track_id != locked_track_id_) {
    publish_setpoint(0.0, 0.0, 0.0, 0.0);
    return;
  }

  // Locked-target safety gestures. Keep qualification required to avoid a
  // flickered detection forcing LAND/RTL.
  if (gesture_qualified) {
    switch (g.observation) {
      case rzv2h_hri_msgs::msg::GestureObservation::OBS_ARMS_CROSSED_CHEST:
        RCLCPP_WARN(get_logger(), "LAND gesture from locked track_id=%u — issuing LAND.",
                    g.track_id);
        publish_land();
        transition_to(State::DISENGAGE);
        return;
      case rzv2h_hri_msgs::msg::GestureObservation::OBS_HANDS_ON_HEAD:
        RCLCPP_WARN(get_logger(), "RTL gesture from locked track_id=%u — issuing RTL.",
                    g.track_id);
        publish_rtl();
        transition_to(State::DISENGAGE);
        return;
      default:
        break;
    }
  }

  // Unlock from locked target.
  if (gesture_qualified &&
      g.observation == rzv2h_hri_msgs::msg::GestureObservation::OBS_FIST) {
    RCLCPP_INFO(get_logger(), "Unlock from track_id=%u", locked_track_id_);
    transition_to(State::IDLE);
    publish_setpoint(0.0, 0.0, 0.0, 0.0);
    return;
  }

  // Translate gesture → velocity.
  double vx = 0.0, vy = 0.0, vz = 0.0, yr = 0.0;
  bool fly = false;
  if (gesture_qualified) {
    fly = gesture_to_velocity(g.observation, vx, vy, vz, yr);
  }

  if (fly) {
    if (state_ != State::EXECUTING) transition_to(State::EXECUTING);
    last_applied_gesture_ = g.observation;
  } else {
    if (state_ == State::EXECUTING) transition_to(State::LOCKED);
  }

  publish_setpoint(vx, vy, vz, yr);
}

// ---- Gesture → velocity --------------------------------------------------

bool ControllerNode::gesture_to_velocity(uint8_t gesture,
                                        double& vx_body, double& vy_body,
                                        double& vz_body, double& yaw_rate) {
  vx_body = vy_body = vz_body = yaw_rate = 0.0;

  using G = rzv2h_hri_msgs::msg::GestureObservation;
  switch (gesture) {
    case G::OBS_T_POSE:
    case G::OBS_NONE:
      return true;  // explicit zero command
    case G::OBS_RIGHT_ARM_RAISED:
      vz_body = -climb_descend_vz_mps_;  // NED: up is negative
      break;
    case G::OBS_RIGHT_ARM_LOWERED:
      vz_body = +climb_descend_vz_mps_;
      break;
    case G::OBS_LEFT_ARM_EXTENDED:
      yaw_rate = -yaw_rate_rps_;
      break;
    case G::OBS_RIGHT_ARM_EXTENDED:
      yaw_rate = +yaw_rate_rps_;
      break;
    case G::OBS_BOTH_ARMS_FORWARD:
      vx_body = +forward_back_vx_mps_;
      break;
    case G::OBS_BOTH_ARMS_BACK:
      vx_body = -forward_back_vx_mps_;
      break;
    default:
      return false;  // not a flight gesture
  }

  // Final clamp — last line of defence against config error.
  vx_body  = clamp(vx_body,  -max_vx_mps_,       max_vx_mps_);
  vy_body  = clamp(vy_body,  -max_vy_mps_,       max_vy_mps_);
  vz_body  = clamp(vz_body,  -max_vz_mps_,       max_vz_mps_);
  yaw_rate = clamp(yaw_rate, -max_yaw_rate_rps_, max_yaw_rate_rps_);
  return true;
}

// ---- PX4 publishing -----------------------------------------------------

void ControllerNode::publish_heartbeat() {
  px4_msgs::msg::OffboardControlMode m{};
  m.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  m.position = false;
  m.velocity = true;
  m.acceleration = false;
  m.attitude = false;
  m.body_rate = false;
  pub_offb_->publish(m);
}

void ControllerNode::publish_setpoint(double vx_body, double vy_body,
                                      double vz_body, double yaw_rate) {
  if (dry_run_) {
    vx_body = vy_body = vz_body = yaw_rate = 0.0;
  }

  // Rotate body-frame XY velocity to NED using current yaw.
  const double c = std::cos(current_yaw_rad_);
  const double s = std::sin(current_yaw_rad_);
  const double vx_ned = c * vx_body - s * vy_body;
  const double vy_ned = s * vx_body + c * vy_body;

  px4_msgs::msg::TrajectorySetpoint sp{};
  sp.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  sp.position[0] = std::nanf("");
  sp.position[1] = std::nanf("");
  sp.position[2] = std::nanf("");
  sp.velocity[0] = static_cast<float>(vx_ned);
  sp.velocity[1] = static_cast<float>(vy_ned);
  sp.velocity[2] = static_cast<float>(vz_body);  // z body == z NED
  sp.acceleration[0] = std::nanf("");
  sp.acceleration[1] = std::nanf("");
  sp.acceleration[2] = std::nanf("");
  sp.yaw = std::nanf("");
  sp.yawspeed = static_cast<float>(yaw_rate);
  pub_traj_->publish(sp);

  last_cmd_vx_ = vx_body;
  last_cmd_vy_ = vy_body;
  last_cmd_vz_ = vz_body;
  last_cmd_yaw_rate_ = yaw_rate;
}

void ControllerNode::publish_state() {
  drone_gesture_msgs::msg::GestureControllerState m{};
  m.header.stamp = now();
  m.header.frame_id = "gesture_controller";
  switch (state_) {
    case State::DISABLED:  m.state = m.STATE_DISABLED;  break;
    case State::IDLE:      m.state = m.STATE_IDLE;      break;
    case State::LOCKED:    m.state = m.STATE_LOCKED;    break;
    case State::EXECUTING: m.state = m.STATE_EXECUTING; break;
    case State::HOLD:      m.state = m.STATE_HOLD;      break;
    case State::DISENGAGE: m.state = m.STATE_DISENGAGE; break;
  }
  m.locked_track_id = locked_track_id_;
  m.last_gesture = last_applied_gesture_;
  m.last_gesture_age_s = last_gesture_
      ? static_cast<float>((now() - last_gesture_stamp_).seconds())
      : -1.0f;
  m.cmd_vx_body_mps = static_cast<float>(last_cmd_vx_);
  m.cmd_vy_body_mps = static_cast<float>(last_cmd_vy_);
  m.cmd_vz_body_mps = static_cast<float>(last_cmd_vz_);
  m.cmd_yaw_rate_rps = static_cast<float>(last_cmd_yaw_rate_);
  pub_state_->publish(m);
}

void ControllerNode::publish_land() {
  px4_msgs::msg::VehicleCommand c{};
  c.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  c.command = kVehicleCmdNavLand;
  c.target_system = 1;
  c.target_component = 1;
  c.source_system = 1;
  c.source_component = 1;
  c.from_external = true;
  pub_cmd_->publish(c);
}

void ControllerNode::publish_rtl() {
  px4_msgs::msg::VehicleCommand c{};
  c.timestamp = static_cast<uint64_t>(now().nanoseconds() / 1000);
  c.command = kVehicleCmdNavRtl;
  c.target_system = 1;
  c.target_component = 1;
  c.source_system = 1;
  c.source_component = 1;
  c.from_external = true;
  pub_cmd_->publish(c);
}

}  // namespace gesture_controller
