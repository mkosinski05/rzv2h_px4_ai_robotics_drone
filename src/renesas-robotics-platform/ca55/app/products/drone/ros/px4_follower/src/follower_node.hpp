#pragma once

#include <atomic>
#include <memory>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <rzv2h_perception_2d_msgs/msg/track2_d.hpp>
#include <rzv2h_hri_msgs/msg/gesture_observation.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

#include "px4_follower/srv/set_follow_enable.hpp"

#include "camera_model.hpp"
#include "guidance.hpp"

namespace px4_follower {

enum class State { IDLE, TAKEOFF, ENGAGE, FOLLOW, HOLD, DISENGAGE };

class FollowerNode : public rclcpp::Node {
public:
  FollowerNode();

private:
  // Parameter loading helpers.
  void declare_parameters();
  void load_parameters();

  // Subscribers.
  void on_target(const rzv2h_perception_2d_msgs::msg::Track2D::SharedPtr msg);
  void on_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void on_local_position(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
  void on_attitude(const px4_msgs::msg::VehicleAttitude::SharedPtr msg);
  void on_gesture(const rzv2h_hri_msgs::msg::GestureObservation::SharedPtr msg);

  // Service.
  void on_set_enable(
      const std::shared_ptr<px4_follower::srv::SetFollowEnable::Request> req,
      std::shared_ptr<px4_follower::srv::SetFollowEnable::Response> res);

  // 50 Hz tick: state machine + setpoint publish.
  void on_tick();

  // Helpers.
  void publish_heartbeat(bool enable_position, bool enable_velocity, bool enable_acceleration);
  void publish_setpoint(double vx_ned, double vy_ned, double yaw_rate, bool hold_altitude,
                        double vz_ned_override = 0.0, bool override_vz = false);
  void publish_climb_setpoint(double vz_ned);
  // Returns true if a fresh ORBIT gesture for the locked target is active and
  // populates the overlay outputs (lateral body velocity + vertical NED).
  bool orbit_overlay(const rclcpp::Time& now,
                     double& vy_body_orbit,
                     double& vz_ned_orbit,
                     bool& block_climb);
  bool target_fresh(const rclcpp::Time& now) const;
  bool state_ok_for_setpoint() const;
  bool is_armed() const;
  bool is_on_ground() const;
  void transition_to(State next);

  // Estimate horizontal ground-projected distance to the target [m].
  // Combines two monocular geometries depending on distance_method_:
  //   "height" — pinhole back-projection from bbox height + camera pitch
  //              compensation. Independent of drone altitude. Sensitive to
  //              the assumed person height and to bbox truncation.
  //   "ground" — flat-ground homography from the bbox foot point and drone
  //              altitude. Independent of person height. Requires the feet
  //              to be visible and a valid altitude estimate.
  //   "fused"  — prefer "ground" when its preconditions hold, otherwise
  //              fall back to "height". This is the recommended default.
  // Returns NaN if no method produced a finite estimate.
  double estimate_target_distance_m(
      const rzv2h_perception_2d_msgs::msg::Track2D& tgt) const;

  // Subscribers / publishers.
  rclcpp::Subscription<rzv2h_perception_2d_msgs::msg::Track2D>::SharedPtr sub_target_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr sub_status_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_local_pos_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr sub_attitude_;
  rclcpp::Subscription<rzv2h_hri_msgs::msg::GestureObservation>::SharedPtr sub_gesture_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_offb_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr pub_traj_;
  rclcpp::Service<px4_follower::srv::SetFollowEnable>::SharedPtr srv_enable_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Latest snapshots.
  std::optional<rzv2h_perception_2d_msgs::msg::Track2D> last_target_;
  rclcpp::Time last_target_stamp_{0, 0, RCL_ROS_TIME};
  // Updated only when the tracker reports a *real* lock: track_id != 0 AND
  // !is_predicted. Used for the lost-target grace timer: if we
  // used last_target_stamp_, predicted-only frames would keep refreshing it
  // and the FOLLOW->HOLD->DISENGAGE timeline would never fire.
  rclcpp::Time last_locked_target_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<px4_msgs::msg::VehicleStatus> last_status_;
  std::optional<px4_msgs::msg::VehicleLocalPosition> last_local_pos_;
  double current_yaw_rad_{0.0};

  // Configuration (loaded from params).
  CameraIntrinsics intr_{};
  CameraToBody mount_{};
  std::unique_ptr<CameraModel> camera_;
  double assumed_height_m_{1.7};
  double target_max_age_ms_{200.0};
  double desired_distance_m_{10.0};
  double desired_height_m_{7.0};
  double desired_distance_min_{3.0};
  double desired_distance_max_{30.0};
  double desired_height_min_{2.0};
  double desired_height_max_{30.0};
  double dist_lpf_tau_s_{0.3};
  double dist_min_m_{1.0};
  double dist_max_m_{30.0};

  // Distance estimation method: "height", "ground", or "fused" (default).
  // See estimate_target_distance_m() for semantics.
  std::string distance_method_{"fused"};
  // Ground-homography preconditions: drone must be above this altitude AND
  // the foot ray must be at least this many radians below the horizon AND
  // the bbox bottom must lie within this fraction of the frame from the top
  // (otherwise the foot is likely truncated and the homography over-shoots).
  double ground_min_altitude_m_{1.0};
  double ground_min_foot_pitch_rad_{0.087};   // ~5 deg
  double ground_max_foot_frac_{0.95};
  double target_loss_grace_s_{1.5};
  double target_loss_disengage_s_{5.0};
  double engage_ramp_s_{1.0};
  double setpoint_rate_hz_{50.0};
  double forward_a_max_{2.0};
  bool require_xy_valid_{true};
  bool indoor_test_mode_{true};
  // When true: zero forward PI output so the drone doesn't auto-chase distance,
  // but lateral orbit (vy) still flows through. Requires indoor_test_mode=false.
  bool freeze_forward_{false};
  // When true: YAW_LEFT/YAW_RIGHT gestures are treated as ORBIT_LEFT/ORBIT_RIGHT
  // in orbit_overlay(). Useful when YAW pose is easier to perform than ORBIT pose.
  bool yaw_as_orbit_{false};

  // Auto-takeoff parameters.
  bool   auto_takeoff_{false};
  double takeoff_altitude_m_{2.5};
  double takeoff_speed_m_s_{0.8};

  // Phase O3 — orbit overlay parameters.
  double orbit_tangential_speed_mps_{0.6};
  double orbit_climb_speed_mps_{0.3};
  double orbit_descend_speed_mps_{0.3};
  double orbit_bottom_edge_stop_norm_{0.85};
  double orbit_intent_max_age_ms_{200.0};

  // Latest gesture command from /perception/gestures (latched).
  std::optional<rzv2h_hri_msgs::msg::GestureObservation> last_gesture_;
  rclcpp::Time last_gesture_stamp_{0, 0, RCL_ROS_TIME};

  std::unique_ptr<PIController> pi_forward_;
  std::unique_ptr<PIController> pi_yaw_;
  std::unique_ptr<PIController> pi_vertical_;

  // Runtime state.
  std::atomic<bool> enabled_{false};
  // Set by /set_follow_enable when the caller asks to capture the current
  // person distance at engage time; consumed (and cleared) on IDLE→ENGAGE.
  std::atomic<bool> pending_capture_{false};
  State state_{State::IDLE};
  rclcpp::Time state_entered_{0, 0, RCL_ROS_TIME};
  double dist_lpf_state_{0.0};
  bool dist_lpf_init_{false};
  double last_vx_body_cmd_{0.0};
  rclcpp::Time last_tick_{0, 0, RCL_ROS_TIME};
};

}  // namespace px4_follower
