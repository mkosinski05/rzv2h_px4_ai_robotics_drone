#pragma once

#include <atomic>
#include <memory>
#include <optional>

#include <rclcpp/rclcpp.hpp>

#include <rzv2h_hri_msgs/msg/gesture_observation.hpp>
#include <drone_gesture_msgs/msg/gesture_controller_state.hpp>
#include <drone_gesture_msgs/srv/set_gesture_mode.hpp>

#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

namespace gesture_controller {

enum class State {
  DISABLED,
  IDLE,        // enabled, waiting for LOCK_ME gesture
  LOCKED,      // a track_id is locked, waiting for flight gesture
  EXECUTING,   // applying flight gesture as velocity setpoint
  HOLD,        // grace period after gesture/track loss
  DISENGAGE,   // safety: stop publishing OFFBOARD heartbeat
};

class ControllerNode : public rclcpp::Node {
 public:
  ControllerNode();

 private:
  // Setup.
  void declare_parameters();
  void load_parameters();

  // Subscribers.
  void on_gesture(const rzv2h_hri_msgs::msg::GestureObservation::SharedPtr msg);
  void on_status(const px4_msgs::msg::VehicleStatus::SharedPtr msg);
  void on_local_position(const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg);
  void on_attitude(const px4_msgs::msg::VehicleAttitude::SharedPtr msg);

  // Service.
  void on_set_mode(
      const std::shared_ptr<drone_gesture_msgs::srv::SetGestureMode::Request> req,
      std::shared_ptr<drone_gesture_msgs::srv::SetGestureMode::Response> res);

  // 50 Hz tick.
  void on_tick();

  // State machine.
  void transition_to(State next);
  bool gesture_fresh(const rclcpp::Time& now) const;
  bool state_ok_for_setpoint() const;

  // Gesture → velocity translation. Returns body-frame velocities and yaw rate
  // to command for the given gesture, after clamping by max_* params.
  // For non-flight gestures (LOCK_ME, UNLOCK, LAND, RTL) returns false and
  // the caller handles them as state transitions or commands.
  bool gesture_to_velocity(uint8_t gesture,
                           double& vx_body, double& vy_body,
                           double& vz_body, double& yaw_rate);

  // PX4 helpers.
  void publish_heartbeat();
  void publish_setpoint(double vx_body, double vy_body, double vz_body, double yaw_rate);
  void publish_state();
  void publish_land();
  void publish_rtl();

  // Subscribers / publishers.
  rclcpp::Subscription<rzv2h_hri_msgs::msg::GestureObservation>::SharedPtr sub_gesture_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr sub_status_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLocalPosition>::SharedPtr sub_local_pos_;
  rclcpp::Subscription<px4_msgs::msg::VehicleAttitude>::SharedPtr sub_attitude_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr pub_offb_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr pub_traj_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr pub_cmd_;
  rclcpp::Publisher<drone_gesture_msgs::msg::GestureControllerState>::SharedPtr pub_state_;
  rclcpp::Service<drone_gesture_msgs::srv::SetGestureMode>::SharedPtr srv_mode_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr state_pub_timer_;

  // Latest snapshots.
  std::optional<rzv2h_hri_msgs::msg::GestureObservation> last_gesture_;
  rclcpp::Time last_gesture_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<px4_msgs::msg::VehicleStatus> last_status_;
  std::optional<px4_msgs::msg::VehicleLocalPosition> last_local_pos_;
  double current_yaw_rad_{0.0};

  // Configuration.
  double setpoint_rate_hz_{50.0};
  double gesture_max_age_ms_{500.0};
  double hold_grace_s_{1.5};
  double disengage_after_s_{5.0};
  uint32_t min_hold_frames_{10};      // gesture must be held this long before applied
  double min_confidence_{0.6};

  // Velocity envelope (clamped here as the LAST line of defence).
  double max_vx_mps_{1.0};
  double max_vy_mps_{1.0};
  double max_vz_mps_{0.5};
  double max_yaw_rate_rps_{0.5};      // ~30°/s

  // Per-gesture velocity magnitudes (signs come from the gesture itself).
  double climb_descend_vz_mps_{0.5};
  double yaw_rate_rps_{0.5};
  double forward_back_vx_mps_{0.7};

  // Flags.
  bool indoor_test_mode_{true};       // require_xy_valid relaxed
  bool require_xy_valid_{false};
  bool dry_run_{false};               // publish heartbeat only, zero velocities

  // Runtime state.
  std::atomic<bool> enabled_{false};
  State state_{State::DISABLED};
  rclcpp::Time state_entered_{0, 0, RCL_ROS_TIME};
  uint32_t locked_track_id_{0};
  uint8_t last_applied_gesture_{0};
  double last_cmd_vx_{0.0};
  double last_cmd_vy_{0.0};
  double last_cmd_vz_{0.0};
  double last_cmd_yaw_rate_{0.0};
};

}  // namespace gesture_controller
