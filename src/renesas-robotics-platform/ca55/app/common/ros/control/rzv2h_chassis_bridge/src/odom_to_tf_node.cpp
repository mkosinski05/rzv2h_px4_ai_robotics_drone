// SPDX-License-Identifier: Apache-2.0
//
// odom_to_tf_node — broadcasts odom -> base_footprint on /tf from /odom.
//
// Does NOT broadcast base_footprint -> base_link. That comes from
// static_transform_publisher (Phase 5A opt-in, enable_base_footprint_tf=true),
// robot_state_publisher + URDF fixed joint (Phase 5B), or a posture node (Phase 6).
//
// Phase 5A: use_ros_now_stamp param overrides the TF broadcast timestamp with
// the CA55 system clock. Bring-up workaround only — does NOT fix /odom.header.stamp
// or /joint_states.header.stamp. Must be false in production once CR8 clock_settime
// RPC is working.
//
// Spec: docs/wl_chassis_interfaces.md §"Phase 4 CA55 bridge contract"
//       docs/wl_chassis_interfaces.md §"Phase 5A CA55 static TF completion"

#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "rzv2h_chassis_bridge/odom_to_tf.hpp"

class OdomToTfNode : public rclcpp::Node
{
public:
  OdomToTfNode()
  : Node("odom_to_tf_node")
  {
    rzv2h_chassis_bridge::OdomToTf::Params params;
    params.odom_frame_id     = declare_parameter<std::string>("odom_frame_id", "odom");
    params.base_frame_id     = declare_parameter<std::string>("base_frame_id", "base_footprint");
    params.project_to_planar = declare_parameter<bool>("project_to_planar", true);
    odom_topic_              = declare_parameter<std::string>("odom_topic", "/odom");
    use_ros_now_stamp_       = declare_parameter<bool>("use_ros_now_stamp", false);

    if (params.odom_frame_id.empty()) {
      RCLCPP_FATAL(get_logger(), "odom_frame_id must be non-empty.");
      throw std::invalid_argument("odom_frame_id must be non-empty");
    }
    if (params.base_frame_id.empty()) {
      RCLCPP_FATAL(get_logger(), "base_frame_id must be non-empty.");
      throw std::invalid_argument("base_frame_id must be non-empty");
    }
    if (params.base_frame_id == params.odom_frame_id) {
      RCLCPP_FATAL(
        get_logger(),
        "base_frame_id (=%s) must differ from odom_frame_id (=%s).",
        params.base_frame_id.c_str(), params.odom_frame_id.c_str());
      throw std::invalid_argument("base_frame_id must differ from odom_frame_id");
    }

    if (odom_topic_.empty()) {
      RCLCPP_FATAL(get_logger(), "odom_topic must be non-empty.");
      throw std::invalid_argument("odom_topic must be non-empty");
    }

    converter_ = std::make_unique<rzv2h_chassis_bridge::OdomToTf>(params);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    rclcpp::QoS qos(rclcpp::KeepLast(10));
    qos.reliable();

    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        on_odom(*msg);
      });

    RCLCPP_INFO(
      get_logger(),
      "odom_to_tf_node ready: %s -> /tf as %s -> %s (planar=%s). "
      "Does NOT broadcast base_footprint -> base_link.",
      odom_topic_.c_str(),
      params.odom_frame_id.c_str(),
      params.base_frame_id.c_str(),
      params.project_to_planar ? "true" : "false");
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & msg)
  {
    auto result = converter_->convert(msg);

    if (result.transform.has_value()) {
      auto tf = *result.transform;
      if (use_ros_now_stamp_) {
        // Bring-up workaround: override CR8 stamp with CA55 system clock.
        // Only fixes the TF broadcast timestamp — /odom.header.stamp is NOT changed.
        // Nav2 EKF, rosbag2, and joint_state consumers remain unsupported until
        // CR8 clock_settime RPC is implemented (Phase 5B).
        tf.header.stamp = this->now();
      }
      broadcaster_->sendTransform(tf);
      if (result.was_renormalised) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *get_clock(), 1000,
          "/odom quaternion was mildly unnormalised; renormalising before broadcast.");
      }
      return;
    }


    // Dropped message -- log throttled WARN with reason.
    const char * reason = "unknown";
    switch (result.drop_reason) {
      case rzv2h_chassis_bridge::OdomDropReason::HEADER_FRAME_MISMATCH:
        reason = "header.frame_id mismatch"; break;
      case rzv2h_chassis_bridge::OdomDropReason::CHILD_FRAME_MISMATCH:
        reason = "child_frame_id mismatch"; break;
      case rzv2h_chassis_bridge::OdomDropReason::NON_FINITE_POSITION:
        reason = "non-finite position"; break;
      case rzv2h_chassis_bridge::OdomDropReason::NON_FINITE_ORIENTATION:
        reason = "non-finite orientation component"; break;
      case rzv2h_chassis_bridge::OdomDropReason::ZERO_NORM_QUATERNION:
        reason = "zero/near-zero quaternion norm"; break;
      case rzv2h_chassis_bridge::OdomDropReason::NON_FINITE_QUATERNION_NORM:
        reason = "non-finite computed quaternion norm"; break;
      case rzv2h_chassis_bridge::OdomDropReason::UNSET:
        reason = "unset (internal error)"; break;
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Dropping /odom: %s. observed header.frame_id='%s' child_frame_id='%s' "
      "(expected '%s' -> '%s').",
      reason,
      msg.header.frame_id.c_str(),
      msg.child_frame_id.c_str(),
      converter_->params().odom_frame_id.c_str(),
      converter_->params().base_frame_id.c_str());
  }

  std::string odom_topic_;
  bool        use_ros_now_stamp_{false};
  std::unique_ptr<rzv2h_chassis_bridge::OdomToTf>     converter_;
  std::unique_ptr<tf2_ros::TransformBroadcaster>      broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<OdomToTfNode>());
  } catch (const std::exception & e) {
    fprintf(stderr, "[odom_to_tf_node] fatal: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
