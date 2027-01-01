// SPDX-License-Identifier: Apache-2.0
//
// OdomToTf — pure C++ core for /odom -> odom -> base_footprint TF
// conversion. Uses ROS message types only; no rclcpp / no broadcaster.
//
// Contract: see docs/wl_chassis_interfaces.md §"Phase 4 CA55 bridge contract"
//           and §"odom_to_tf_node".

#ifndef RZV2H_CHASSIS_BRIDGE__ODOM_TO_TF_HPP_
#define RZV2H_CHASSIS_BRIDGE__ODOM_TO_TF_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace rzv2h_chassis_bridge
{

// Reason a message was dropped. UNSET = passed validation.
enum class OdomDropReason : uint8_t {
  UNSET = 0,
  HEADER_FRAME_MISMATCH,
  CHILD_FRAME_MISMATCH,
  NON_FINITE_POSITION,
  NON_FINITE_ORIENTATION,
  ZERO_NORM_QUATERNION,
  NON_FINITE_QUATERNION_NORM,
};

struct OdomConvertResult
{
  // If present, the transform to broadcast on /tf.
  // If absent, the input message was dropped; check `drop_reason`.
  std::optional<geometry_msgs::msg::TransformStamped> transform;

  // Set to a non-UNSET value when transform is absent.
  OdomDropReason drop_reason{OdomDropReason::UNSET};

  // True if the input quaternion was mildly unnormalised (|q|-1 > 0.05)
  // but was renormalised internally. Caller may emit a throttled INFO.
  bool was_renormalised{false};
};

class OdomToTf
{
public:
  struct Params
  {
    std::string odom_frame_id  = "odom";
    std::string base_frame_id  = "base_footprint";
    bool        project_to_planar = true;
  };

  // Default-constructed Params (odom -> base_footprint, planar).
  OdomToTf();
  explicit OdomToTf(const Params & params);

  // Convert one /odom message. Returns a transform on success, or sets
  // drop_reason on failure. Does not broadcast (the node wrapper does).
  OdomConvertResult convert(const nav_msgs::msg::Odometry & odom) const;

  // Accessors for testing.
  const Params & params() const noexcept { return params_; }

private:
  Params params_;
};

}  // namespace rzv2h_chassis_bridge

#endif  // RZV2H_CHASSIS_BRIDGE__ODOM_TO_TF_HPP_
