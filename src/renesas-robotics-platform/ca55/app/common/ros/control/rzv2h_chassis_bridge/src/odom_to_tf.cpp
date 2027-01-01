// SPDX-License-Identifier: Apache-2.0
//
// OdomToTf core implementation. See odom_to_tf.hpp + docs.

#include "rzv2h_chassis_bridge/odom_to_tf.hpp"

#include <cmath>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

namespace rzv2h_chassis_bridge
{

namespace
{

bool finite3(double a, double b, double c)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

bool finite4(double a, double b, double c, double d)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c) && std::isfinite(d);
}

}  // namespace

OdomToTf::OdomToTf()
: params_()
{
}

OdomToTf::OdomToTf(const Params & params)
: params_(params)
{
}

OdomConvertResult OdomToTf::convert(const nav_msgs::msg::Odometry & odom) const
{
  OdomConvertResult result;

  // 1. Frame ID match -- both header.frame_id and child_frame_id must
  //    match the configured parent/child. Mismatch drops the message;
  //    re-broadcasting under different frame IDs would silently
  //    mis-locate the robot in RViz2/Nav2.
  if (odom.header.frame_id != params_.odom_frame_id) {
    result.drop_reason = OdomDropReason::HEADER_FRAME_MISMATCH;
    return result;
  }
  if (odom.child_frame_id != params_.base_frame_id) {
    result.drop_reason = OdomDropReason::CHILD_FRAME_MISMATCH;
    return result;
  }

  const auto & p = odom.pose.pose.position;
  const auto & q = odom.pose.pose.orientation;

  // 2. Non-finite position.
  if (!finite3(p.x, p.y, p.z)) {
    result.drop_reason = OdomDropReason::NON_FINITE_POSITION;
    return result;
  }

  // 3. Non-finite orientation components.
  if (!finite4(q.x, q.y, q.z, q.w)) {
    result.drop_reason = OdomDropReason::NON_FINITE_ORIENTATION;
    return result;
  }

  // 4. Quaternion norm: zero/near-zero AND non-finite-after-squaring.
  //    Using long double for the sum-of-squares lifts the dynamic
  //    range so finite-but-huge inputs (e.g. 1e308) are detected as a
  //    non-finite squared sum rather than silently overflowing the
  //    canonical double path. The norm itself is still double-precision
  //    because the protocol uses doubles; the long-double widening is
  //    a defensive check only.
  const long double sx = static_cast<long double>(q.x) * q.x;
  const long double sy = static_cast<long double>(q.y) * q.y;
  const long double sz = static_cast<long double>(q.z) * q.z;
  const long double sw = static_cast<long double>(q.w) * q.w;
  const long double norm_sq_ld = sx + sy + sz + sw;
  if (!std::isfinite(static_cast<double>(norm_sq_ld))) {
    // E.g. q = (1e308, 1e308, 0, 0) -- squared sum overflows double.
    result.drop_reason = OdomDropReason::NON_FINITE_QUATERNION_NORM;
    return result;
  }
  const double norm_sq = static_cast<double>(norm_sq_ld);
  const double norm    = std::sqrt(norm_sq);
  if (norm < 1e-6) {
    result.drop_reason = OdomDropReason::ZERO_NORM_QUATERNION;
    return result;
  }

  // 5. Mild un-normalisation -- continue but flag for INFO log.
  if (std::abs(norm - 1.0) > 0.05) {
    result.was_renormalised = true;
  }

  // 6. Build the output transform.
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp    = odom.header.stamp;
  tf.header.frame_id = params_.odom_frame_id;
  tf.child_frame_id  = params_.base_frame_id;

  tf.transform.translation.x = p.x;
  tf.transform.translation.y = p.y;

  if (params_.project_to_planar) {
    // Planar projection: zero z; extract yaw only from the input
    // (renormalised) quaternion and rebuild a unit yaw-only quaternion.
    tf.transform.translation.z = 0.0;

    // Renormalise then extract yaw via tf2.
    const double inv_norm = 1.0 / norm;
    tf2::Quaternion qn(
      q.x * inv_norm,
      q.y * inv_norm,
      q.z * inv_norm,
      q.w * inv_norm);
    double roll, pitch, yaw;
    tf2::Matrix3x3(qn).getRPY(roll, pitch, yaw);
    tf2::Quaternion yaw_only;
    yaw_only.setRPY(0.0, 0.0, yaw);
    tf.transform.rotation.x = yaw_only.x();
    tf.transform.rotation.y = yaw_only.y();
    tf.transform.rotation.z = yaw_only.z();
    tf.transform.rotation.w = yaw_only.w();
  } else {
    // Non-planar passthrough -- renormalise and pass through.
    const double inv_norm = 1.0 / norm;
    tf.transform.translation.z = p.z;
    tf.transform.rotation.x = q.x * inv_norm;
    tf.transform.rotation.y = q.y * inv_norm;
    tf.transform.rotation.z = q.z * inv_norm;
    tf.transform.rotation.w = q.w * inv_norm;
  }

  result.transform = tf;
  return result;
}

}  // namespace rzv2h_chassis_bridge
