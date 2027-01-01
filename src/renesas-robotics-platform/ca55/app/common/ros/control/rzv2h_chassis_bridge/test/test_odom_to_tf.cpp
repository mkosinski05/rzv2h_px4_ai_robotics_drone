// SPDX-License-Identifier: Apache-2.0
//
// Unit tests for rzv2h_chassis_bridge::OdomToTf (core).

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "rzv2h_chassis_bridge/odom_to_tf.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

using rzv2h_chassis_bridge::OdomToTf;
using rzv2h_chassis_bridge::OdomDropReason;
using nav_msgs::msg::Odometry;

namespace
{

Odometry make_valid_odom(double x, double y, double z,
                         double qx, double qy, double qz, double qw)
{
  Odometry o;
  o.header.frame_id = "odom";
  o.child_frame_id  = "base_footprint";
  o.pose.pose.position.x = x;
  o.pose.pose.position.y = y;
  o.pose.pose.position.z = z;
  o.pose.pose.orientation.x = qx;
  o.pose.pose.orientation.y = qy;
  o.pose.pose.orientation.z = qz;
  o.pose.pose.orientation.w = qw;
  return o;
}

double extract_yaw(const geometry_msgs::msg::Quaternion & q)
{
  tf2::Quaternion qq(q.x, q.y, q.z, q.w);
  double r, p, y;
  tf2::Matrix3x3(qq).getRPY(r, p, y);
  return y;
}

}  // namespace

// ── Happy path ──────────────────────────────────────────────────────

TEST(OdomToTf, PlanarProjectionZerosZ)
{
  OdomToTf c;
  // Identity quaternion (no rotation).
  auto in = make_valid_odom(1.0, 2.0, 0.5,  0.0, 0.0, 0.0, 1.0);
  auto r = c.convert(in);
  ASSERT_TRUE(r.transform.has_value());
  EXPECT_DOUBLE_EQ(r.transform->transform.translation.x, 1.0);
  EXPECT_DOUBLE_EQ(r.transform->transform.translation.y, 2.0);
  EXPECT_DOUBLE_EQ(r.transform->transform.translation.z, 0.0);
  EXPECT_EQ(r.transform->header.frame_id, "odom");
  EXPECT_EQ(r.transform->child_frame_id, "base_footprint");
}

TEST(OdomToTf, PlanarProjectionExtractsYawOnly)
{
  // Build a tilted quaternion (roll/pitch + yaw) and confirm output
  // contains only the yaw component.
  tf2::Quaternion q_in;
  q_in.setRPY(0.1, -0.2, 0.7);  // roll 0.1, pitch -0.2, yaw 0.7
  auto in = make_valid_odom(0, 0, 0,
                            q_in.x(), q_in.y(), q_in.z(), q_in.w());
  OdomToTf c;
  auto r = c.convert(in);
  ASSERT_TRUE(r.transform.has_value());

  const double yaw_out = extract_yaw(r.transform->transform.rotation);
  EXPECT_NEAR(yaw_out, 0.7, 1e-6);

  // Roll/pitch should be ~0 in the projected output.
  tf2::Quaternion q_out(
    r.transform->transform.rotation.x,
    r.transform->transform.rotation.y,
    r.transform->transform.rotation.z,
    r.transform->transform.rotation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q_out).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, 0.0, 1e-9);
  EXPECT_NEAR(pitch, 0.0, 1e-9);
}

TEST(OdomToTf, NonPlanarPassthrough)
{
  OdomToTf::Params p;
  p.project_to_planar = false;
  OdomToTf c(p);
  tf2::Quaternion q_in;
  q_in.setRPY(0.1, -0.2, 0.7);
  auto in = make_valid_odom(1.0, 2.0, 0.5,
                            q_in.x(), q_in.y(), q_in.z(), q_in.w());
  auto r = c.convert(in);
  ASSERT_TRUE(r.transform.has_value());
  EXPECT_DOUBLE_EQ(r.transform->transform.translation.z, 0.5);
  // Yaw still 0.7 -- but roll / pitch preserved.
  tf2::Quaternion q_out(
    r.transform->transform.rotation.x,
    r.transform->transform.rotation.y,
    r.transform->transform.rotation.z,
    r.transform->transform.rotation.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q_out).getRPY(roll, pitch, yaw);
  EXPECT_NEAR(roll, 0.1, 1e-6);
  EXPECT_NEAR(pitch, -0.2, 1e-6);
  EXPECT_NEAR(yaw, 0.7, 1e-6);
}

// ── Frame mismatch ──────────────────────────────────────────────────

TEST(OdomToTf, HeaderFrameMismatchDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(0, 0, 0, 0, 0, 0, 1);
  in.header.frame_id = "map";
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::HEADER_FRAME_MISMATCH);
}

TEST(OdomToTf, ChildFrameMismatchDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(0, 0, 0, 0, 0, 0, 1);
  in.child_frame_id = "wrong_link";
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::CHILD_FRAME_MISMATCH);
}

TEST(OdomToTf, BothFrameMismatchDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(0, 0, 0, 0, 0, 0, 1);
  in.header.frame_id = "map";
  in.child_frame_id = "wrong_link";
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  // Either order is fine -- header check fires first in current impl.
  EXPECT_NE(r.drop_reason, OdomDropReason::UNSET);
}

// ── Invalid data ────────────────────────────────────────────────────

TEST(OdomToTf, NanPositionDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(std::nan(""), 0, 0,  0, 0, 0, 1);
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::NON_FINITE_POSITION);
}

TEST(OdomToTf, InfPositionDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(
    0, 0, std::numeric_limits<double>::infinity(),  0, 0, 0, 1);
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::NON_FINITE_POSITION);
}

TEST(OdomToTf, NanOrientationDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(0, 0, 0,  0, 0, 0, std::nan(""));
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::NON_FINITE_ORIENTATION);
}

TEST(OdomToTf, ZeroQuaternionDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(0, 0, 0,  0, 0, 0, 0);
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::ZERO_NORM_QUATERNION);
}

TEST(OdomToTf, NearZeroQuaternionDrops)
{
  OdomToTf c;
  auto in = make_valid_odom(0, 0, 0,  1e-9, 0, 0, 1e-9);
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::ZERO_NORM_QUATERNION);
}

TEST(OdomToTf, HugeFiniteComponentsCauseNonFiniteNormDrop)
{
  // Each component is finite, but x*x overflows double -> norm is inf.
  // Defensive check (round-9 W).
  OdomToTf c;
  auto in = make_valid_odom(0, 0, 0,
                            1e308, 1e308, 0.0, 0.0);
  auto r = c.convert(in);
  EXPECT_FALSE(r.transform.has_value());
  EXPECT_EQ(r.drop_reason, OdomDropReason::NON_FINITE_QUATERNION_NORM);
}

TEST(OdomToTf, MildlyUnnormalisedAcceptedAndRenormalised)
{
  // Norm = 0.95 -- within tolerance to continue but flag.
  OdomToTf c;
  // (qz, qw) at angle yaw=pi/2 would be (sin45, cos45) = (~0.707, ~0.707).
  // Scale both down to 0.95 norm: ~0.6717.
  auto in = make_valid_odom(0, 0, 0,  0.0, 0.0, 0.6717, 0.6717);
  auto r = c.convert(in);
  ASSERT_TRUE(r.transform.has_value());
  EXPECT_TRUE(r.was_renormalised);
  // Yaw should still be ~ pi/2.
  EXPECT_NEAR(extract_yaw(r.transform->transform.rotation), M_PI / 2, 1e-3);
}

// ── Yaw wrap / near-singular ────────────────────────────────────────

TEST(OdomToTf, YawWrapStability)
{
  OdomToTf c;
  // Near-pi values — must not produce NaN or large error.
  for (double yaw_in : {3.141, -3.141, 3.140, -3.140}) {
    tf2::Quaternion q;
    q.setRPY(0, 0, yaw_in);
    auto in = make_valid_odom(0, 0, 0,  q.x(), q.y(), q.z(), q.w());
    auto r = c.convert(in);
    ASSERT_TRUE(r.transform.has_value());
    const double yaw_out = extract_yaw(r.transform->transform.rotation);
    EXPECT_TRUE(std::isfinite(yaw_out));
    // tf2 returns yaw in (-pi, pi]; sign may flip at the exact wrap
    // but magnitude must be close to |yaw_in|.
    EXPECT_NEAR(std::abs(yaw_out), std::abs(yaw_in), 1e-3);
  }
}

TEST(OdomToTf, YawWrapExactPiAndMinus179)
{
  // Exact M_PI and -M_PI: tf2 canonicalises to [-pi, +pi] so the output
  // magnitude must equal pi to within float tolerance, and be finite.
  // Exact ±179° (3.12414 rad): same invariant.
  OdomToTf c;
  for (double yaw_in : {M_PI, -M_PI, 179.0 * M_PI / 180.0, -179.0 * M_PI / 180.0}) {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw_in);
    auto in = make_valid_odom(0, 0, 0,  q.x(), q.y(), q.z(), q.w());
    auto r = c.convert(in);
    ASSERT_TRUE(r.transform.has_value())
      << "yaw_in=" << yaw_in << " was unexpectedly dropped";
    const double yaw_out = extract_yaw(r.transform->transform.rotation);
    EXPECT_TRUE(std::isfinite(yaw_out))
      << "yaw_in=" << yaw_in << " produced non-finite output";
    EXPECT_NEAR(std::abs(yaw_out), std::abs(yaw_in), 1e-6)
      << "yaw_in=" << yaw_in;
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
