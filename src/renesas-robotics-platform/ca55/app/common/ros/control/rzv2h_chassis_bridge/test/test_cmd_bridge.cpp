// SPDX-License-Identifier: Apache-2.0
//
// Unit tests for rzv2h_chassis_bridge::CmdBridge (core).
// All tests use dependency-injected fake `now_ms` -- NO sleep / wall clock.

#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "rzv2h_chassis_bridge/cmd_bridge.hpp"
#include "rzv2h_chassis_msgs/msg/cmd_body.hpp"

using rzv2h_chassis_bridge::CmdBridge;
using geometry_msgs::msg::Twist;
using rzv2h_chassis_msgs::msg::CmdBody;

namespace
{
Twist make_twist(double lin_x, double ang_z)
{
  Twist t;
  t.linear.x  = lin_x;
  t.angular.z = ang_z;
  return t;
}
}  // namespace

// ── Defaults / construction ─────────────────────────────────────────

TEST(CmdBridge, DefaultStaleTimeoutIs200ms)
{
  CmdBridge bridge;
  EXPECT_EQ(bridge.stale_timeout_ms(), 200u);
}

TEST(CmdBridge, InitialTickHasZeroVelocityAndZeroFields)
{
  CmdBridge bridge(200);
  auto out = bridge.tick(0);
  EXPECT_FLOAT_EQ(out.linear_x_mps, 0.0f);
  EXPECT_FLOAT_EQ(out.angular_z_radps, 0.0f);
  EXPECT_EQ(out.posture_mode, CmdBody::POSTURE_UNCHANGED);
  EXPECT_EQ(out.posture_mode, 0u);
  EXPECT_EQ(out.jump_sequence, 0u);
  EXPECT_EQ(out.source_stamp_ms, 0u);
  EXPECT_FALSE(bridge.has_valid_input());
}

// ── Fresh-input passthrough ─────────────────────────────────────────

TEST(CmdBridge, FreshTwistFlowsThrough)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.3, 0.5), 0);
  auto out = bridge.tick(0);
  EXPECT_FLOAT_EQ(out.linear_x_mps, 0.3f);
  EXPECT_FLOAT_EQ(out.angular_z_radps, 0.5f);
  EXPECT_EQ(out.posture_mode, CmdBody::POSTURE_UNCHANGED);
  EXPECT_EQ(out.jump_sequence, 0u);
  EXPECT_TRUE(bridge.has_valid_input());
}

TEST(CmdBridge, SourceStampReflectsInjectedNow)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.1, 0.0), 0);
  EXPECT_EQ(bridge.tick(0).source_stamp_ms, 0u);
  EXPECT_EQ(bridge.tick(10).source_stamp_ms, 10u);
  EXPECT_EQ(bridge.tick(20).source_stamp_ms, 20u);
}

// ── Stale behaviour ─────────────────────────────────────────────────

TEST(CmdBridge, BoundaryAt200ms)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.4, 0.0), 0);
  // 199 ms: still fresh (200 ms not exceeded yet).
  EXPECT_FLOAT_EQ(bridge.tick(199).linear_x_mps, 0.4f);
  // 200 ms: still NOT stale (rule uses strict >).
  EXPECT_FLOAT_EQ(bridge.tick(200).linear_x_mps, 0.4f);
  // 201 ms: stale, output zero.
  EXPECT_FLOAT_EQ(bridge.tick(201).linear_x_mps, 0.0f);
  EXPECT_FLOAT_EQ(bridge.tick(201).angular_z_radps, 0.0f);
}

TEST(CmdBridge, StaleStaysLatchedUntilFreshTwist)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.5, 0.0), 0);
  EXPECT_FLOAT_EQ(bridge.tick(300).linear_x_mps, 0.0f);   // stale
  EXPECT_FLOAT_EQ(bridge.tick(500).linear_x_mps, 0.0f);   // still stale
  // New twist clears stale.
  bridge.on_cmd_vel(make_twist(0.7, 0.0), 500);
  EXPECT_FLOAT_EQ(bridge.tick(500).linear_x_mps, 0.7f);
}

TEST(CmdBridge, RapidRestartSequenceNoLatchedGhost)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.3, 0.0), 0);
  EXPECT_FLOAT_EQ(bridge.tick(50).linear_x_mps, 0.3f);
  EXPECT_FLOAT_EQ(bridge.tick(300).linear_x_mps, 0.0f);   // stale
  bridge.on_cmd_vel(make_twist(0.2, 0.0), 350);
  EXPECT_FLOAT_EQ(bridge.tick(400).linear_x_mps, 0.2f);
  EXPECT_FLOAT_EQ(bridge.tick(600).linear_x_mps, 0.0f);   // stale again
}

// ── NaN / Inf rejection (round-8 lockdown semantics) ────────────────

TEST(CmdBridge, NanLinearRejectedZeroed)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(std::nan(""), 0.0), 0);
  EXPECT_FLOAT_EQ(bridge.tick(50).linear_x_mps, 0.0f);
  EXPECT_FLOAT_EQ(bridge.tick(50).angular_z_radps, 0.0f);
  EXPECT_TRUE(bridge.in_safe_stop());
  EXPECT_EQ(bridge.reject_count(), 1u);
}

TEST(CmdBridge, PosInfLinearRejectedZeroed)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(
    make_twist(std::numeric_limits<double>::infinity(), 0.0), 0);
  EXPECT_FLOAT_EQ(bridge.tick(50).linear_x_mps, 0.0f);
  EXPECT_EQ(bridge.reject_count(), 1u);
}

TEST(CmdBridge, NegInfAngularRejectedZeroed)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(
    make_twist(0.0, -std::numeric_limits<double>::infinity()), 0);
  EXPECT_FLOAT_EQ(bridge.tick(50).angular_z_radps, 0.0f);
  EXPECT_EQ(bridge.reject_count(), 1u);
}

TEST(CmdBridge, AnyNanFieldRejectsWholeMessage)
{
  CmdBridge bridge(200);
  Twist t;
  t.linear.x = 0.3;
  t.angular.z = std::nan("");   // single bad field rejects all
  bridge.on_cmd_vel(t, 0);
  EXPECT_FLOAT_EQ(bridge.tick(50).linear_x_mps, 0.0f);
  EXPECT_FLOAT_EQ(bridge.tick(50).angular_z_radps, 0.0f);
}

TEST(CmdBridge, NanForcesImmediateZeroNotLingeringPreviousNonZero)
{
  // Critical round-8 B3 lockdown: when a NaN arrives after a valid
  // non-zero, the next tick must zero IMMEDIATELY -- it must NOT keep
  // emitting the previous valid 0.3 for up to 200 ms.
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.3, 0.0), 0);
  EXPECT_FLOAT_EQ(bridge.tick(50).linear_x_mps, 0.3f);
  bridge.on_cmd_vel(make_twist(std::nan(""), 0.0), 100);
  // The very next tick must already be zero.
  EXPECT_FLOAT_EQ(bridge.tick(101).linear_x_mps, 0.0f);
  EXPECT_FLOAT_EQ(bridge.tick(150).linear_x_mps, 0.0f);
  EXPECT_TRUE(bridge.in_safe_stop());
}

TEST(CmdBridge, RecoverFromSafeStopWithCleanTwist)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(std::nan(""), 0.0), 0);
  EXPECT_FLOAT_EQ(bridge.tick(50).linear_x_mps, 0.0f);
  EXPECT_TRUE(bridge.in_safe_stop());
  bridge.on_cmd_vel(make_twist(0.5, 0.0), 100);
  EXPECT_FLOAT_EQ(bridge.tick(101).linear_x_mps, 0.5f);
  EXPECT_FALSE(bridge.in_safe_stop());
}

TEST(CmdBridge, PureZeroTwistIsNotNan)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.0, 0.0), 0);
  auto out = bridge.tick(50);
  EXPECT_FLOAT_EQ(out.linear_x_mps, 0.0f);
  EXPECT_FLOAT_EQ(out.angular_z_radps, 0.0f);
  // Reject counter must NOT increment for pure-zero.
  EXPECT_EQ(bridge.reject_count(), 0u);
  EXPECT_FALSE(bridge.in_safe_stop());
}

// ── source_stamp_ms uint32 truncation (round-8 B4) ──────────────────

TEST(CmdBridge, SourceStampUint32BoundaryUintMax)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.1, 0.0), 0);
  auto out = bridge.tick(4'294'967'295ULL);
  EXPECT_EQ(out.source_stamp_ms, 4'294'967'295u);
}

TEST(CmdBridge, SourceStampUint32BoundaryWraps)
{
  CmdBridge bridge(200);
  bridge.on_cmd_vel(make_twist(0.1, 0.0), 0);
  auto out = bridge.tick(4'294'967'296ULL);   // UINT32_MAX + 1
  EXPECT_EQ(out.source_stamp_ms, 0u);
  auto out2 = bridge.tick(4'294'967'700ULL);  // UINT32_MAX + 405
  EXPECT_EQ(out2.source_stamp_ms, 404u);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
