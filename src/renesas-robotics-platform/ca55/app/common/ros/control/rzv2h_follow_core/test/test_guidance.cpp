#include "rzv2h_follow_core/guidance.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace rzv2h_follow_core;

namespace {
constexpr double kPi = 3.14159265358979323846;
}

// ── bbox_distance_m: slant = (height*fy)/px; invalid inputs -> NaN ──
TEST(Guidance, BboxDistanceValid) {
  // 1.7 m tall object, fy=600, bbox 100 px -> 10.2 m
  EXPECT_NEAR(bbox_distance_m(100.0, 600.0, 1.7), (1.7 * 600.0) / 100.0, 1e-9);
}
TEST(Guidance, BboxDistanceInvalidIsNan) {
  EXPECT_TRUE(std::isnan(bbox_distance_m(0.0, 600.0, 1.7)));
  EXPECT_TRUE(std::isnan(bbox_distance_m(100.0, 0.0, 1.7)));
  EXPECT_TRUE(std::isnan(bbox_distance_m(100.0, 600.0, 0.0)));
  EXPECT_TRUE(std::isnan(bbox_distance_m(-5.0, 600.0, 1.7)));
}

// ── horizontal_range_m: slant*cos(pitch); non-finite slant -> NaN ──
TEST(Guidance, HorizontalRange) {
  EXPECT_NEAR(horizontal_range_m(10.0, 0.0), 10.0, 1e-9);
  EXPECT_NEAR(horizontal_range_m(10.0, kPi / 3.0), 10.0 * std::cos(kPi / 3.0), 1e-9);  // 5.0
  EXPECT_TRUE(std::isnan(horizontal_range_m(std::nan(""), 0.1)));
}

// ── ground_range_from_foot_m: alt/tan(pitch); guards -> NaN ──
TEST(Guidance, GroundRangeFromFoot) {
  EXPECT_NEAR(ground_range_from_foot_m(kPi / 4.0, 5.0), 5.0, 1e-9);  // tan(45)=1
  EXPECT_TRUE(std::isnan(ground_range_from_foot_m(0.0, 5.0)));        // foot at horizon
  EXPECT_TRUE(std::isnan(ground_range_from_foot_m(-0.1, 5.0)));       // foot above horizon
  EXPECT_TRUE(std::isnan(ground_range_from_foot_m(kPi / 4.0, 0.0)));  // on the ground
}

// ── lpf_update: tau<=0 passthrough; converges toward sample ──
TEST(Guidance, LpfPassthroughWhenDisabled) {
  EXPECT_EQ(lpf_update(0.0, 7.0, 0.01, 0.0), 7.0);
  EXPECT_EQ(lpf_update(0.0, 7.0, 0.0, 0.5), 7.0);
}
TEST(Guidance, LpfStepTowardSample) {
  // alpha = dt/(tau+dt) = 0.1/(0.9+0.1) = 0.1 -> prev + 0.1*(10-0)=1.0
  EXPECT_NEAR(lpf_update(0.0, 10.0, 0.1, 0.9), 1.0, 1e-9);
}

// ── PIController: deadband -> 0, proportional, integral clamp, saturation ──
TEST(PI, DeadbandZerosOutputAndFreezesIntegrator) {
  PIController c({/*kp*/1.0, /*ki*/1.0, /*deadband*/0.5, -10, 10, -5, 5});
  EXPECT_EQ(c.step(0.4, 0.1), 0.0);
  EXPECT_EQ(c.integral(), 0.0);  // frozen inside deadband
}
TEST(PI, ProportionalPlusIntegral) {
  PIController c({2.0, 1.0, 0.0, -100, 100, -100, 100});
  // error=3, dt=0.5 -> integ=1.5 -> out = 2*3 + 1*1.5 = 7.5
  EXPECT_NEAR(c.step(3.0, 0.5), 7.5, 1e-9);
}
TEST(PI, IntegralClampAndOutputSaturation) {
  PIController c({1.0, 1.0, 0.0, /*out*/-2.0, 2.0, /*i*/-1.0, 1.0});
  // big error over time: integ clamps to i_max=1; out clamps to out_max=2
  for (int i = 0; i < 100; ++i) c.step(10.0, 0.1);
  EXPECT_LE(c.integral(), 1.0 + 1e-9);
  EXPECT_NEAR(c.step(10.0, 0.1), 2.0, 1e-9);
}
TEST(PI, ResetClearsIntegrator) {
  PIController c({1.0, 1.0, 0.0, -100, 100, -100, 100});
  c.step(5.0, 1.0);
  EXPECT_GT(c.integral(), 0.0);
  c.reset();
  EXPECT_EQ(c.integral(), 0.0);
}

// ── slew: rate-limited approach; rate<=0 passthrough ──
TEST(Guidance, SlewLimitsStep) {
  // rate 2/s, dt 0.5 -> max step 1.0; from 0 toward 5 -> 1.0
  EXPECT_NEAR(slew(0.0, 5.0, 2.0, 0.5), 1.0, 1e-9);
  EXPECT_NEAR(slew(0.0, -5.0, 2.0, 0.5), -1.0, 1e-9);
  EXPECT_NEAR(slew(0.0, 0.3, 2.0, 0.5), 0.3, 1e-9);  // within step -> reach target
  EXPECT_EQ(slew(0.0, 5.0, 0.0, 0.5), 5.0);          // rate<=0 passthrough
}

// ── body_to_ned_xy: yaw=0 identity; yaw=90deg rotates forward->east ──
TEST(Guidance, BodyToNedRotation) {
  auto a = body_to_ned_xy(2.0, 1.0, 0.0);
  EXPECT_NEAR(a.x, 2.0, 1e-9);   // north = forward
  EXPECT_NEAR(a.y, 1.0, 1e-9);   // east  = right
  auto b = body_to_ned_xy(1.0, 0.0, kPi / 2.0);
  EXPECT_NEAR(b.x, 0.0, 1e-9);   // north
  EXPECT_NEAR(b.y, 1.0, 1e-9);   // east  (facing east, forward maps to +E)
}
