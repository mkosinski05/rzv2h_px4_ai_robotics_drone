// q_d (Hamilton [w,x,y,z]) construction + yaw extraction (D4).
#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "hand_attitude_controller/attitude_math.hpp"

namespace hac = hand_attitude_controller;

namespace {
constexpr double kDeg2Rad = M_PI / 180.0;
}

TEST(Qd, Identity) {
  const hac::Quat q = hac::quat_from_euler(0.0, 0.0, 0.0);
  EXPECT_NEAR(q.w, 1.0, 1e-12);
  EXPECT_NEAR(q.x, 0.0, 1e-12);
  EXPECT_NEAR(q.y, 0.0, 1e-12);
  EXPECT_NEAR(q.z, 0.0, 1e-12);
}

// Anchor value from the plan (matrix::Quaternion(Euler(15°,0,0))).
TEST(Qd, PlusRoll15) {
  const hac::Quat q = hac::quat_from_euler(15.0 * kDeg2Rad, 0.0, 0.0);
  EXPECT_NEAR(q.w, 0.99144486, 1e-6);
  EXPECT_NEAR(q.x, 0.13052619, 1e-6);
  EXPECT_NEAR(q.y, 0.0, 1e-9);
  EXPECT_NEAR(q.z, 0.0, 1e-9);
}

TEST(Qd, MinusRoll15) {
  const hac::Quat q = hac::quat_from_euler(-15.0 * kDeg2Rad, 0.0, 0.0);
  EXPECT_NEAR(q.w, 0.99144486, 1e-6);
  EXPECT_NEAR(q.x, -0.13052619, 1e-6);
  EXPECT_NEAR(q.y, 0.0, 1e-9);
  EXPECT_NEAR(q.z, 0.0, 1e-9);
}

// q_d storage order MUST be [w,x,y,z]: w (a near-1 cosine) leads, the roll axis lands in x.
TEST(Qd, StorageOrderWXYZ) {
  const hac::Quat q = hac::quat_from_euler(15.0 * kDeg2Rad, 0.0, 0.0);
  const std::array<float, 4> q_d = {static_cast<float>(q.w), static_cast<float>(q.x),
                                    static_cast<float>(q.y), static_cast<float>(q.z)};
  EXPECT_GT(q_d[0], 0.9f);   // w
  EXPECT_GT(q_d[1], 0.0f);   // x (roll)
  EXPECT_NEAR(q_d[2], 0.0f, 1e-6f);
  EXPECT_NEAR(q_d[3], 0.0f, 1e-6f);
}

TEST(Qd, YawRoundTrip) {
  for (double yaw_deg : {-170.0, -90.0, -10.0, 0.0, 30.0, 90.0, 175.0}) {
    const double yaw = yaw_deg * kDeg2Rad;
    const hac::Quat q = hac::quat_from_euler(0.0, 0.0, yaw);
    const double y2 = hac::yaw_from_quat(q.w, q.x, q.y, q.z);
    EXPECT_NEAR(hac::wrap_pi(y2 - yaw), 0.0, 1e-9) << "yaw_deg=" << yaw_deg;
  }
}

// Roll-only setpoint with a non-zero vehicle yaw must keep that yaw (level ≠ yaw 0).
TEST(Qd, RollPreservesYaw) {
  const double yaw = 1.2;  // rad
  const hac::Quat q = hac::quat_from_euler(10.0 * kDeg2Rad, 0.0, yaw);
  EXPECT_NEAR(hac::wrap_pi(hac::yaw_from_quat(q.w, q.x, q.y, q.z) - yaw), 0.0, 1e-6);
}

TEST(Math, WrapPiSeam) {
  // 359° and 1° differ by 2°, not 358°.
  const double a = 359.0 * kDeg2Rad;
  const double b = 1.0 * kDeg2Rad;
  EXPECT_NEAR(std::fabs(hac::wrap_pi(a - b)) / kDeg2Rad, 2.0, 1e-6);
}

TEST(Math, DeadbandContinuous) {
  const double db = 0.05;
  EXPECT_EQ(hac::apply_deadband(0.03, db), 0.0);
  EXPECT_NEAR(hac::apply_deadband(0.05, db), 0.0, 1e-12);   // continuous at edge
  EXPECT_NEAR(hac::apply_deadband(0.10, db), 0.05, 1e-12);
  EXPECT_NEAR(hac::apply_deadband(-0.10, db), -0.05, 1e-12);
}

TEST(Math, RateLimit) {
  // 0 → 1 at 2/s over 0.1 s: max step 0.2.
  EXPECT_NEAR(hac::rate_limit(0.0, 1.0, 2.0, 0.1), 0.2, 1e-12);
  EXPECT_NEAR(hac::rate_limit(0.0, 0.1, 2.0, 0.1), 0.1, 1e-12);  // within step → target
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
