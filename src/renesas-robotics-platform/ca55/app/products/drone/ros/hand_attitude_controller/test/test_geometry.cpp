// Roll extraction + quality gates (D3).
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include "hand_attitude_controller/hand_orientation.hpp"

namespace hac = hand_attitude_controller;

namespace {
constexpr int kCropX = 200, kCropY = 200, kCrop = 200;
constexpr int kFrameW = 640, kFrameH = 480;

// A vertical, open-palm right hand in crop-normalised [0,1] coords (y DOWN).
std::array<hac::HandLm, 21> upright_open_palm() {
  std::array<hac::HandLm, 21> lm{};
  auto set = [&](int i, double x, double y) { lm[i] = {x, y, 0.0}; };
  set(0, 0.50, 0.90);                                   // wrist
  set(1, 0.40, 0.80); set(2, 0.36, 0.72); set(3, 0.33, 0.66); set(4, 0.30, 0.60);  // thumb
  set(5, 0.42, 0.55); set(6, 0.42, 0.42); set(7, 0.42, 0.32); set(8, 0.42, 0.22);  // index
  set(9, 0.50, 0.55); set(10, 0.50, 0.40); set(11, 0.50, 0.30); set(12, 0.50, 0.18);// middle
  set(13, 0.58, 0.55); set(14, 0.58, 0.42); set(15, 0.58, 0.32); set(16, 0.58, 0.22);// ring
  set(17, 0.66, 0.57); set(18, 0.66, 0.46); set(19, 0.66, 0.38); set(20, 0.66, 0.30);// pinky
  return lm;
}

// Rotate every landmark about the wrist by angle a (image plane). Because the whole hand
// rotates rigidly, compute_roll's theta == a exactly (atan2 derivation in the test notes).
std::array<hac::HandLm, 21> rotate(const std::array<hac::HandLm, 21>& in, double a) {
  std::array<hac::HandLm, 21> out = in;
  const double wx = in[0].x, wy = in[0].y;
  const double c = std::cos(a), s = std::sin(a);
  for (int i = 0; i < 21; ++i) {
    const double dx = in[i].x - wx, dy = in[i].y - wy;
    out[i].x = wx + (c * dx - s * dy);
    out[i].y = wy + (s * dx + c * dy);
  }
  return out;
}
}  // namespace

TEST(Geometry, UprightValidZeroTheta) {
  const auto r = hac::compute_roll(upright_open_palm(), kCropX, kCropY, kCrop,
                                   kFrameW, kFrameH, {});
  ASSERT_TRUE(r.valid) << "reason=" << static_cast<int>(r.reason);
  EXPECT_NEAR(r.theta, 0.0, 1e-6);
}

TEST(Geometry, RotationGivesSignedTheta) {
  for (double a : {-0.4, -0.2, 0.15, 0.3}) {
    const auto r = hac::compute_roll(rotate(upright_open_palm(), a), kCropX, kCropY, kCrop,
                                     kFrameW, kFrameH, {});
    ASSERT_TRUE(r.valid) << "a=" << a << " reason=" << static_cast<int>(r.reason);
    EXPECT_NEAR(r.theta, a, 1e-5) << "a=" << a;
  }
}

TEST(Geometry, RejectsSmallCrop) {
  const auto r = hac::compute_roll(upright_open_palm(), kCropX, kCropY, /*crop=*/80,
                                   kFrameW, kFrameH, {});
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason, hac::RollInvalid::crop_too_small);
}

TEST(Geometry, RejectsEdgeCrop) {
  // crop_x within the edge margin of the left border.
  const auto r = hac::compute_roll(upright_open_palm(), /*crop_x=*/2, kCropY, kCrop,
                                   kFrameW, kFrameH, {});
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason, hac::RollInvalid::crop_edge);
}

TEST(Geometry, RejectsShortVector) {
  // Collapse the hand so |wrist→mid_MCP| is tiny.
  auto lm = upright_open_palm();
  for (auto& p : lm) { p.x = 0.5; p.y = 0.5; }
  const auto r = hac::compute_roll(lm, kCropX, kCropY, kCrop, kFrameW, kFrameH, {});
  EXPECT_FALSE(r.valid);
  // crop is fine; first failing positive-acceptance gate is the short vector.
  EXPECT_EQ(r.reason, hac::RollInvalid::vec_too_short);
}

TEST(Geometry, RejectsNonFinite) {
  auto lm = upright_open_palm();
  lm[9].x = std::numeric_limits<double>::quiet_NaN();
  const auto r = hac::compute_roll(lm, kCropX, kCropY, kCrop, kFrameW, kFrameH, {});
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason, hac::RollInvalid::non_finite);
}

TEST(Geometry, RejectsFist) {
  // Curl all fingertips back near the wrist → not open palm.
  auto lm = upright_open_palm();
  for (int tip : {4, 8, 12, 16, 20}) { lm[tip] = {0.50, 0.78, 0.0}; }
  const auto r = hac::compute_roll(lm, kCropX, kCropY, kCrop, kFrameW, kFrameH, {});
  EXPECT_FALSE(r.valid);
  EXPECT_EQ(r.reason, hac::RollInvalid::not_open_palm);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
