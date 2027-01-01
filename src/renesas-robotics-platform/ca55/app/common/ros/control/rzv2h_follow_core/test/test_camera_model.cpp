#include "rzv2h_follow_core/camera_model.hpp"

#include <gtest/gtest.h>

#include <cmath>

using namespace rzv2h_follow_core;

namespace {
CameraModel make() {
  CameraIntrinsics in{640, 480, /*fx*/600.0, /*fy*/600.0, /*cx*/320.0, /*cy*/240.0};
  CameraToBody mount{/*pitch*/0.0, /*yaw*/0.1, /*roll*/0.0};
  return CameraModel(in, mount);
}
}

TEST(CameraModel, BearingYawCenterIsZero) {
  EXPECT_NEAR(make().bearing_yaw(0.0), 0.0, 1e-12);
}
TEST(CameraModel, BearingYawSignAndValue) {
  auto m = make();
  // cx_norm=1 -> pixel_offset = 0.5*640 = 320 -> atan2(320,600)
  EXPECT_NEAR(m.bearing_yaw(1.0), std::atan2(320.0, 600.0), 1e-12);
  EXPECT_GT(m.bearing_yaw(1.0), 0.0);    // right of axis -> positive
  EXPECT_LT(m.bearing_yaw(-1.0), 0.0);
}
TEST(CameraModel, BearingPitchSignAndValue) {
  auto m = make();
  // cy_norm=1 -> pixel_offset = 0.5*480 = 240 -> atan2(240,600)
  EXPECT_NEAR(m.bearing_pitch(1.0), std::atan2(240.0, 600.0), 1e-12);
  EXPECT_GT(m.bearing_pitch(1.0), 0.0);  // below axis -> positive
}
TEST(CameraModel, BodyFrameYawAddsMountOffset) {
  auto m = make();  // mount yaw = 0.1
  EXPECT_NEAR(m.body_frame_yaw(0.3), 0.4, 1e-12);
}
