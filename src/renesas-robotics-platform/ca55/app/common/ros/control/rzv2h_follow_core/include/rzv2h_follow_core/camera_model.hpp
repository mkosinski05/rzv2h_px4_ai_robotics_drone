#pragma once

#include <cstdint>

// Product-neutral pinhole camera model + mount geometry. Extracted verbatim from the drone
// px4_follower/src/camera_model.{hpp,cpp} (Phase 4); namespace changed to rzv2h_follow_core.

namespace rzv2h_follow_core {

struct CameraIntrinsics {
  uint32_t width;
  uint32_t height;
  double fx;
  double fy;
  double cx;
  double cy;
};

struct CameraToBody {
  double pitch_rad;
  double yaw_rad;
  double roll_rad;
};

class CameraModel {
public:
  CameraModel(const CameraIntrinsics& intrinsics, const CameraToBody& mount);

  const CameraIntrinsics& intrinsics() const { return intrinsics_; }
  const CameraToBody& mount() const { return mount_; }

  // Convert a pixel column offset (cx_norm in [-1,1]) to a horizontal bearing
  // in the camera frame [rad]. Sign: positive = target is to the right of the optical axis.
  double bearing_yaw(double cx_norm) const;

  // Convert a pixel row offset (cy_norm in [-1,1]) to a vertical bearing
  // in the camera frame [rad]. Sign: positive = target is below the optical axis.
  double bearing_pitch(double cy_norm) const;

  // Add the camera-to-body yaw mount offset to a camera-frame yaw bearing.
  // This is the angle the drone body must rotate to put the target on the body forward axis.
  double body_frame_yaw(double cam_yaw_rad) const;

private:
  CameraIntrinsics intrinsics_;
  CameraToBody mount_;
};

}  // namespace rzv2h_follow_core
