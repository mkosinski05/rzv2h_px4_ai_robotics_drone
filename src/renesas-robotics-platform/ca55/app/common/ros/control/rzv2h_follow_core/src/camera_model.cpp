#include "rzv2h_follow_core/camera_model.hpp"

#include <cmath>

namespace rzv2h_follow_core {

CameraModel::CameraModel(const CameraIntrinsics& intrinsics, const CameraToBody& mount)
    : intrinsics_(intrinsics), mount_(mount) {}

double CameraModel::bearing_yaw(double cx_norm) const {
  const double pixel_offset = cx_norm * 0.5 * static_cast<double>(intrinsics_.width);
  return std::atan2(pixel_offset, intrinsics_.fx);
}

double CameraModel::bearing_pitch(double cy_norm) const {
  const double pixel_offset = cy_norm * 0.5 * static_cast<double>(intrinsics_.height);
  return std::atan2(pixel_offset, intrinsics_.fy);
}

double CameraModel::body_frame_yaw(double cam_yaw_rad) const {
  return cam_yaw_rad + mount_.yaw_rad;
}

}  // namespace rzv2h_follow_core
