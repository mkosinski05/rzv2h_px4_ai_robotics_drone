#pragma once

// Phase 5 relink: re-export shim over rzv2h_follow_core's camera model (see guidance.hpp).
// Implementations live in rzv2h_follow_core; the old local camera_model.cpp/.hpp body was removed.

#include "rzv2h_follow_core/camera_model.hpp"

namespace px4_follower {
using rzv2h_follow_core::CameraIntrinsics;
using rzv2h_follow_core::CameraToBody;
using rzv2h_follow_core::CameraModel;
}  // namespace px4_follower
