#pragma once

// Phase 5 relink: px4_follower now consumes the product-neutral rzv2h_follow_core library
// (app/common/ros/control). This header is a thin re-export shim so the node code
// (follower_node.*, px4_follower_node.cpp) keeps compiling unchanged with px4_follower::<symbol>.
// Implementations live in rzv2h_follow_core; the old local guidance.cpp/.hpp body was removed.

#include "rzv2h_follow_core/guidance.hpp"

namespace px4_follower {
using rzv2h_follow_core::PIGains;
using rzv2h_follow_core::PIController;
using rzv2h_follow_core::Vec2;
using rzv2h_follow_core::bbox_distance_m;
using rzv2h_follow_core::horizontal_range_m;
using rzv2h_follow_core::ground_range_from_foot_m;
using rzv2h_follow_core::lpf_update;
using rzv2h_follow_core::slew;
using rzv2h_follow_core::body_to_ned_xy;
}  // namespace px4_follower
