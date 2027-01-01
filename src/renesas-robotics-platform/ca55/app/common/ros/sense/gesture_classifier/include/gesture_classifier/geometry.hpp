// COCO-17 keypoint geometry helpers. Pure math, no ROS dependency.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

namespace gesture_classifier {

// COCO-17 keypoint indices.
inline constexpr int NOSE           = 0;
inline constexpr int LEFT_EYE       = 1;
inline constexpr int RIGHT_EYE      = 2;
inline constexpr int LEFT_EAR       = 3;
inline constexpr int RIGHT_EAR      = 4;
inline constexpr int LEFT_SHOULDER  = 5;
inline constexpr int RIGHT_SHOULDER = 6;
inline constexpr int LEFT_ELBOW     = 7;
inline constexpr int RIGHT_ELBOW    = 8;
inline constexpr int LEFT_WRIST     = 9;
inline constexpr int RIGHT_WRIST    = 10;
inline constexpr int LEFT_HIP       = 11;
inline constexpr int RIGHT_HIP      = 12;
inline constexpr int LEFT_KNEE      = 13;
inline constexpr int RIGHT_KNEE     = 14;
inline constexpr int LEFT_ANKLE     = 15;
inline constexpr int RIGHT_ANKLE    = 16;

inline constexpr double kDefaultConfThreshold = 0.3;

struct KP {
  double x{0.0};
  double y{0.0};
  double confidence{0.0};

  bool ok(double threshold = kDefaultConfThreshold) const {
    return confidence >= threshold;
  }
};

// Derived geometry. has_value() == false → not enough evidence to trust.
struct PoseCtx {
  double shoulder_width{0.0};
  double torso_height{0.0};
  double arm_length_ref{0.0};
  std::optional<std::pair<double, double>> nose_xy{};
  double head_height{0.0};
};

inline double kp_hypot(const KP& a, const KP& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline std::pair<double, double> avg_xy(const KP& a, const KP& b) {
  return {(a.x + b.x) * 0.5, (a.y + b.y) * 0.5};
}

// Returns std::nullopt when shoulders+at-least-one-hip are not confidently
// visible, or geometry collapses to zero size.
inline std::optional<PoseCtx> build_ctx(const std::vector<KP>& kpts,
                                        double conf = kDefaultConfThreshold) {
  if (kpts.size() < 17) return std::nullopt;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& lh = kpts[LEFT_HIP];
  const KP& rh = kpts[RIGHT_HIP];

  if (!(ls.ok(conf) && rs.ok(conf))) return std::nullopt;
  if (!(lh.ok(conf) || rh.ok(conf))) return std::nullopt;

  const double shoulder_width = std::hypot(ls.x - rs.x, ls.y - rs.y);
  if (shoulder_width < 1.0) return std::nullopt;

  const auto sh_mid = avg_xy(ls, rs);
  std::pair<double, double> hip_mid;
  if (lh.ok(conf) && rh.ok(conf)) {
    hip_mid = avg_xy(lh, rh);
  } else if (lh.ok(conf)) {
    hip_mid = {lh.x, lh.y};
  } else {
    hip_mid = {rh.x, rh.y};
  }
  const double torso_height = std::hypot(sh_mid.first - hip_mid.first,
                                         sh_mid.second - hip_mid.second);
  if (torso_height < 1.0) return std::nullopt;

  const KP& re = kpts[RIGHT_ELBOW];
  const KP& le = kpts[LEFT_ELBOW];
  double arm_ref;
  if (re.ok(conf)) {
    arm_ref = std::hypot(rs.x - re.x, rs.y - re.y);
  } else if (le.ok(conf)) {
    arm_ref = std::hypot(ls.x - le.x, ls.y - le.y);
  } else {
    arm_ref = shoulder_width * 0.7;
  }
  if (arm_ref < 1.0) arm_ref = shoulder_width * 0.7;

  PoseCtx ctx;
  ctx.shoulder_width = shoulder_width;
  ctx.torso_height   = torso_height;
  ctx.arm_length_ref = arm_ref;

  const KP& nose = kpts[NOSE];
  if (nose.ok(conf)) {
    ctx.nose_xy   = std::make_pair(nose.x, nose.y);
    ctx.head_height = std::abs(sh_mid.second - nose.y);
  } else {
    ctx.head_height = torso_height * 0.3;
  }
  return ctx;
}

}  // namespace gesture_classifier
