// Rule-based COCO-17 keypoint -> gesture classifier (pure math).
//
// Image-coordinate convention: y grows downward, so "above shoulder" means
// wrist.y < shoulder.y. The "LEFT_*" indices follow image space (smaller x),
// which corresponds to the subject's RIGHT arm when facing the camera.
#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <vector>

#include "gesture_classifier/gesture_ids.hpp"
#include "gesture_classifier/geometry.hpp"

namespace gesture_classifier {

// One flat struct of all rule thresholds. Mirrors DEFAULT_PARAMS in rules.py.
struct Params {
  double conf_threshold            {0.30};
  // HOVER
  double hover_arm_extension       {1.50};
  double hover_y_band              {0.40};
  // CLIMB
  double climb_above_shoulder      {0.50};
  // DESCEND
  double descend_below_hip         {0.10};
  double descend_x_tolerance       {0.30};
  // YAW
  double yaw_arm_extension         {1.00};
  double yaw_y_band                {0.40};
  // FORWARD
  double forward_compression_ratio {0.40};
  double forward_y_band            {0.50};
  // LOCK_ME
  double lock_me_head_x_tol        {0.50};
  double lock_me_head_y_tol        {0.50};
  // UNLOCK
  double unlock_chest_margin       {0.05};
  // LAND
  double land_above_head_margin    {0.40};
  // RTL
  double rtl_x_tol                 {0.30};
  double rtl_y_tol                 {0.50};
  // BACKWARD (deferred — 2D ambiguous)
  bool   enable_backward           {false};
  // ORBIT family
  double orbit_elbow_y_band        {0.25};
  double orbit_upperarm_min_x      {0.40};
  double orbit_forearm_min_ratio   {0.50};
  double orbit_axis_dominance      {1.30};
};

namespace detail {

inline bool kp_ok(const KP& k, const Params& p) {
  return k.ok(p.conf_threshold);
}

template <size_t N>
inline bool all_ok(const std::vector<KP>& kpts,
                   const std::array<int, N>& idxs, const Params& p) {
  for (int i : idxs) {
    if (i < 0 || static_cast<size_t>(i) >= kpts.size()) return false;
    if (!kp_ok(kpts[i], p)) return false;
  }
  return true;
}

}  // namespace detail

// ---------------- individual rules ----------------

inline bool is_hover(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, RIGHT_SHOULDER,
                                       LEFT_WRIST, RIGHT_WRIST}, p)) return false;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rw = kpts[RIGHT_WRIST];
  const double sw = ctx.shoulder_width;
  const double th = ctx.torso_height;
  const bool left_out  = (ls.x - lw.x) > p.hover_arm_extension * sw;
  const bool right_out = (rw.x - rs.x) > p.hover_arm_extension * sw;
  const double yband   = p.hover_y_band * th;
  const bool level     = std::abs(lw.y - ls.y) < yband &&
                         std::abs(rw.y - rs.y) < yband;
  return left_out && right_out && level;
}

inline bool is_climb(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{RIGHT_SHOULDER, RIGHT_WRIST,
                                       LEFT_SHOULDER, LEFT_WRIST}, p)) return false;
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& rw = kpts[RIGHT_WRIST];
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& lw = kpts[LEFT_WRIST];
  const double th = ctx.torso_height;
  const bool right_up  = (rs.y - rw.y) > p.climb_above_shoulder * th;
  const bool left_down = lw.y > ls.y;
  return right_up && left_down;
}

inline bool is_descend(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{RIGHT_SHOULDER, RIGHT_WRIST, RIGHT_HIP}, p))
    return false;
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& rw = kpts[RIGHT_WRIST];
  const KP& rh = kpts[RIGHT_HIP];
  const double th = ctx.torso_height;
  const double sw = ctx.shoulder_width;
  const bool below   = (rw.y - rh.y) > p.descend_below_hip * th;
  const bool aligned = std::abs(rw.x - rs.x) < p.descend_x_tolerance * sw;
  return below && aligned;
}

inline bool is_yaw_left(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, LEFT_WRIST,
                                       RIGHT_SHOULDER, RIGHT_WRIST}, p)) return false;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& rw = kpts[RIGHT_WRIST];
  const double sw = ctx.shoulder_width;
  const double th = ctx.torso_height;
  const bool out_left   = (ls.x - lw.x) > p.yaw_arm_extension * sw;
  const bool level      = std::abs(lw.y - ls.y) < p.yaw_y_band * th;
  const bool right_down = rw.y > rs.y;
  return out_left && level && right_down;
}

inline bool is_yaw_right(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, LEFT_WRIST,
                                       RIGHT_SHOULDER, RIGHT_WRIST}, p)) return false;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& rw = kpts[RIGHT_WRIST];
  const double sw = ctx.shoulder_width;
  const double th = ctx.torso_height;
  const bool out_right = (rw.x - rs.x) > p.yaw_arm_extension * sw;
  const bool level     = std::abs(rw.y - rs.y) < p.yaw_y_band * th;
  const bool left_down = lw.y > ls.y;
  return out_right && level && left_down;
}

inline bool is_forward(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, RIGHT_SHOULDER,
                                       LEFT_WRIST, RIGHT_WRIST}, p)) return false;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rw = kpts[RIGHT_WRIST];
  const double sw      = ctx.shoulder_width;
  const double ratio_l = std::hypot(lw.x - ls.x, lw.y - ls.y) / sw;
  const double ratio_r = std::hypot(rw.x - rs.x, rw.y - rs.y) / sw;
  const bool compressed = ratio_l < p.forward_compression_ratio &&
                          ratio_r < p.forward_compression_ratio;
  const double yband    = p.forward_y_band * ctx.torso_height;
  const bool chest_level = std::abs(lw.y - ls.y) < yband &&
                           std::abs(rw.y - rs.y) < yband;
  return compressed && chest_level;
}

inline bool is_backward(const std::vector<KP>& kpts, const PoseCtx&, const Params& p) {
  if (!p.enable_backward) return false;
  if (!detail::all_ok(kpts, std::array{LEFT_HIP, RIGHT_HIP,
                                       LEFT_WRIST, RIGHT_WRIST}, p)) return false;
  const KP& lh = kpts[LEFT_HIP];
  const KP& rh = kpts[RIGHT_HIP];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rw = kpts[RIGHT_WRIST];
  return lw.y > lh.y && rw.y > rh.y;
}

inline bool is_lock_me(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, RIGHT_SHOULDER}, p)) return false;
  if (!ctx.nose_xy.has_value()) return false;
  const double nose_x = ctx.nose_xy->first;
  const double nose_y = ctx.nose_xy->second;
  const double x_tol  = p.lock_me_head_x_tol * ctx.shoulder_width;
  const double y_tol  = p.lock_me_head_y_tol * ctx.torso_height;

  const auto hand_at_head = [&](int wrist_idx, int shoulder_idx) {
    if (!detail::kp_ok(kpts[wrist_idx], p)) return false;
    const KP& w = kpts[wrist_idx];
    const KP& s = kpts[shoulder_idx];
    if (!(w.y < s.y)) return false;
    return std::abs(w.x - nose_x) < x_tol && std::abs(w.y - nose_y) < y_tol;
  };
  return hand_at_head(RIGHT_WRIST, RIGHT_SHOULDER) ||
         hand_at_head(LEFT_WRIST,  LEFT_SHOULDER);
}

inline bool is_unlock(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, RIGHT_SHOULDER,
                                       LEFT_WRIST, RIGHT_WRIST,
                                       LEFT_HIP, RIGHT_HIP}, p)) return false;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rw = kpts[RIGHT_WRIST];
  const KP& lh = kpts[LEFT_HIP];
  const KP& rh = kpts[RIGHT_HIP];
  const double margin = p.unlock_chest_margin * ctx.torso_height;
  const double sh_y   = std::max(ls.y, rs.y) + margin;
  const double hip_y  = std::min(lh.y, rh.y) - margin;
  const bool in_chest = (sh_y < lw.y && lw.y < hip_y) &&
                        (sh_y < rw.y && rw.y < hip_y);
  const bool crossed  = (lw.x > rs.x) && (rw.x < ls.x);
  return in_chest && crossed;
}

inline bool is_land(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, RIGHT_SHOULDER,
                                       LEFT_WRIST, RIGHT_WRIST}, p)) return false;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rw = kpts[RIGHT_WRIST];
  double ceiling_y;
  if (ctx.nose_xy.has_value()) {
    ceiling_y = ctx.nose_xy->second;
  } else {
    ceiling_y = std::min(ls.y, rs.y) - p.land_above_head_margin * ctx.torso_height;
  }
  const bool above   = (lw.y < ceiling_y) && (rw.y < ceiling_y);
  const bool crossed = (lw.x > rs.x) && (rw.x < ls.x);
  return above && crossed;
}

inline bool is_rtl(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  if (!ctx.nose_xy.has_value()) return false;
  if (!detail::all_ok(kpts, std::array{LEFT_WRIST, RIGHT_WRIST}, p)) return false;
  const double nose_x = ctx.nose_xy->first;
  const double nose_y = ctx.nose_xy->second;
  const double sw     = ctx.shoulder_width;
  const double hh     = std::max(ctx.head_height, 1.0);
  const double x_tol  = p.rtl_x_tol * sw;
  const double y_tol  = p.rtl_y_tol * hh;
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rw = kpts[RIGHT_WRIST];
  return std::abs(lw.x - nose_x) < x_tol && std::abs(lw.y - nose_y) < y_tol &&
         std::abs(rw.x - nose_x) < x_tol && std::abs(rw.y - nose_y) < y_tol;
}

// ---- ORBIT family --------------------------------------------------------

struct OrbitGate {
  bool ok{false};
  // ls, le, lw — image-LEFT shoulder, elbow, wrist.
  KP ls, le, lw;
};

inline OrbitGate orbit_common_gate(const std::vector<KP>& kpts,
                                    const PoseCtx& ctx, const Params& p) {
  OrbitGate g{};
  if (!detail::all_ok(kpts, std::array{LEFT_SHOULDER, LEFT_ELBOW, LEFT_WRIST,
                                       RIGHT_SHOULDER, RIGHT_WRIST}, p)) return g;
  const KP& ls = kpts[LEFT_SHOULDER];
  const KP& le = kpts[LEFT_ELBOW];
  const KP& lw = kpts[LEFT_WRIST];
  const KP& rs = kpts[RIGHT_SHOULDER];
  const KP& rw = kpts[RIGHT_WRIST];
  if (std::abs(le.y - ls.y) > p.orbit_elbow_y_band * ctx.torso_height) return g;
  if ((ls.x - le.x) < p.orbit_upperarm_min_x * ctx.shoulder_width) return g;
  if (rw.y <= rs.y) return g;  // other arm must hang
  g.ok = true; g.ls = ls; g.le = le; g.lw = lw;
  return g;
}

inline bool is_orbit_up(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  const auto g = orbit_common_gate(kpts, ctx, p);
  if (!g.ok) return false;
  const double dy = g.le.y - g.lw.y;        // image y down → +dy means wrist above
  const double dx = std::abs(g.lw.x - g.le.x);
  if (dy < p.orbit_forearm_min_ratio * ctx.arm_length_ref) return false;
  return dy > p.orbit_axis_dominance * dx;
}

inline bool is_orbit_down(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  const auto g = orbit_common_gate(kpts, ctx, p);
  if (!g.ok) return false;
  const double dy = g.lw.y - g.le.y;
  const double dx = std::abs(g.lw.x - g.le.x);
  if (dy < p.orbit_forearm_min_ratio * ctx.arm_length_ref) return false;
  return dy > p.orbit_axis_dominance * dx;
}

inline bool is_orbit_left(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  const auto g = orbit_common_gate(kpts, ctx, p);
  if (!g.ok) return false;
  const double dx = g.lw.x - g.le.x;        // +dx means wrist to image-RIGHT of elbow
  const double dy = std::abs(g.lw.y - g.le.y);
  if (dx < p.orbit_forearm_min_ratio * ctx.arm_length_ref) return false;
  return dx > p.orbit_axis_dominance * dy;
}

inline bool is_orbit_right(const std::vector<KP>& kpts, const PoseCtx& ctx, const Params& p) {
  const auto g = orbit_common_gate(kpts, ctx, p);
  if (!g.ok) return false;
  const double dx = g.le.x - g.lw.x;
  const double dy = std::abs(g.lw.y - g.le.y);
  if (dx < p.orbit_forearm_min_ratio * ctx.arm_length_ref) return false;
  return dx > p.orbit_axis_dominance * dy;
}

// ---- priority-ordered registry & classify() ------------------------------

using RuleFn = bool (*)(const std::vector<KP>&, const PoseCtx&, const Params&);

inline const std::vector<std::pair<uint8_t, RuleFn>>& RULES() {
  static const std::vector<std::pair<uint8_t, RuleFn>> v = {
    {O_ARMS_CROSSED_CHEST,        is_land},
    {O_HANDS_ON_HEAD,         is_rtl},
    {O_FIST,      is_unlock},
    {O_OPEN_PALM,     is_lock_me},
    {O_T_POSE,       is_hover},
    // ORBIT family must precede CLIMB/DESCEND/YAW so bent-forearm poses are
    // not absorbed by the looser legacy rules.
    {O_RIGHT_FOREARM_UP,    is_orbit_up},
    {O_RIGHT_FOREARM_DOWN,  is_orbit_down},
    {O_RIGHT_FOREARM_ACROSS_CHEST,  is_orbit_left},
    {O_RIGHT_FOREARM_OUT, is_orbit_right},
    {O_RIGHT_ARM_RAISED,       is_climb},
    {O_RIGHT_ARM_LOWERED,     is_descend},
    {O_LEFT_ARM_EXTENDED,    is_yaw_left},
    {O_RIGHT_ARM_EXTENDED,   is_yaw_right},
    {O_BOTH_ARMS_FORWARD,     is_forward},
    {O_BOTH_ARMS_BACK,    is_backward},
  };
  return v;
}

// Returns O_NONE on empty context or no matching rule. When `enabled` is
// non-empty, only listed ids are considered.
inline uint8_t classify(const std::vector<KP>& kpts,
                        const std::optional<PoseCtx>& ctx,
                        const Params& params,
                        const std::set<uint8_t>* enabled = nullptr) {
  if (!ctx.has_value()) return O_NONE;
  for (const auto& [gid, fn] : RULES()) {
    if (enabled && enabled->find(gid) == enabled->end()) continue;
    if (fn(kpts, *ctx, params)) return gid;
  }
  return O_NONE;
}

}  // namespace gesture_classifier
