// Roll extraction from a 21-keypoint hand (D3). Pure math, no ROS / no SHM deps.
//
// Roll-only (plan §2): the hand z is an arbitrary depth that the producer
// does NOT un-rotate together with x/y, so a 3-axis metric frame from (x,y,z) is unsafe.
// We use ONLY the 2-D in-plane angle of wrist(0)→middle_MCP(9) against image-up. This is a
// constrained-demo signal, NOT a general attitude estimate: under hand yaw/pitch the 2-D
// vector moves even when true roll is fixed. Quality gates below reject the worst of that.
//
// Coordinates: lm[i].x/y are crop-normalised in [0,1]. Camera pixels are
//   cam_x = crop_x + lm.x * crop_size,  cam_y = crop_y + lm.y * crop_size   (image y DOWN).
//
// The node owns mirror/sign/neutral/EMA/deadband/clamp/rate-limit (attitude_math.hpp);
// this header only extracts the raw camera-frame angle + runs the quality gates.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>

#include "hand_attitude_controller/hand_geometry.hpp"

namespace hand_attitude_controller {

// One landmark, crop-normalised.
struct HandLm {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

// Quantitative quality gates (D3 / D11 "quality"). Defaults mirror config phase1.yaml;
// real values are locked at calibration.
struct RollQualityCfg {
  int    min_crop_px{100};
  int    min_vec_px{30};
  int    edge_margin_px{10};
  double foreshorten_lo{0.5};
  double foreshorten_hi{2.0};
  int    open_palm_min_fingers{4};
};

enum class RollInvalid : uint8_t {
  ok = 0,
  non_finite,       // a used landmark / crop field was NaN or inf
  crop_too_small,   // crop_size < min_crop_px
  crop_edge,        // crop rect within edge_margin_px of the frame border
  vec_too_short,    // |wrist→mid_MCP| < min_vec_px
  foreshorten,      // palm_w/palm_h outside [lo, hi]
  not_open_palm,    // fewer than open_palm_min_fingers extended
};

struct RollResult {
  bool        valid{false};
  RollInvalid reason{RollInvalid::non_finite};
  double      theta{0.0};    // camera-frame roll [rad]; 0 = index pointing image-up
  // Diagnostics (populated best-effort even on some invalid paths):
  double      vec_len_px{0.0};
  double      palm_w_px{0.0};
  double      palm_h_px{0.0};
};

namespace detail {

// Adapter exposing camera-pixel points with .x/.y + size()/operator[] for build_hand_ctx.
struct CamPt { double x{0.0}; double y{0.0}; };
struct CamHand21 {
  std::array<CamPt, 21> p{};
  std::size_t size() const { return p.size(); }
  const CamPt& operator[](std::size_t i) const { return p[i]; }
};

inline bool all_finite(const std::array<HandLm, 21>& lm) {
  for (const auto& l : lm) {
    if (!std::isfinite(l.x) || !std::isfinite(l.y)) return false;
  }
  return true;
}

}  // namespace detail

// Extract the raw camera-frame roll angle and run the quality gates. Returns valid=false
// (with a reason) on any gate failure; the caller treats invalid exactly like "no hand".
//
// All gates are written as positive-acceptance comparisons (`if (!(ok)) reject`) so a NaN
// that slipped past the finite check still fails closed rather than passing a `>` test.
inline RollResult compute_roll(const std::array<HandLm, 21>& lm,
                               int crop_x, int crop_y, int crop_size,
                               int frame_w, int frame_h,
                               const RollQualityCfg& cfg) {
  RollResult r;

  // ── Validate finite + basic crop sanity BEFORE any arithmetic (D3 MAJOR). ──
  if (!detail::all_finite(lm) || crop_size <= 0 || frame_w <= 0 || frame_h <= 0) {
    r.reason = RollInvalid::non_finite;
    return r;
  }

  // ── Gate: minimum crop size. ──
  if (!(crop_size >= cfg.min_crop_px)) {
    r.reason = RollInvalid::crop_too_small;
    return r;
  }

  // ── Gate: crop rect must sit clear of the frame border (edge margin). ──
  const int m = cfg.edge_margin_px;
  const bool inside =
      (crop_x >= m) && (crop_y >= m) &&
      (crop_x + crop_size <= frame_w - m) &&
      (crop_y + crop_size <= frame_h - m);
  if (!inside) {
    r.reason = RollInvalid::crop_edge;
    return r;
  }

  // Camera pixels for every landmark.
  detail::CamHand21 cam;
  const double cs = static_cast<double>(crop_size);
  for (std::size_t i = 0; i < 21; ++i) {
    cam.p[i].x = crop_x + lm[i].x * cs;
    cam.p[i].y = crop_y + lm[i].y * cs;
  }

  // ── Roll vector: wrist(0) → middle_MCP(9). ──
  const double vx = cam.p[gesture_classifier::H_MIDDLE_MCP].x -
                    cam.p[gesture_classifier::H_WRIST].x;
  const double vy = cam.p[gesture_classifier::H_MIDDLE_MCP].y -
                    cam.p[gesture_classifier::H_WRIST].y;
  const double vlen = std::hypot(vx, vy);
  r.vec_len_px = vlen;
  if (!(vlen >= static_cast<double>(cfg.min_vec_px))) {
    r.reason = RollInvalid::vec_too_short;
    return r;
  }

  // ── Foreshortening gate: palm_w / palm_h in [lo, hi]. ──
  //   palm_w = |index_MCP → pinky_MCP|   (across the knuckles)
  //   palm_h = |wrist → middle_MCP|      (= vlen, length of palm)
  const double palm_w = std::hypot(
      cam.p[gesture_classifier::H_INDEX_MCP].x - cam.p[gesture_classifier::H_PINKY_MCP].x,
      cam.p[gesture_classifier::H_INDEX_MCP].y - cam.p[gesture_classifier::H_PINKY_MCP].y);
  const double palm_h = vlen;
  r.palm_w_px = palm_w;
  r.palm_h_px = palm_h;
  const double ratio = (palm_h > 0.0) ? (palm_w / palm_h) : 0.0;
  if (!(ratio >= cfg.foreshorten_lo && ratio <= cfg.foreshorten_hi)) {
    r.reason = RollInvalid::foreshorten;
    return r;
  }

  // ── Open-palm gate (fail-closed via build_hand_ctx on a short hand). ──
  const auto ctx = gesture_classifier::build_hand_ctx(cam);
  if (!ctx || !gesture_classifier::is_open_palm(*ctx, cfg.open_palm_min_fingers)) {
    r.reason = RollInvalid::not_open_palm;
    return r;
  }

  // ── Angle: 0 when middle_MCP is directly above the wrist (image-up). ──
  // image y is DOWN, so "up" is -vy; atan2(vx, -vy) gives clockwise-positive in image space.
  r.theta  = std::atan2(vx, -vy);
  r.valid  = true;
  r.reason = RollInvalid::ok;
  return r;
}

}  // namespace hand_attitude_controller
