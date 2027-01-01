// MediaPipe 21-keypoint hand geometry. Pure math, no ROS dependency.
//
// VENDORED (PR1) from app/common/ros/sense/gesture_classifier/include/gesture_classifier/
// hand_geometry.hpp. The gesture_classifier CMake does not export its include tree as an
// ament dependency (it only install(DIRECTORY include/ ...) for its own consumers via the
// install path, not via ament_export_include_directories on a target), so a clean
// find_package(gesture_classifier) cannot resolve this header for an external package.
// Rather than add a build edge on the whole classifier package for one pure-math header,
// PR1 vendors the minimal pure-math subset here. A shared hand-geometry package is left for
// a later refactor (see plan §"Critical files").
//
// Kept namespace-identical (gesture_classifier) so the math reads the same on both sides and
// a future de-vendor is a pure include swap. Only the open-palm / fist / ctx-builder pieces
// the controller needs are carried over.
//
// Landmark order:
//   0:WRIST
//   1..4:  THUMB CMC/MCP/IP/TIP
//   5..8:  INDEX MCP/PIP/DIP/TIP
//   9..12: MIDDLE MCP/PIP/DIP/TIP
//   13..16: RING MCP/PIP/DIP/TIP
//   17..20: PINKY MCP/PIP/DIP/TIP
#pragma once

#include <cmath>
#include <optional>
#include <cstddef>

namespace gesture_classifier {

inline constexpr int H_WRIST       = 0;
inline constexpr int H_THUMB_CMC   = 1;
inline constexpr int H_THUMB_MCP   = 2;
inline constexpr int H_THUMB_IP    = 3;
inline constexpr int H_THUMB_TIP   = 4;
inline constexpr int H_INDEX_MCP   = 5;
inline constexpr int H_INDEX_PIP   = 6;
inline constexpr int H_INDEX_DIP   = 7;
inline constexpr int H_INDEX_TIP   = 8;
inline constexpr int H_MIDDLE_MCP  = 9;
inline constexpr int H_MIDDLE_PIP  = 10;
inline constexpr int H_MIDDLE_DIP  = 11;
inline constexpr int H_MIDDLE_TIP  = 12;
inline constexpr int H_RING_MCP    = 13;
inline constexpr int H_RING_PIP    = 14;
inline constexpr int H_RING_DIP    = 15;
inline constexpr int H_RING_TIP    = 16;
inline constexpr int H_PINKY_MCP   = 17;
inline constexpr int H_PINKY_PIP   = 18;
inline constexpr int H_PINKY_DIP   = 19;
inline constexpr int H_PINKY_TIP   = 20;

struct HandPt {
  double x{0.0};
  double y{0.0};
};

inline double hand_dist(const HandPt& a, const HandPt& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline bool finger_extended(const HandPt& w, const HandPt& mcp, const HandPt& tip,
                            double ratio = 1.55) {
  const double d_mcp = hand_dist(w, mcp);
  if (d_mcp < 1.0) return false;
  return hand_dist(w, tip) > d_mcp * ratio;
}

inline bool thumb_extended(const HandPt& w, const HandPt& mcp, const HandPt& tip,
                           double ratio = 1.4) {
  const double d_mcp = hand_dist(w, mcp);
  if (d_mcp < 1.0) return false;
  return hand_dist(w, tip) > d_mcp * ratio;
}

struct HandCtx {
  bool   thumb_ext{false};
  bool   index_ext{false};
  bool   middle_ext{false};
  bool   ring_ext{false};
  bool   pinky_ext{false};
  double palm_w{0.0};
};

// Kp21::operator[] returns something with .x, .y; Kp21::size() returns count.
// Fail closed (std::nullopt) on a short hand so is_open_palm / is_fist evaluate false.
template <typename Kp21>
inline std::optional<HandCtx> build_hand_ctx(const Kp21& kps, double ratio = 1.55) {
  if (kps.size() < 21) return std::nullopt;  // fail closed
  const HandPt w  {static_cast<double>(kps[H_WRIST].x),       static_cast<double>(kps[H_WRIST].y)};
  const HandPt tm {static_cast<double>(kps[H_THUMB_MCP].x),   static_cast<double>(kps[H_THUMB_MCP].y)};
  const HandPt tt {static_cast<double>(kps[H_THUMB_TIP].x),   static_cast<double>(kps[H_THUMB_TIP].y)};
  const HandPt im {static_cast<double>(kps[H_INDEX_MCP].x),   static_cast<double>(kps[H_INDEX_MCP].y)};
  const HandPt it {static_cast<double>(kps[H_INDEX_TIP].x),   static_cast<double>(kps[H_INDEX_TIP].y)};
  const HandPt mm {static_cast<double>(kps[H_MIDDLE_MCP].x),  static_cast<double>(kps[H_MIDDLE_MCP].y)};
  const HandPt mt {static_cast<double>(kps[H_MIDDLE_TIP].x),  static_cast<double>(kps[H_MIDDLE_TIP].y)};
  const HandPt rm {static_cast<double>(kps[H_RING_MCP].x),    static_cast<double>(kps[H_RING_MCP].y)};
  const HandPt rt {static_cast<double>(kps[H_RING_TIP].x),    static_cast<double>(kps[H_RING_TIP].y)};
  const HandPt pm {static_cast<double>(kps[H_PINKY_MCP].x),   static_cast<double>(kps[H_PINKY_MCP].y)};
  const HandPt pt {static_cast<double>(kps[H_PINKY_TIP].x),   static_cast<double>(kps[H_PINKY_TIP].y)};

  HandCtx c;
  c.thumb_ext  = thumb_extended(w, tm, tt, 1.4);
  c.index_ext  = finger_extended(w, im, it, ratio);
  c.middle_ext = finger_extended(w, mm, mt, ratio);
  c.ring_ext   = finger_extended(w, rm, rt, ratio);
  c.pinky_ext  = finger_extended(w, pm, pt, ratio);
  c.palm_w     = hand_dist(im, pm);
  return c;
}

inline int extended_count(const HandCtx& c) {
  return static_cast<int>(c.thumb_ext) + static_cast<int>(c.index_ext) +
         static_cast<int>(c.middle_ext) + static_cast<int>(c.ring_ext) +
         static_cast<int>(c.pinky_ext);
}

inline bool is_open_palm(const HandCtx& c, int min_fingers = 4) {
  return extended_count(c) >= min_fingers;
}

inline bool is_fist(const HandCtx& c, int max_fingers = 1) {
  return extended_count(c) <= max_fingers;
}

}  // namespace gesture_classifier
