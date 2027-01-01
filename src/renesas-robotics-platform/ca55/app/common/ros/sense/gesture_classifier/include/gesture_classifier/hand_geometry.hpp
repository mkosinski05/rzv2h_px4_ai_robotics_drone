// MediaPipe 21-keypoint hand geometry. Pure math, no ROS dependency.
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
#include <string>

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

template <typename Kp21>  // Kp21::operator[] returns something with .x, .y
inline std::optional<HandCtx> build_hand_ctx(const Kp21& kps, double ratio = 1.55) {
  // Variable-length safety (HandKeypoints2D.keypoints is a sequence now): indices reach H_PINKY_TIP (20),
  // so a short hand would read OOB. Return a neutral ctx (no fingers extended) — is_open_palm / is_fist
  // then evaluate false, i.e. FAIL CLOSED.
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

inline bool is_fist(const HandCtx& c, int max_fingers = 0) {
  return extended_count(c) <= max_fingers;
}

inline bool is_point(const HandCtx& c) {
  return c.index_ext && !c.middle_ext && !c.ring_ext && !c.pinky_ext;
}

template <typename Kp21>
inline bool thumb_points_up(const Kp21& kps) {
  const double dx = static_cast<double>(kps[H_THUMB_TIP].x) -
                    static_cast<double>(kps[H_THUMB_MCP].x);
  const double dy = static_cast<double>(kps[H_THUMB_TIP].y) -
                    static_cast<double>(kps[H_THUMB_MCP].y);
  // Allow the hand to be slanted by about 50 degrees in the camera image.
  return std::abs(dy) >= 0.85 * std::abs(dx) && dy < 0.0;
}

template <typename Kp21>
inline bool thumb_points_down(const Kp21& kps) {
  const double dx = static_cast<double>(kps[H_THUMB_TIP].x) -
                    static_cast<double>(kps[H_THUMB_MCP].x);
  const double dy = static_cast<double>(kps[H_THUMB_TIP].y) -
                    static_cast<double>(kps[H_THUMB_MCP].y);
  return std::abs(dy) >= 0.85 * std::abs(dx) && dy > 0.0;
}

template <typename Kp21>
inline bool is_thumbs_up(const HandCtx& c, const Kp21& kps) {
  return c.thumb_ext && !c.index_ext && !c.middle_ext &&
         !c.ring_ext && !c.pinky_ext && thumb_points_up(kps);
}

template <typename Kp21>
inline bool is_thumbs_down(const HandCtx& c, const Kp21& kps) {
  return c.thumb_ext && !c.index_ext && !c.middle_ext &&
         !c.ring_ext && !c.pinky_ext && thumb_points_down(kps);
}

template <typename Kp21>
inline bool is_pinch(const Kp21& kps, const HandCtx& c, double scale = 0.35) {
  // A fist also brings the thumb and index tips close together. Treat that as
  // PINCH only when both digits reach outward and the other three stay curled.
  if (!c.thumb_ext || !c.index_ext || c.middle_ext || c.ring_ext || c.pinky_ext)
    return false;
  if (c.palm_w < 1.0) return false;
  const HandPt tt {static_cast<double>(kps[H_THUMB_TIP].x), static_cast<double>(kps[H_THUMB_TIP].y)};
  const HandPt it {static_cast<double>(kps[H_INDEX_TIP].x), static_cast<double>(kps[H_INDEX_TIP].y)};
  return hand_dist(tt, it) < c.palm_w * scale;
}

template <typename Kp21>
inline std::string classify_hand_shape(const Kp21& kps) {
  const auto c_opt = build_hand_ctx(kps);
  if (!c_opt) return "other";          // short/invalid hand → fail closed
  const HandCtx& c = *c_opt;
  // Resolve specific one-finger poses first. A true fist requires every finger,
  // including the thumb, to be curled; an extended but diagonal thumb is not a fist.
  if (is_pinch(kps, c))      return "pinch";
  if (is_point(c))           return "point";
  if (is_thumbs_up(c, kps))  return "thumbs_up";
  if (is_thumbs_down(c, kps)) return "thumbs_down";
  if (is_open_palm(c))       return "open_palm";
  if (is_fist(c))            return "fist";
  return "other";
}

}  // namespace gesture_classifier
