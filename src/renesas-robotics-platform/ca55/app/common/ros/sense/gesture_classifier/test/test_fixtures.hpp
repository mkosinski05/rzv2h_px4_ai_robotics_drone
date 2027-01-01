// Synthetic COCO-17 keypoint sets — port of test_fixtures.py.
// Image-x increases to the right. LEFT_* sits at smaller x than RIGHT_*.
// Neutral base: shoulders y=200, shoulder_width=100, torso_height=200, nose y=130.
#pragma once

#include <vector>

#include "gesture_classifier/geometry.hpp"

namespace gesture_classifier::test_fixtures {

inline std::vector<KP> neutral() {
  std::vector<KP> kp(17);
  kp[NOSE]           = {350, 130, 0.95};
  kp[LEFT_EYE]       = {345, 125, 0.9};
  kp[RIGHT_EYE]      = {355, 125, 0.9};
  kp[LEFT_EAR]       = {335, 130, 0.8};
  kp[RIGHT_EAR]      = {365, 130, 0.8};
  kp[LEFT_SHOULDER]  = {300, 200, 0.95};
  kp[RIGHT_SHOULDER] = {400, 200, 0.95};
  kp[LEFT_ELBOW]     = {270, 270, 0.9};
  kp[RIGHT_ELBOW]    = {430, 270, 0.9};
  kp[LEFT_WRIST]     = {250, 340, 0.9};
  kp[RIGHT_WRIST]    = {450, 340, 0.9};
  kp[LEFT_HIP]       = {310, 400, 0.9};
  kp[RIGHT_HIP]      = {390, 400, 0.9};
  kp[LEFT_KNEE]      = {310, 540, 0.8};
  kp[RIGHT_KNEE]     = {390, 540, 0.8};
  kp[LEFT_ANKLE]     = {310, 680, 0.7};
  kp[RIGHT_ANKLE]    = {390, 680, 0.7};
  return kp;
}

inline std::vector<KP> hover() {
  auto k = neutral();
  k[LEFT_WRIST]  = {130, 200, 0.9};
  k[RIGHT_WRIST] = {570, 200, 0.9};
  k[LEFT_ELBOW]  = {215, 200, 0.9};
  k[RIGHT_ELBOW] = {485, 200, 0.9};
  return k;
}

inline std::vector<KP> climb() {
  auto k = neutral();
  k[RIGHT_WRIST] = {400,  50, 0.9};
  k[RIGHT_ELBOW] = {415, 130, 0.9};
  return k;
}

inline std::vector<KP> descend() {
  auto k = neutral();
  k[RIGHT_WRIST] = {400, 460, 0.9};
  k[RIGHT_ELBOW] = {405, 330, 0.9};
  return k;
}

inline std::vector<KP> yaw_left() {
  auto k = neutral();
  k[LEFT_WRIST] = {150, 210, 0.9};
  k[LEFT_ELBOW] = {225, 205, 0.9};
  return k;
}

inline std::vector<KP> yaw_right() {
  auto k = neutral();
  k[RIGHT_WRIST] = {550, 210, 0.9};
  k[RIGHT_ELBOW] = {475, 205, 0.9};
  return k;
}

inline std::vector<KP> forward() {
  auto k = neutral();
  k[LEFT_WRIST]  = {310, 210, 0.9};
  k[RIGHT_WRIST] = {390, 210, 0.9};
  k[LEFT_ELBOW]  = {305, 205, 0.9};
  k[RIGHT_ELBOW] = {395, 205, 0.9};
  return k;
}

inline std::vector<KP> lock_me() {
  auto k = neutral();
  k[RIGHT_WRIST] = {380, 100, 0.9};
  k[RIGHT_ELBOW] = {410, 160, 0.9};
  return k;
}

inline std::vector<KP> unlock() {
  auto k = neutral();
  k[LEFT_WRIST]  = {420, 300, 0.9};
  k[RIGHT_WRIST] = {280, 300, 0.9};
  k[LEFT_ELBOW]  = {360, 270, 0.9};
  k[RIGHT_ELBOW] = {340, 270, 0.9};
  return k;
}

inline std::vector<KP> land() {
  auto k = neutral();
  k[LEFT_WRIST]  = {420,  80, 0.9};
  k[RIGHT_WRIST] = {280,  80, 0.9};
  k[LEFT_ELBOW]  = {360, 140, 0.9};
  k[RIGHT_ELBOW] = {340, 140, 0.9};
  return k;
}

inline std::vector<KP> rtl() {
  auto k = neutral();
  k[LEFT_WRIST]  = {340, 140, 0.9};
  k[RIGHT_WRIST] = {360, 140, 0.9};
  k[LEFT_ELBOW]  = {330, 180, 0.9};
  k[RIGHT_ELBOW] = {370, 180, 0.9};
  return k;
}

inline std::vector<KP> orbit_up() {
  auto k = neutral();
  k[LEFT_ELBOW] = {220, 200, 0.9};
  k[LEFT_WRIST] = {220, 130, 0.9};
  return k;
}

inline std::vector<KP> orbit_down() {
  auto k = neutral();
  k[LEFT_ELBOW] = {220, 200, 0.9};
  k[LEFT_WRIST] = {220, 270, 0.9};
  return k;
}

inline std::vector<KP> orbit_left() {
  auto k = neutral();
  k[LEFT_ELBOW] = {220, 200, 0.9};
  k[LEFT_WRIST] = {300, 200, 0.9};
  return k;
}

inline std::vector<KP> orbit_right() {
  auto k = neutral();
  k[LEFT_ELBOW] = {220, 200, 0.9};
  k[LEFT_WRIST] = {140, 200, 0.9};
  return k;
}

// Drop confidence on shoulders + hips so build_ctx returns nullopt.
inline std::vector<KP> low_confidence(std::vector<KP> kpts) {
  kpts[LEFT_SHOULDER].confidence  = 0.1;
  kpts[RIGHT_SHOULDER].confidence = 0.1;
  kpts[LEFT_HIP].confidence       = 0.1;
  kpts[RIGHT_HIP].confidence      = 0.1;
  return kpts;
}

}  // namespace gesture_classifier::test_fixtures
