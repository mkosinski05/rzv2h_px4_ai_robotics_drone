#include "rzv2h_follow_core/guidance.hpp"

#include <algorithm>
#include <cmath>

namespace rzv2h_follow_core {

double bbox_distance_m(double bbox_h_pixels, double fy, double assumed_height_m) {
  if (bbox_h_pixels <= 0.0 || fy <= 0.0 || assumed_height_m <= 0.0) {
    return std::nan("");
  }
  return (assumed_height_m * fy) / bbox_h_pixels;
}

double horizontal_range_m(double slant_m, double pitch_to_target_rad) {
  if (!std::isfinite(slant_m)) {
    return std::nan("");
  }
  return slant_m * std::cos(pitch_to_target_rad);
}

double ground_range_from_foot_m(double pitch_to_foot_rad, double altitude_m) {
  // Foot ray must intersect the ground in front of the drone: foot below
  // horizon (positive pitch) and drone above the ground plane.
  if (!std::isfinite(pitch_to_foot_rad) || !std::isfinite(altitude_m)) {
    return std::nan("");
  }
  if (pitch_to_foot_rad <= 0.0 || altitude_m <= 0.0) {
    return std::nan("");
  }
  return altitude_m / std::tan(pitch_to_foot_rad);
}

double lpf_update(double prev, double sample, double dt, double tau) {
  if (tau <= 0.0 || dt <= 0.0) {
    return sample;
  }
  const double alpha = dt / (tau + dt);
  return prev + alpha * (sample - prev);
}

double PIController::step(double error, double dt) {
  if (std::abs(error) <= g_.deadband) {
    return 0.0;
  }
  if (g_.ki > 0.0 && dt > 0.0) {
    integ_ += error * dt;
    integ_ = std::clamp(integ_, g_.i_min, g_.i_max);
  }
  double out = g_.kp * error + g_.ki * integ_;
  out = std::clamp(out, g_.out_min, g_.out_max);
  return out;
}

double slew(double prev, double target, double rate_per_s, double dt) {
  if (rate_per_s <= 0.0 || dt <= 0.0) {
    return target;
  }
  const double max_step = rate_per_s * dt;
  const double delta = target - prev;
  if (delta > max_step) return prev + max_step;
  if (delta < -max_step) return prev - max_step;
  return target;
}

Vec2 body_to_ned_xy(double v_forward, double v_right, double yaw_rad) {
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  return Vec2{
      v_forward * c - v_right * s,  // north
      v_forward * s + v_right * c,  // east
  };
}

}  // namespace rzv2h_follow_core
