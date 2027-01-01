#pragma once

// Product-neutral follower guidance/control math. Extracted verbatim from the drone
// px4_follower/src/guidance.{hpp,cpp} (Phase 4); namespace changed to rzv2h_follow_core.
// No ROS / px4_msgs / Eigen dependency — pure <cmath>/<algorithm>, unit-testable.

namespace rzv2h_follow_core {

// Pinhole back-projection of monocular bbox to slant range using an assumed
// object height. This is the distance along the camera optical axis, not the
// horizontal ground-projected distance. Use horizontal_range_m() to project it.
// slant_m = (assumed_height_m * fy) / bbox_h_pixels
// Returns NaN if bbox_h_pixels <= 0.
double bbox_distance_m(double bbox_h_pixels, double fy, double assumed_height_m);

// Project a slant range onto the horizontal ground plane.
//   horizontal = slant * cos(pitch_to_target_rad)
// pitch_to_target_rad is the total angle of the target ray below the horizon
// (camera mount pitch + bbox vertical bearing in the camera frame).
// Returns NaN if slant_m is non-finite.
double horizontal_range_m(double slant_m, double pitch_to_target_rad);

// Horizontal ground-plane distance from the foot of the target, using the
// flat-ground homography:
//   horizontal = altitude_m / tan(pitch_to_foot_rad)
// pitch_to_foot_rad is the total angle of the foot ray below the horizon.
// Returns NaN if pitch_to_foot_rad <= 0 (foot at/above horizon) or
// altitude_m <= 0.
double ground_range_from_foot_m(double pitch_to_foot_rad, double altitude_m);

// One-pole low-pass filter, time-constant tau seconds.
// Returns updated state. dt in seconds. tau<=0 disables filter (returns sample).
double lpf_update(double prev, double sample, double dt, double tau);

struct PIGains {
  double kp;
  double ki;
  double deadband;     // |error| <= deadband -> output = 0, integrator frozen
  double out_min;      // saturation
  double out_max;
  double i_min;        // integral state clamp
  double i_max;
};

class PIController {
public:
  explicit PIController(const PIGains& g) : g_(g) {}

  // Run one tick. Returns control output. dt in seconds.
  double step(double error, double dt);

  void reset() { integ_ = 0.0; }
  double integral() const { return integ_; }

private:
  PIGains g_;
  double integ_{0.0};
};

// Slew-rate limit a velocity command toward a target.
// Returns the new value, given previous value and dt seconds.
double slew(double prev, double target, double rate_per_s, double dt);

// Rotate a body-frame planar velocity (forward, right) into NED (north, east) using yaw [rad].
// PX4 NED convention: +N = north, +E = east. Body convention: +x forward, +y right.
struct Vec2 { double x; double y; };
Vec2 body_to_ned_xy(double v_forward, double v_right, double yaw_rad);

}  // namespace rzv2h_follow_core
