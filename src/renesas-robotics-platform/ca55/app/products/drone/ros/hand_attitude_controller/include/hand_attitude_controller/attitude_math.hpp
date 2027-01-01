// Pure attitude math for the hand → drone roll-mirror controller. No ROS deps.
//
// Quaternion convention (D4, plan §"D4 BLOCKER"): PX4 VehicleAttitudeSetpoint.q_d is a
// Hamilton quaternion stored [w, x, y, z], FRD body → NED, read by PX4 as Quatf(q_d)
// (mc_att_control_main.cpp). We build it with the PX4 Euler(roll,pitch,yaw)→Quaternion
// 3-2-1 formula (matrix/Quaternion.hpp). DO NOT use tf2::Quaternion: tf2 stores [x,y,z,w]
// and copying it straight into q_d is the classic order-swap bug.
//
// Unit-test anchors (test_qd.cpp):
//   roll=+15°, pitch=yaw=0  →  [0.99144486, 0.13052619, 0, 0]
//   roll=-15°, pitch=yaw=0  →  [0.99144486,-0.13052619, 0, 0]
#pragma once

#include <array>
#include <cmath>

namespace hand_attitude_controller {

// Hamilton quaternion, [w, x, y, z] — matches PX4 storage order.
struct Quat {
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

// Wrap an angle to (-pi, pi]. Used so a roll difference across the ±180° seam
// (e.g. 359° vs 1°) does not produce a ~358° jump (D3 wrap_pi).
inline double wrap_pi(double a) {
  // std::remainder maps to the symmetric range [-pi, pi].
  return std::remainder(a, 2.0 * M_PI);
}

inline double clampd(double v, double lo, double hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// Exponential moving average: out = alpha*x + (1-alpha)*prev.
inline double ema(double prev, double x, double alpha) {
  return alpha * x + (1.0 - alpha) * prev;
}

// Zero out |v| below the deadband; subtract the deadband above it so the output
// is continuous at the band edge (no step from 0 to deadband_value).
inline double apply_deadband(double v, double deadband) {
  if (deadband <= 0.0) return v;
  if (v > deadband)  return v - deadband;
  if (v < -deadband) return v + deadband;
  return 0.0;
}

// Limit the change from prev to target so |d/dt| <= rate (per second).
inline double rate_limit(double prev, double target, double rate, double dt) {
  if (rate <= 0.0 || dt <= 0.0) return target;
  const double max_step = rate * dt;
  const double delta = target - prev;
  if (delta >  max_step) return prev + max_step;
  if (delta < -max_step) return prev - max_step;
  return target;
}

// PX4 Euler (3-2-1: yaw about Z, then pitch about Y, then roll about X) → Hamilton
// quaternion [w,x,y,z]. Identical to matrix::Quaternion(Euler(phi,theta,psi)).
inline Quat quat_from_euler(double roll, double pitch, double yaw) {
  const double cphi = std::cos(roll  * 0.5);
  const double sphi = std::sin(roll  * 0.5);
  const double cth  = std::cos(pitch * 0.5);
  const double sth  = std::sin(pitch * 0.5);
  const double cpsi = std::cos(yaw   * 0.5);
  const double spsi = std::sin(yaw   * 0.5);

  Quat q;
  q.w = cphi * cth * cpsi + sphi * sth * spsi;
  q.x = sphi * cth * cpsi - cphi * sth * spsi;
  q.y = cphi * sth * cpsi + sphi * cth * spsi;
  q.z = cphi * cth * spsi - sphi * sth * cpsi;
  return q;
}

// Yaw (heading) about NED-Z from a Hamilton quaternion stored [w,x,y,z]. Euler 321.
inline double yaw_from_quat(double w, double x, double y, double z) {
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

inline double yaw_from_quat(const std::array<float, 4>& q) {
  return yaw_from_quat(static_cast<double>(q[0]), static_cast<double>(q[1]),
                       static_cast<double>(q[2]), static_cast<double>(q[3]));
}

}  // namespace hand_attitude_controller
