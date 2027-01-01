// SPDX-License-Identifier: Apache-2.0
//
// CmdBridge — pure C++ core for /cmd_vel -> /wl/in/cmd_body conversion.
// Time-pure: methods take `now_ms` explicitly so tests do not sleep.
// No rclcpp / no Node / no timer / no sub / no pub dependency.
//
// Contract: see docs/wl_chassis_interfaces.md §"Phase 4 CA55 bridge contract".

#ifndef RZV2H_CHASSIS_BRIDGE__CMD_BRIDGE_HPP_
#define RZV2H_CHASSIS_BRIDGE__CMD_BRIDGE_HPP_

#include <cstdint>

#include "geometry_msgs/msg/twist.hpp"
#include "rzv2h_chassis_msgs/msg/cmd_body.hpp"

namespace rzv2h_chassis_bridge
{

class CmdBridge
{
public:
  // Default stale_timeout_ms = 200 (per docs/wl_chassis_interfaces.md).
  // Use the constructor with explicit value for tests.
  explicit CmdBridge(uint32_t stale_timeout_ms = 200);

  // Record an incoming /cmd_vel sample stamped with the local receive
  // time. NaN/Inf in any linear.{x,y,z} or angular.{x,y,z} component
  // forces immediate safe-stop: do NOT refresh last_cmd_ms, set the
  // safe-stop latch, increment reject counter.
  // A pure-zero Twist is NOT NaN and is treated normally.
  void on_cmd_vel(const geometry_msgs::msg::Twist & twist, uint64_t now_ms);

  // Build the CmdBody to publish at this tick.
  // Behaviour:
  //   - source_stamp_ms = static_cast<uint32_t>(now_ms)
  //     (intentional modulo 2^32 truncation; matches CmdBody.msg
  //      rollover-safe subtraction contract).
  //   - posture_mode = POSTURE_UNCHANGED (0)   [Bridge V1]
  //   - jump_sequence = 0                      [Bridge V1]
  //   - linear/angular: zero if safe-stop latch set, OR if no valid
  //     /cmd_vel seen within stale_timeout_ms_ of now_ms; else the
  //     last recorded valid twist's linear.x / angular.z.
  rzv2h_chassis_msgs::msg::CmdBody tick(uint64_t now_ms);

  // Observable state for the node wrapper (so it can RCLCPP_WARN_THROTTLE
  // on NaN events without coupling the core to rclcpp).
  uint64_t reject_count() const noexcept { return reject_count_; }

  // True if the bridge is currently in safe-stop latch (cleared on next
  // valid Twist). Useful for unit tests and node-side diagnostics.
  bool in_safe_stop() const noexcept { return safe_stop_; }

  // True if no valid Twist has been seen yet at all (initial state).
  // Stale-input behaviour applies from now_ms == 0 in this state.
  bool has_valid_input() const noexcept { return have_valid_; }

  // Accessor for the configured stale window.
  uint32_t stale_timeout_ms() const noexcept { return stale_timeout_ms_; }

private:
  // Returns true if the Twist contains any non-finite float component.
  static bool has_non_finite(const geometry_msgs::msg::Twist & twist);

  uint32_t stale_timeout_ms_;
  float    last_linear_x_   = 0.0f;
  float    last_angular_z_  = 0.0f;
  uint64_t last_cmd_ms_     = 0;
  bool     have_valid_      = false;  // any valid Twist ever received
  bool     safe_stop_       = false;  // latched on NaN/Inf, cleared on next valid
  uint64_t reject_count_    = 0;
};

}  // namespace rzv2h_chassis_bridge

#endif  // RZV2H_CHASSIS_BRIDGE__CMD_BRIDGE_HPP_
