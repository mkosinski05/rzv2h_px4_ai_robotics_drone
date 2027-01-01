// SPDX-License-Identifier: Apache-2.0
//
// CmdBridge core implementation. See cmd_bridge.hpp + docs.

#include "rzv2h_chassis_bridge/cmd_bridge.hpp"

#include <cmath>

namespace rzv2h_chassis_bridge
{

CmdBridge::CmdBridge(uint32_t stale_timeout_ms)
: stale_timeout_ms_(stale_timeout_ms)
{
}

bool CmdBridge::has_non_finite(const geometry_msgs::msg::Twist & twist)
{
  return !std::isfinite(twist.linear.x)  || !std::isfinite(twist.linear.y)  ||
         !std::isfinite(twist.linear.z)  || !std::isfinite(twist.angular.x) ||
         !std::isfinite(twist.angular.y) || !std::isfinite(twist.angular.z);
}

void CmdBridge::on_cmd_vel(const geometry_msgs::msg::Twist & twist, uint64_t now_ms)
{
  if (has_non_finite(twist)) {
    // Invalid input. DO NOT refresh last_cmd_ms_. Force immediate
    // safe-stop on the next tick().
    safe_stop_ = true;
    ++reject_count_;
    return;
  }

  // Valid input clears the safe-stop latch and refreshes the freshness clock.
  last_linear_x_  = static_cast<float>(twist.linear.x);
  last_angular_z_ = static_cast<float>(twist.angular.z);
  last_cmd_ms_    = now_ms;
  have_valid_     = true;
  safe_stop_      = false;
}

rzv2h_chassis_msgs::msg::CmdBody CmdBridge::tick(uint64_t now_ms)
{
  rzv2h_chassis_msgs::msg::CmdBody msg;

  // Intentional modulo 2^32 truncation -- matches CmdBody.msg
  // rollover-safe subtraction contract documented in
  // rzv2h_chassis_msgs/msg/CmdBody.msg.
  msg.source_stamp_ms = static_cast<uint32_t>(now_ms);

  msg.posture_mode  = rzv2h_chassis_msgs::msg::CmdBody::POSTURE_UNCHANGED;
  msg.jump_sequence = 0;

  // Stale detection uses unsigned subtraction so it remains correct
  // across uint64 monotonic clock domain (and across CmdBridge restart
  // because now_ms grows monotonically within one process lifetime).
  const bool stale = !have_valid_ ||
                     (now_ms - last_cmd_ms_) > stale_timeout_ms_;

  if (safe_stop_ || stale) {
    msg.linear_x_mps    = 0.0f;
    msg.angular_z_radps = 0.0f;
  } else {
    msg.linear_x_mps    = last_linear_x_;
    msg.angular_z_radps = last_angular_z_;
  }

  return msg;
}

}  // namespace rzv2h_chassis_bridge
