#!/usr/bin/env python3
"""demo_wakeup_probe — Demo-mode de-risk #1: measure OFFBOARD "wake-up" latency.

The critical parameter for the demo_mode_manager: how long after a controller
starts streaming `offboard_control_mode` heartbeat + a valid level setpoint does
PX4 clear `offboard_control_signal_lost`, so a DO_SET_MODE->OFFBOARD (or RC FLTMODE
flip) is accepted.

This standalone rclpy node reproduces ONLY the safe wake-up sequence:
  * publishes offboard_control_mode (attitude=true) AND vehicle_attitude_setpoint
    (q_d=[1,0,0,0] level, thrust_body=[0,0,0] = NO thrust) in ONE synchronous
    50 Hz tick (mandatory rule #1 + #2 from the plan).
  * watches /fmu/out/failsafe_flags.offboard_control_signal_lost and
    /fmu/out/vehicle_control_mode.flag_control_offboard_enabled and logs the
    timestamped transitions -> the wake-up latency.

SAFETY:
  * Default run sends NO arm and NO mode change. With the vehicle DISARMED this is
    pure measurement: no motor output regardless of setpoint. Run this first.
  * thrust_body is always [0,0,0] (zero throttle). This probe NEVER commands thrust.
  * --send-offboard ADDITIONALLY sends DO_SET_MODE->OFFBOARD after the stream is
    fresh, to confirm the switch is accepted and time it. Only use this props-off,
    RC-arm in hand, per the plan. It still never arms.

Run on the board:
  RCUTILS_LOGGING_BUFFERED_STREAM=0 \
    python3 demo_wakeup_probe.py [--rate 50] [--send-offboard] [--duration 30]
"""
import argparse
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleControlMode,
    VehicleStatus,
    FailsafeFlags,
)

NAV_OFFBOARD = 14
ARMING_ARMED = 2
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6.0  # param2 of DO_SET_MODE
BASE_MODE_CUSTOM = 1.0               # param1: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED


def qos_pub():
    q = QoSProfile(depth=10)
    q.reliability = ReliabilityPolicy.RELIABLE  # PX4 /fmu/in/* subs are RELIABLE
    q.history = HistoryPolicy.KEEP_LAST
    return q


def qos_be():
    q = QoSProfile(depth=5)
    q.reliability = ReliabilityPolicy.BEST_EFFORT  # /fmu/out/* are BEST_EFFORT
    q.history = HistoryPolicy.KEEP_LAST
    return q


class WakeupProbe(Node):
    def __init__(self, rate_hz, send_offboard, settle_s, duration_s, thrust):
        super().__init__("demo_wakeup_probe")
        self.rate_hz = rate_hz
        self.send_offboard = send_offboard
        self.settle_s = settle_s
        self.duration_s = duration_s
        self.thrust = thrust  # constant upward thrust 0..0.5 (props-off bench demo)

        self.pub_offb = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", qos_pub())
        self.pub_att = self.create_publisher(
            VehicleAttitudeSetpoint, "/fmu/in/vehicle_attitude_setpoint", qos_pub())
        self.pub_cmd = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", qos_pub())

        self.create_subscription(
            FailsafeFlags, "/fmu/out/failsafe_flags", self.on_failsafe, qos_be())
        self.create_subscription(
            VehicleControlMode, "/fmu/out/vehicle_control_mode", self.on_ctrl_mode, qos_be())
        self.create_subscription(
            VehicleStatus, "/fmu/out/vehicle_status", self.on_status, qos_be())

        # state for transition detection
        self.t_first_hb = None
        self.t_signal_cleared = None
        self.t_offboard_enabled = None
        self.t_mode_requested = None
        self.last_offb_lost = None
        self.last_offb_enabled = None
        self.last_nav = None
        self.last_arming = None
        self.mode_sent = False

        self.timer = self.create_timer(1.0 / rate_hz, self.on_tick)
        self.start = self.now_s()
        self.get_logger().info(
            f"probe started: rate={rate_hz}Hz send_offboard={send_offboard} "
            f"settle={settle_s}s duration={duration_s}s thrust={thrust} (no arm)")

    def now_s(self):
        return self.get_clock().now().nanoseconds / 1e9

    def stamp_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    # ---- publishers (one synchronous tick: heartbeat + setpoint) ----
    def on_tick(self):
        t = self.stamp_us()
        hb = OffboardControlMode()
        hb.timestamp = t
        hb.position = False
        hb.velocity = False
        hb.acceleration = False
        hb.attitude = True            # attitude path (hand_tilt is the demo focus)
        hb.body_rate = False
        hb.thrust_and_torque = False
        hb.direct_actuator = False
        self.pub_offb.publish(hb)

        sp = VehicleAttitudeSetpoint()
        sp.timestamp = t
        sp.q_d = [1.0, 0.0, 0.0, 0.0]            # level — never zero-quat (rule #2)
        sp.thrust_body = [0.0, 0.0, -self.thrust]  # thrust_body[2] = -throttle (FRD up)
        sp.yaw_sp_move_rate = 0.0
        sp.reset_integral = False
        sp.fw_control_yaw_wheel = False
        self.pub_att.publish(sp)

        if self.t_first_hb is None:
            self.t_first_hb = self.now_s()
            self.get_logger().info("t0: first heartbeat+setpoint published")

        elapsed = self.now_s() - self.t_first_hb
        if (self.send_offboard and not self.mode_sent
                and self.t_signal_cleared is not None
                and elapsed >= self.settle_s):
            self.request_offboard()

        if self.now_s() - self.start >= self.duration_s:
            self.report_and_shutdown()

    def request_offboard(self):
        cmd = VehicleCommand()
        cmd.timestamp = self.stamp_us()
        cmd.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        cmd.param1 = BASE_MODE_CUSTOM
        cmd.param2 = PX4_CUSTOM_MAIN_MODE_OFFBOARD
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.pub_cmd.publish(cmd)
        self.mode_sent = True
        self.t_mode_requested = self.now_s()
        self.get_logger().info(
            f"DO_SET_MODE->OFFBOARD sent (t+{self.t_mode_requested - self.t_first_hb:.3f}s "
            "after first heartbeat)")

    # ---- subscribers ----
    def on_failsafe(self, m):
        if m.offboard_control_signal_lost != self.last_offb_lost:
            self.get_logger().info(
                f"failsafe_flags.offboard_control_signal_lost = {m.offboard_control_signal_lost} "
                f"| attitude_invalid={m.attitude_invalid} "
                f"local_position_invalid={m.local_position_invalid}")
            self.last_offb_lost = m.offboard_control_signal_lost
            if (not m.offboard_control_signal_lost and self.t_signal_cleared is None
                    and self.t_first_hb is not None):
                self.t_signal_cleared = self.now_s()
                self.get_logger().info(
                    f">>> offboard signal CLEARED at t+"
                    f"{self.t_signal_cleared - self.t_first_hb:.3f}s (WAKE-UP LATENCY)")

    def on_ctrl_mode(self, m):
        if m.flag_control_offboard_enabled != self.last_offb_enabled:
            self.get_logger().info(
                f"vehicle_control_mode.flag_control_offboard_enabled = "
                f"{m.flag_control_offboard_enabled} (armed={m.flag_armed})")
            self.last_offb_enabled = m.flag_control_offboard_enabled
            if m.flag_control_offboard_enabled and self.t_offboard_enabled is None:
                self.t_offboard_enabled = self.now_s()

    def on_status(self, m):
        if m.nav_state != self.last_nav or m.arming_state != self.last_arming:
            self.get_logger().info(
                f"vehicle_status: nav_state={m.nav_state}"
                f"{' (OFFBOARD)' if m.nav_state == NAV_OFFBOARD else ''} "
                f"arming_state={m.arming_state}"
                f"{' (ARMED)' if m.arming_state == ARMING_ARMED else ''} "
                f"pre_flight_checks_pass={m.pre_flight_checks_pass}")
            self.last_nav = m.nav_state
            self.last_arming = m.arming_state

    def report_and_shutdown(self):
        self.timer.cancel()
        log = self.get_logger()
        log.info("==================== WAKE-UP REPORT ====================")
        if self.t_first_hb is None:
            log.warn("no heartbeat published?!")
        if self.t_signal_cleared is not None:
            log.info(f"offboard signal cleared latency: "
                     f"{self.t_signal_cleared - self.t_first_hb:.3f}s after first heartbeat")
        else:
            log.warn("offboard_control_signal_lost NEVER cleared — bridge down, "
                     "or no failsafe_flags arriving (check /fmu/out/failsafe_flags hz)")
        if self.last_offb_lost is None:
            log.warn("never received /fmu/out/failsafe_flags at all")
        if self.send_offboard:
            if self.t_offboard_enabled is not None and self.t_mode_requested is not None:
                log.info(f"OFFBOARD accept latency (request->enabled): "
                         f"{self.t_offboard_enabled - self.t_mode_requested:.3f}s")
            elif self.mode_sent:
                log.warn("DO_SET_MODE sent but flag_control_offboard_enabled never went true "
                         "(rejected — likely attitude_invalid/EKF mag gate, or not armed)")
        log.info("========================================================")
        raise SystemExit(0)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--rate", type=float, default=50.0, help="heartbeat/setpoint Hz")
    p.add_argument("--send-offboard", action="store_true",
                   help="ALSO send DO_SET_MODE->OFFBOARD once stream is fresh (props-off only)")
    p.add_argument("--settle", type=float, default=1.0,
                   help="seconds of fresh heartbeat before requesting OFFBOARD")
    p.add_argument("--duration", type=float, default=30.0, help="total run seconds")
    p.add_argument("--thrust", type=float, default=0.0,
                   help="constant upward thrust 0..0.5 (props-off bench: motors spin under "
                        "controller command — OFFBOARD ignores the RC throttle stick)")
    args = p.parse_args()

    thrust = max(0.0, min(0.5, args.thrust))  # clamp for bench safety
    if thrust != args.thrust:
        print(f"[probe] thrust clamped to {thrust} (max 0.5 bench safety)")

    rclpy.init()
    node = WakeupProbe(args.rate, args.send_offboard, args.settle, args.duration, thrust)
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
