#!/usr/bin/env python3
"""
engage_centering.py — one-shot CLI to engage the person-centering follower.

Workflow:
  1. Wait for the drone to be ARMED and at altitude >= --min-altitude.
  2. Wait for px4_follower to publish at least one /active_track/target detection
     (so capture_distance has something to snapshot).
  3. Call /px4_follower/set_follow_enable with capture_distance=true.
  4. Print state transitions until Ctrl-C.

Run on the board AFTER the drone is hovering in OFFBOARD mode (altitude-mode
takeoff in QGC, then switch to OFFBOARD; the px4_follower must already be
heart-beating /fmu/in/offboard_control_mode).

Usage:
  ros2 run px4_follower engage_centering.py
  ros2 run px4_follower engage_centering.py --min-altitude 0.7 --no-wait-armed
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from rzv2h_perception_2d_msgs.msg import Track2D
from px4_follower.srv import SetFollowEnable
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus


class EngageCentering(Node):
    def __init__(self, min_altitude: float, wait_armed: bool):
        super().__init__('engage_centering')
        self.min_altitude = min_altitude
        self.wait_armed = wait_armed

        self._armed = False
        self._altitude_m = 0.0
        self._z_valid = False
        self._target_seen = False

        # PX4 /fmu/out/* topics are RELIABLE on the publisher side; matching
        # subscribers stay BEST_EFFORT to avoid blocking on lossy links.
        qos_be = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status',
            self._on_status, qos_be)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._on_local_pos, qos_be)
        self.create_subscription(
            Track2D, '/active_track/target',
            self._on_target, qos_be)

        self.cli = self.create_client(
            SetFollowEnable, '/px4_follower/set_follow_enable')

    # ---- subscriptions ---------------------------------------------------
    def _on_status(self, msg: VehicleStatus):
        # ARMING_STATE_ARMED == 2 in px4_msgs.
        self._armed = (msg.arming_state == 2)

    def _on_local_pos(self, msg: VehicleLocalPosition):
        self._z_valid = bool(msg.z_valid)
        # PX4 NED frame: z is positive-down, so altitude = -z.
        self._altitude_m = -msg.z

    def _on_target(self, msg: Track2D):
        if msg.track_id != 0:
            self._target_seen = True

    # ---- main flow -------------------------------------------------------
    def wait_until_ready(self, timeout_s: float = 60.0):
        """Block until armed (optional), altitude OK, and at least one target seen."""
        deadline = time.time() + timeout_s
        last_print = 0.0
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            armed_ok = (not self.wait_armed) or self._armed
            altitude_ok = self._z_valid and self._altitude_m >= self.min_altitude
            target_ok = self._target_seen
            if armed_ok and altitude_ok and target_ok:
                self.get_logger().info(
                    f'ready: armed={self._armed} altitude={self._altitude_m:.2f}m '
                    f'target_seen={target_ok}')
                return True
            if time.time() - last_print > 1.0:
                self.get_logger().info(
                    f'waiting: armed={self._armed} altitude={self._altitude_m:.2f}m '
                    f'(min {self.min_altitude}) z_valid={self._z_valid} '
                    f'target_seen={target_ok}')
                last_print = time.time()
        return False

    def engage(self) -> bool:
        if not self.cli.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('/px4_follower/set_follow_enable not available')
            return False
        req = SetFollowEnable.Request()
        req.enable = True
        req.desired_distance_m = 0.0    # 0 = keep current (set by capture)
        req.desired_height_m = 0.0      # 0 = keep current (yaml default)
        req.capture_distance = True
        future = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if not future.done() or future.result() is None:
            self.get_logger().error('set_follow_enable call timed out')
            return False
        res = future.result()
        self.get_logger().info(
            f'set_follow_enable: success={res.success} message="{res.message}"')
        return bool(res.success)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--min-altitude', type=float, default=0.8,
                    help='altitude (m) above home before engaging (default: 0.8)')
    ap.add_argument('--no-wait-armed', action='store_true',
                    help='skip the armed check (bench testing only)')
    ap.add_argument('--timeout', type=float, default=60.0,
                    help='max seconds to wait for readiness (default: 60)')
    args = ap.parse_args()

    rclpy.init()
    node = EngageCentering(args.min_altitude, not args.no_wait_armed)
    try:
        if not node.wait_until_ready(args.timeout):
            node.get_logger().error('readiness timeout — not engaging')
            sys.exit(2)
        if not node.engage():
            sys.exit(3)
        node.get_logger().info('engaged — px4_follower is now in control. Ctrl-C to exit watcher.')
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
