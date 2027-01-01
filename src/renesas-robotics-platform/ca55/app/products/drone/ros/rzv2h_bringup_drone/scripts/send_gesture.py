#!/usr/bin/env python3
"""
send_gesture.py

CLI helper to publish a single GestureObservation on /perception/gestures.
Useful for unit-testing gesture_controller state transitions interactively.

Usage:
  ros2 run rzv2h_bringup_drone send_gesture.py LOCK_ME --track-id 7 --hold 30
  ros2 run rzv2h_bringup_drone send_gesture.py CLIMB   --track-id 7
  ros2 run rzv2h_bringup_drone send_gesture.py LAND    --track-id 7
  ros2 run rzv2h_bringup_drone send_gesture.py NONE
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node

from rzv2h_hri_msgs.msg import GestureObservation


GESTURES = {
    "NONE":     GestureObservation.OBS_NONE,
    "HOVER":    GestureObservation.OBS_T_POSE,
    "CLIMB":    GestureObservation.OBS_RIGHT_ARM_RAISED,
    "DESCEND":  GestureObservation.OBS_RIGHT_ARM_LOWERED,
    "YAW_LEFT": GestureObservation.OBS_LEFT_ARM_EXTENDED,
    "YAW_RIGHT": GestureObservation.OBS_RIGHT_ARM_EXTENDED,
    "FORWARD":  GestureObservation.OBS_BOTH_ARMS_FORWARD,
    "BACKWARD": GestureObservation.OBS_BOTH_ARMS_BACK,
    "LOCK_ME":  GestureObservation.OBS_OPEN_PALM,
    "UNLOCK":   GestureObservation.OBS_FIST,
    "LAND":     GestureObservation.OBS_ARMS_CROSSED_CHEST,
    "RTL":      GestureObservation.OBS_HANDS_ON_HEAD,
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("gesture", choices=sorted(GESTURES.keys()))
    parser.add_argument("--track-id", type=int, default=7)
    parser.add_argument("--confidence", type=float, default=0.9)
    parser.add_argument("--hold", type=int, default=30,
                        help="hold_frames value (controller requires >= min_hold_frames)")
    parser.add_argument("--rate-hz", type=float, default=20.0)
    parser.add_argument("--duration-s", type=float, default=2.0,
                        help="how long to keep publishing (controller drops after gesture_max_age_ms)")
    args = parser.parse_args()

    rclpy.init()
    node = Node("send_gesture")
    pub = node.create_publisher(GestureObservation, "/perception/gestures", 10)

    period = 1.0 / args.rate_hz
    end_t = time.monotonic() + args.duration_s
    msg = GestureObservation()
    msg.observation = GESTURES[args.observation]
    msg.track_id = args.track_id
    msg.confidence = args.confidence
    msg.hold_frames = args.hold

    sent = 0
    while time.monotonic() < end_t:
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "send_gesture"
        pub.publish(msg)
        sent += 1
        time.sleep(period)

    node.get_logger().info(
        f"Sent {sent} x {args.observation} (track_id={args.track_id}) over {args.duration_s:.1f}s"
    )
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
