#!/usr/bin/env python3
"""
mock_gesture_publisher.py

Publishes a scripted sequence of GestureObservation messages on /perception/gestures
so the gesture_controller state machine can be exercised on the bench
without DRP-AI / pose model / classifier.

Sequence:
  1. NONE (5s)            — controller should sit in IDLE
  2. LOCK_ME track=7      — IDLE -> LOCKED
  3. CLIMB                — LOCKED -> EXECUTING (vz negative)
  4. HOVER                — EXECUTING -> LOCKED (zero velocities)
  5. YAW_RIGHT            — yaw rate positive
  6. FORWARD              — forward velocity
  7. UNLOCK               — LOCKED -> IDLE
  8. (silence 6s)         — IDLE -> HOLD -> DISENGAGE

Each step holds for HOLD_S seconds and publishes at PUB_HZ.
"""
import math
import time
from dataclasses import dataclass
from typing import List

import rclpy
from rclpy.node import Node

from rzv2h_hri_msgs.msg import GestureObservation


@dataclass
class Step:
    label: str
    gesture: int
    track_id: int
    duration_s: float
    confidence: float = 0.9


PUB_HZ = 20.0  # classifier-ish rate


def build_sequence() -> List[Step]:
    G = GestureObservation
    return [
        Step("idle (NONE)",    G.OBS_NONE,        0, 5.0, confidence=0.0),
        Step("LOCK_ME #7",     G.OBS_OPEN_PALM,     7, 3.0),
        Step("CLIMB",          G.OBS_RIGHT_ARM_RAISED,       7, 3.0),
        Step("HOVER",          G.OBS_T_POSE,       7, 2.0),
        Step("DESCEND",        G.OBS_RIGHT_ARM_LOWERED,     7, 3.0),
        Step("YAW_RIGHT",      G.OBS_RIGHT_ARM_EXTENDED,   7, 3.0),
        Step("YAW_LEFT",       G.OBS_LEFT_ARM_EXTENDED,    7, 3.0),
        Step("FORWARD",        G.OBS_BOTH_ARMS_FORWARD,     7, 3.0),
        Step("BACKWARD",       G.OBS_BOTH_ARMS_BACK,    7, 3.0),
        Step("HOVER",          G.OBS_T_POSE,       7, 2.0),
        Step("UNLOCK",         G.OBS_FIST,      7, 2.0),
        # leave a silent gap so controller progresses HOLD -> DISENGAGE
    ]


class MockGesturePublisher(Node):
    def __init__(self):
        super().__init__("mock_gesture_publisher")
        self.pub = self.create_publisher(GestureObservation, "/perception/gestures", 10)
        self.sequence = build_sequence()
        self.idx = 0
        self.step_started = self.get_clock().now()
        self.hold_frames = 0
        period = 1.0 / PUB_HZ
        self.timer = self.create_timer(period, self.tick)
        self.get_logger().info(
            f"Mock publisher ready. {len(self.sequence)} steps, {PUB_HZ:.0f} Hz."
        )
        self.get_logger().info(f"Step 1/{len(self.sequence)}: {self.sequence[0].label}")

    def tick(self):
        if self.idx >= len(self.sequence):
            return  # done — silent gap demonstrates HOLD/DISENGAGE
        step = self.sequence[self.idx]
        elapsed = (self.get_clock().now() - self.step_started).nanoseconds / 1e9
        if elapsed >= step.duration_s:
            self.idx += 1
            self.hold_frames = 0
            self.step_started = self.get_clock().now()
            if self.idx < len(self.sequence):
                self.get_logger().info(
                    f"Step {self.idx + 1}/{len(self.sequence)}: "
                    f"{self.sequence[self.idx].label}"
                )
            else:
                self.get_logger().info("Sequence complete; going silent.")
            return

        self.hold_frames += 1
        msg = GestureObservation()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "mock"
        msg.track_id = step.track_id
        msg.observation = step.observation
        msg.confidence = step.confidence
        msg.hold_frames = self.hold_frames
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = MockGesturePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
