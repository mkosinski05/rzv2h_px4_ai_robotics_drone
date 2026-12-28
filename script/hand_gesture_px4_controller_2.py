#!/usr/bin/env python3
"""
hand_gesture_px4_controller.py
Standalone ROS 2 node bridging Hand Gesture AI output to PX4 Offboard Mode.
"""
import argparse
import math
import signal
import sys
import time

from px4_msgs.msg import (
    OffboardControlMode,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
)
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rzv2h_hri_msgs.msg import GestureObservation
from rzv2h_human_pose_msgs.msg import HandKeypoints2D

WRIST_IDX = 0               # MediaPipe-21 keypoint 0
MIDDLE_MCP_IDX = 9          # MediaPipe-21 keypoint 9
MIN_KEYPOINT_CONF = 0.3
GESTURE_STALE_S = 0.5       # a gesture older than this counts as NONE
HAND_STALE_S = 0.5          # no hand frame for this long -> roll returns to 0
ARM_THROTTLE = 0.15         # raised above low-thrust threshold when arming
MIN_THROTTLE = 0.02         # floor when stepping down with THUMBS_DOWN
MAX_THROTTLE = 0.30         # ceiling when stepping up with THUMBS_UP
LAND_DISARM_GRACE_S = 0.6   # ignore stale/transient landed=True right after arm

CMD_ACK_RESULT_NAMES = {
    VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED: 'ACCEPTED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED: 'TEMPORARILY_REJECTED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED: 'DENIED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_UNSUPPORTED: 'UNSUPPORTED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_FAILED: 'FAILED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS: 'IN_PROGRESS',
    VehicleCommandAck.VEHICLE_CMD_RESULT_CANCELLED: 'CANCELLED',
}


class HandGesturePX4Controller(Node):

    def __init__(self, live_hand=False):
        super().__init__('hand_gesture_px4_controller')

        # Hand input. live_hand=False (default) is dry run: the subscriber
        # logs the values it would use but does NOT call update_hand_data().
        self.live_hand = live_hand
        self.latest_gesture = None         # (name, track_id, monotonic time)
        self.last_hand_time = 0.0          # monotonic time of last usable hand frame
        self.hand_sub = self.create_subscription(
            HandKeypoints2D, '/perception/hand_landmarks', self._on_hand,
            qos_profile_sensor_data)
        self.gesture_sub = self.create_subscription(
            GestureObservation, '/perception/gestures', self._on_gesture,
            qos_profile_sensor_data)

        # Micro-XRCE-DDS requires BEST_EFFORT reliability and TRANSIENT_LOCAL durability
        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Publishers to PX4 uORB topics
        self.offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', qos_profile
        )
        self.attitude_setpoint_pub = self.create_publisher(
            VehicleAttitudeSetpoint, '/fmu/in/vehicle_attitude_setpoint', qos_profile
        )
        self.vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos_profile
        )

        ack_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self._ack_sub = self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self._on_command_ack, ack_qos
        )
        self._land_sub = self.create_subscription(
            VehicleLandDetected, '/fmu/out/vehicle_land_detected', self._on_land_detected,
            qos_profile_sensor_data
        )

        self._ack_seq = 0
        self._last_ack = None
        self._pending_arm_state = None
        self._last_arm_monotonic = 0.0
        self._land_disarm_sent = False

        # Control state
        self.target_roll_deg = 0.0  # Commanded roll (-25 to +25 deg)
        self.throttle = 0.10        # Bench test throttle (0.0 to 1.0)
        self.is_armed = False
        self.is_landed = False

        # Continuous 50 Hz control loop (mandatory: PX4 failsafes if heartbeat < 2 Hz or gap > 0.5s)
        self.timer = self.create_timer(0.02, self.control_loop_50hz)
        self.get_logger().info('Hand Gesture PX4 Controller initialized at 50 Hz.')

    def update_hand_data(self, wrist_pt, middle_mcp_pt, gesture_name):
        """
        Call this callback whenever a new DRP-AI frame is processed.
        wrist_pt: (x, y) coordinates of keypoint 0
        middle_mcp_pt: (x, y) coordinates of keypoint 9
        """
        # 1. Compute Hand Tilt (Roll Angle)
        dx = middle_mcp_pt[0] - wrist_pt[0]
        dy = middle_mcp_pt[1] - wrist_pt[1]
        raw_angle_rad = math.atan2(dx, -dy)
        raw_angle_deg = math.degrees(raw_angle_rad)

        # Apply deadband (+/- 2 degrees) to eliminate hand tremors
        if abs(raw_angle_deg) < 2.0:
            raw_angle_deg = 0.0

        # Safety clamp to +/- 25 degrees
        self.target_roll_deg = max(min(raw_angle_deg, 25.0), -25.0)

        # 2. Process Discrete Gestures for Throttle & Arming
        if gesture_name == 'THUMBS_UP':
            self.throttle = min(self.throttle + 0.01, MAX_THROTTLE)
        elif gesture_name == 'THUMBS_DOWN':
            self.throttle = max(self.throttle - 0.01, MIN_THROTTLE)
        elif gesture_name == 'FIST':
            self.disarm()

    def _on_gesture(self, msg):
        """Store the latest classified gesture from /perception/gestures."""
        if msg.observation == GestureObservation.OBS_CUSTOM:
            name = msg.label.upper()          # e.g. THUMBS_UP if a classifier emits it
        elif msg.observation == GestureObservation.OBS_FIST:
            name = 'FIST'
        elif msg.observation == GestureObservation.OBS_OPEN_PALM:
            name = 'OPEN_PALM'
        else:
            name = 'NONE'
        self.latest_gesture = (name, msg.track_id, time.monotonic())

    def _current_gesture_name(self, hand_track_id):
        """Gesture for this hand frame, or NONE if stale or from another track."""
        if self.latest_gesture is None:
            return 'NONE'
        name, gesture_track_id, stamp = self.latest_gesture
        if time.monotonic() - stamp > GESTURE_STALE_S:
            return 'NONE'
        if hand_track_id and gesture_track_id and hand_track_id != gesture_track_id:
            return 'NONE'
        return name

    def _on_hand(self, msg):
        """Read wrist and middle-MCP from a hand frame and feed update_hand_data()."""
        if len(msg.keypoints) <= MIDDLE_MCP_IDX:
            return
        wrist = msg.keypoints[WRIST_IDX]
        mcp = msg.keypoints[MIDDLE_MCP_IDX]
        if wrist.confidence < MIN_KEYPOINT_CONF or mcp.confidence < MIN_KEYPOINT_CONF:
            return

        self.last_hand_time = time.monotonic()
        gesture = self._current_gesture_name(msg.track_id)
        wrist_pt = (wrist.x, wrist.y)
        mcp_pt = (mcp.x, mcp.y)

        if self.live_hand:
            self.update_hand_data(wrist_pt, mcp_pt, gesture)
        else:
            self.get_logger().info(
                f'DRY RUN: gesture={gesture} wrist={wrist_pt} mcp={mcp_pt}',
                throttle_duration_sec=1.0)

    def _on_land_detected(self, msg: VehicleLandDetected):
        """Disarm once PX4 transitions to landed=True after arming."""
        prev_landed = self.is_landed
        self.is_landed = bool(msg.landed)

        elapsed_since_arm = time.monotonic() - self._last_arm_monotonic
        if (
            self.is_armed
            and not self._land_disarm_sent
            and not prev_landed
            and self.is_landed
            and elapsed_since_arm > LAND_DISARM_GRACE_S
        ):
            self._land_disarm_sent = True
            self.get_logger().info(
                f'VehicleLandDetected landed=True (after {elapsed_since_arm:.2f}s); sending DISARM.'
            )
            self.disarm(wait_ack=False)

    def control_loop_50hz(self):
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        # Hand lost: roll returns to level. Thrust is not changed here (see doc).
        if self.live_hand and time.monotonic() - self.last_hand_time > HAND_STALE_S:
            self.target_roll_deg = 0.0

        # A. Publish OffboardControlMode Heartbeat (Must be continuous)
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = now_us
        offboard_msg.attitude = True
        offboard_msg.body_rate = False
        offboard_msg.position = False
        offboard_msg.velocity = False
        offboard_msg.acceleration = False
        self.offboard_mode_pub.publish(offboard_msg)

        # B. Convert Roll (deg) to Quaternion [w, x, y, z] (Pitch=0, Yaw=0)
        roll_rad = math.radians(self.target_roll_deg)
        q_w = math.cos(roll_rad / 2.0)
        q_x = math.sin(roll_rad / 2.0)
        q_y = 0.0
        q_z = 0.0

        # C. Publish VehicleAttitudeSetpoint with NEGATIVE Z thrust
        att_msg = VehicleAttitudeSetpoint()
        att_msg.timestamp = now_us
        att_msg.q_d = [q_w, q_x, q_y, q_z]
        att_msg.thrust_body = [0.0, 0.0, -float(self.throttle)]  # Upward thrust is -Z
        self.attitude_setpoint_pub.publish(att_msg)

    def _on_command_ack(self, msg):
        """Record and log PX4 VehicleCommandAck responses."""
        self._ack_seq += 1
        self._last_ack = (
            self._ack_seq,
            msg.command,
            msg.result,
            msg.result_param1,
            msg.result_param2,
        )
        result_name = CMD_ACK_RESULT_NAMES.get(msg.result, f'UNKNOWN({msg.result})')
        if (
            msg.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            and msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
            and self._pending_arm_state is not None
        ):
            self.is_armed = self._pending_arm_state
            self._pending_arm_state = None
            if not self.is_armed:
                self._land_disarm_sent = False

        if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            self.get_logger().info(f'PX4 ACK cmd={msg.command}: {result_name}')
        elif msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
            self.get_logger().info(f'PX4 ACK cmd={msg.command}: {result_name}')
        else:
            self.get_logger().error(
                f'PX4 ACK cmd={msg.command}: {result_name} '
                f'(param1={msg.result_param1}, param2={msg.result_param2})'
            )

    def wait_for_command_subscribers(self, timeout_sec=1.0):
        """Spin until PX4 subscribes to /fmu/in/vehicle_command or timeout expires."""
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if (
                self.vehicle_cmd_pub.get_subscription_count() > 0
                and self._ack_sub.get_publisher_count() > 0
            ):
                return True
            rclpy.spin_once(self, timeout_sec=0.02)
        return self.vehicle_cmd_pub.get_subscription_count() > 0

    def _publish_vehicle_command(self, command, param1=0.0, param2=0.0):
        """Publish a VehicleCommand message to PX4."""
        cmd = VehicleCommand()
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        cmd.command = command
        cmd.param1 = float(param1)
        cmd.param2 = float(param2)
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self.vehicle_cmd_pub.publish(cmd)

    def _send_command_and_wait_ack(self, command, param1=0.0, param2=0.0, timeout_sec=1.5):
        """Publish a VehicleCommand and spin until a terminal ACK arrives or timeout."""
        start_seq = self._ack_seq
        self._publish_vehicle_command(command, param1=param1, param2=param2)
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self._last_ack is not None and self._last_ack[0] > start_seq:
                seq, ack_cmd, result, _, _ = self._last_ack
                start_seq = seq
                if ack_cmd == command and result != VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
                    return result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
        self.get_logger().error(f'Timed out waiting for PX4 ACK for cmd={command}.')
        return False

    def set_offboard_mode(self, wait_ack=False):
        """Send command to switch PX4 into OFFBOARD mode."""
        self.get_logger().info('Sending OFFBOARD mode command to PX4...')
        if wait_ack:
            return self._send_command_and_wait_ack(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                param1=1.0,  # Custom mode enabled
                param2=6.0,  # PX4_CUSTOM_MAIN_MODE_OFFBOARD
            )
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,  # Custom mode enabled
            param2=6.0,  # PX4_CUSTOM_MAIN_MODE_OFFBOARD
        )
        return True

    def arm(self, wait_ack=False):
        """Raise thrust above low-thrust threshold and send ARM command to PX4."""
        prev_throttle = self.throttle
        self.throttle = max(self.throttle, ARM_THROTTLE)
        if self.throttle != prev_throttle:
            self.get_logger().info(
                f'Raising throttle on ARM from {prev_throttle:.2f} to {self.throttle:.2f}.'
            )
        self._last_arm_monotonic = time.monotonic()
        self._land_disarm_sent = False
        self._pending_arm_state = True
        self.get_logger().info('Sending ARM command to PX4...')
        if wait_ack:
            return self._send_command_and_wait_ack(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=1.0,  # 1.0 = Arm
            )
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,  # 1.0 = Arm
        )
        return True

    def disarm(self, wait_ack=False):
        """Send DISARM command to PX4."""
        self._pending_arm_state = False
        self.get_logger().info('Sending DISARM command to PX4...')
        if wait_ack:
            return self._send_command_and_wait_ack(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=0.0,  # 0.0 = Disarm
            )
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0,  # 0.0 = Disarm
        )
        return True


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Control PX4 via hand gesture node in main loop or one-shot arm/disarm mode.'
    )
    parser.add_argument(
        'command',
        choices=['main', 'arm', 'disarm'],
        help='Execution mode: "main" runs the 50 Hz loop, "arm" sets offboard mode then arms, "disarm" sends disarm.',
    )
    parser.add_argument(
        '--live',
        action='store_true',
        help='(main only) Feed hand data into update_hand_data(). Default is dry run: log only.',
    )
    return parser.parse_args(argv)


def _spin_for_duration(node, duration_sec=0.25):
    """Spin the node executor so timer callbacks and DDS publications run."""
    end_time = time.monotonic() + duration_sec
    while time.monotonic() < end_time:
        rclpy.spin_once(node, timeout_sec=0.02)


def main(args=None):
    raw_args = sys.argv[1:] if args is None else args
    cli_args = parse_args(remove_ros_args(raw_args))

    # Disable rclpy's built-in signal handler so SIGINT/SIGTERM do not tear down
    # the ROS context before main can publish a DISARM command on exit.
    stop_requested = False

    def _request_stop(signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    rclpy.init(args=raw_args, signal_handler_options=SignalHandlerOptions.NO)
    node = HandGesturePX4Controller(live_hand=cli_args.live)
    exit_code = 0
    try:
        if cli_args.command == 'main':
            try:
                while rclpy.ok() and not stop_requested:
                    rclpy.spin_once(node, timeout_sec=0.05)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            if rclpy.ok():
                node.disarm(wait_ack=True)
        elif cli_args.command == 'arm':
            node.wait_for_command_subscribers(timeout_sec=1.0)
            # Stream offboard heartbeats first so PX4 accepts OFFBOARD mode
            _spin_for_duration(node, duration_sec=0.25)
            if not node.set_offboard_mode(wait_ack=True):
                exit_code = 1
            else:
                _spin_for_duration(node, duration_sec=0.10)
                if not node.arm(wait_ack=True):
                    exit_code = 1
        elif cli_args.command == 'disarm':
            node.wait_for_command_subscribers(timeout_sec=1.0)
            if not node.disarm(wait_ack=True):
                exit_code = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        if cli_args.command == 'main' and rclpy.ok():
            node.disarm(wait_ack=True)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if exit_code != 0:
        sys.exit(exit_code)


if __name__ == '__main__':
    main()