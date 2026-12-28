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
from collections import deque

from px4_msgs.msg import (
    OffboardControlMode,
    VehicleAttitudeSetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleStatus,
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
FORCE_DISARM_MAGIC = 21196.0
THRUST_MIN_THUMB_DOWN = 0.05
THRUST_MAX_THUMB_UP = 0.30
THRUST_STEP = 0.01
THRUST_STEP_INTERVAL_S = 0.25
PALM_THRUST_RAMP_PER_S = 0.05
GESTURE_CONFIRM_S = 0.75
GESTURE_ARM_HOLD_S = 2.0
VEHICLE_STATUS_STALE_S = 1.0
OFFBOARD_PRESTREAM_S = 1.2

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

    def __init__(
        self, live_hand=False, force_disarm_on_exit=True, publish_setpoints=True,
        gesture_arm_enabled=False,
    ):
        super().__init__('hand_gesture_px4_controller')

        # Hand input. live_hand=False (default) is dry run: the subscriber
        # logs the values it would use but does NOT call update_hand_data().
        self.live_hand = live_hand
        self.force_disarm_on_exit = force_disarm_on_exit
        self.publish_setpoints = publish_setpoints
        self.gesture_arm_enabled = gesture_arm_enabled
        self.latest_gesture = None         # (name, track_id, monotonic time)
        self.last_hand_time = 0.0          # monotonic time of last usable hand frame
        self._thrust_gesture_candidate = None
        self._thrust_gesture_since = 0.0
        self._last_thrust_step = 0.0
        self._last_palm_update = None
        self._last_thrust_log = 0.0
        self._fist_candidate_since = None
        self._fist_command_consumed = False
        self._first_offboard_publish_at = None
        self._last_offboard_publish_at = None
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
        self.offboard_mode_pub = None
        self.attitude_setpoint_pub = None
        if self.publish_setpoints:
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
        self._ack_seq = 0
        self._last_ack = None
        self._ack_events = deque(maxlen=32)
        self._pending_arm_state = None
        self._last_vehicle_status = None
        self._vehicle_status_sub = self.create_subscription(
            VehicleStatus, '/fmu/out/vehicle_status', self._on_vehicle_status, ack_qos
        )

        # Control state
        self.target_roll_deg = 0.0  # Commanded roll (-25 to +25 deg)
        self.throttle = 0.10  # 10% throttle for bench test (0.0 to 1.0)
        self.is_armed = False

        # Continuous 50 Hz control loop (mandatory: PX4 failsafes if heartbeat < 2 Hz or gap > 0.5s)
        self.timer = None
        if self.publish_setpoints:
            self.timer = self.create_timer(0.02, self.control_loop_50hz)
        self.get_logger().info('Hand Gesture PX4 Controller initialized at 50 Hz.')
        if self.gesture_arm_enabled:
            self.get_logger().warning(
                'Gesture ARM enabled: hold a hand-only HAND_FIST continuously for '
                f'{GESTURE_ARM_HOLD_S:.1f} s. Requires fresh PX4 status and passing preflight.'
            )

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

        # 2. Process deliberate, sustained gestures for thrust.
        now = time.monotonic()
        if self.gesture_arm_enabled:
            if gesture_name == 'HAND_FIST':
                if self._fist_candidate_since is None:
                    self._fist_candidate_since = now
                    self._fist_command_consumed = False
                    self.get_logger().info(
                        'Hand-only HAND_FIST recognized; keep holding for '
                        f'{GESTURE_ARM_HOLD_S:.1f} s to request ARM.'
                    )
            else:
                if self._fist_candidate_since is not None:
                    self.get_logger().info(
                        'HAND_FIST hold interrupted by '
                        f'{gesture_name}; the 2-second arm timer reset.'
                    )
                self._fist_candidate_since = None
                self._fist_command_consumed = False

        thrust_gestures = {'THUMBS_UP', 'THUMBS_DOWN', 'OPEN_PALM'}
        if gesture_name not in thrust_gestures:
            self._thrust_gesture_candidate = None
            self._last_palm_update = None
        elif gesture_name != self._thrust_gesture_candidate:
            self._thrust_gesture_candidate = gesture_name
            self._thrust_gesture_since = now
            self._last_thrust_step = now
            self._last_palm_update = None
        elif now - self._thrust_gesture_since >= GESTURE_CONFIRM_S:
            if gesture_name == 'THUMBS_UP' and now - self._last_thrust_step >= THRUST_STEP_INTERVAL_S:
                old_throttle = self.throttle
                self.throttle = min(self.throttle + THRUST_STEP, THRUST_MAX_THUMB_UP)
                self._last_thrust_step = now
                if self.throttle != old_throttle:
                    self._log_thrust_change(gesture_name, now)
            elif gesture_name == 'THUMBS_DOWN' and now - self._last_thrust_step >= THRUST_STEP_INTERVAL_S:
                old_throttle = self.throttle
                if self.throttle > THRUST_MIN_THUMB_DOWN:
                    self.throttle = max(
                        self.throttle - THRUST_STEP, THRUST_MIN_THUMB_DOWN
                    )
                self._last_thrust_step = now
                if self.throttle != old_throttle:
                    self._log_thrust_change(gesture_name, now)
            elif gesture_name == 'OPEN_PALM':
                if self._last_palm_update is not None:
                    dt = min(max(now - self._last_palm_update, 0.0), 0.1)
                    old_throttle = self.throttle
                    self.throttle = max(0.0, self.throttle - PALM_THRUST_RAMP_PER_S * dt)
                    if self.throttle != old_throttle:
                        self._log_thrust_change(gesture_name, now)
                self._last_palm_update = now

    def _log_thrust_change(self, gesture_name, now):
        """Report thrust changes without flooding the 30 Hz hand callback log."""
        if now - self._last_thrust_log >= 1.0 or self.throttle == 0.0:
            self.get_logger().info(
                f'Gesture {gesture_name}: thrust setpoint={self.throttle:.3f}'
            )
            self._last_thrust_log = now

    def _on_gesture(self, msg):
        """Keep only hand_v1 messages; body/bridge messages must not reset arm hold."""
        if (
            msg.observation != GestureObservation.OBS_CUSTOM
            or msg.vocabulary != 'hand_v1'
        ):
            return
        name = msg.label.upper()
        # Hand-only labels drive gestures. Body-pose and QGC bridge messages on
        # this shared topic are ignored so they cannot interrupt the fist timer.
        name = {
            'HAND_THUMBS_UP': 'THUMBS_UP',
            'HAND_THUMBS_DOWN': 'THUMBS_DOWN',
            'HAND_OPEN_PALM': 'OPEN_PALM',
            'THUMBS_UP': 'THUMBS_UP',
            'THUMBS_DOWN': 'THUMBS_DOWN',
            'OPEN_PALM': 'OPEN_PALM',
        }.get(name, name)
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

    def control_loop_50hz(self):
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        # Hand lost: roll returns to level. Thrust is not changed here (see doc).
        if self.live_hand and time.monotonic() - self.last_hand_time > HAND_STALE_S:
            self.target_roll_deg = 0.0
            if self.gesture_arm_enabled:
                self._fist_candidate_since = None
                self._fist_command_consumed = False

        # A. Publish OffboardControlMode Heartbeat (Must be continuous)
        offboard_msg = OffboardControlMode()
        offboard_msg.timestamp = now_us
        offboard_msg.attitude = True
        offboard_msg.body_rate = False
        offboard_msg.position = False
        offboard_msg.velocity = False
        offboard_msg.acceleration = False
        now = time.monotonic()
        if self._first_offboard_publish_at is None:
            self._first_offboard_publish_at = now
        self._last_offboard_publish_at = now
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

    def _fist_is_current(self):
        """Return whether fresh hand-only fist and hand data still agree."""
        now = time.monotonic()
        if self.latest_gesture is None:
            return False
        name, _, gesture_time = self.latest_gesture
        return (
            name == 'HAND_FIST'
            and now - gesture_time <= GESTURE_STALE_S
            and now - self.last_hand_time <= HAND_STALE_S
            and self._fist_candidate_since is not None
            and now - self._fist_candidate_since >= GESTURE_ARM_HOLD_S
        )

    def _gesture_arm_state_ready(self, require_offboard=False):
        """Require recent PX4 state, disarmed, healthy, and optionally Offboard."""
        if self._last_vehicle_status is None:
            self.get_logger().error('Gesture ARM blocked: PX4 VehicleStatus is unavailable.')
            return False
        status_time, status = self._last_vehicle_status
        if time.monotonic() - status_time > VEHICLE_STATUS_STALE_S:
            self.get_logger().error('Gesture ARM blocked: PX4 VehicleStatus is stale.')
            return False
        if status.arming_state != VehicleStatus.ARMING_STATE_DISARMED:
            self.get_logger().warning(
                f'Gesture ARM ignored: arming_state={status.arming_state}, expected disarmed.'
            )
            return False
        if not status.pre_flight_checks_pass or status.failsafe:
            self.get_logger().error(
                'Gesture ARM blocked: PX4 preflight checks are not passing or failsafe is active.'
            )
            return False
        if require_offboard and status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.get_logger().error(
                f'Gesture ARM blocked: nav_state={status.nav_state}, expected Offboard.'
            )
            return False
        return True

    def process_gesture_arm_request(self):
        """Arm once after a sustained, opt-in, hand-only fist gesture."""
        if (
            not self.gesture_arm_enabled
            or self._fist_candidate_since is None
            or self._fist_command_consumed
            or time.monotonic() - self._fist_candidate_since < GESTURE_ARM_HOLD_S
        ):
            return

        # Require a release and new fist before any retry, even when a check fails.
        self._fist_command_consumed = True
        if not self._fist_is_current():
            self.get_logger().warning('HAND_FIST arm request expired before processing.')
            return

        if not self.publish_setpoints or self._first_offboard_publish_at is None:
            self.get_logger().error('Gesture ARM requires the T3 Offboard setpoint stream.')
            return
        now = time.monotonic()
        if (
            now - self._first_offboard_publish_at < OFFBOARD_PRESTREAM_S
            or self._last_offboard_publish_at is None
            or now - self._last_offboard_publish_at > 0.5
            or self.offboard_mode_pub.get_subscription_count() == 0
        ):
            self.get_logger().error(
                'Gesture ARM blocked: Offboard setpoints have not streamed continuously '
                'for at least 1.2 s to PX4.'
            )
            return

        if not self._gesture_arm_state_ready():
            return

        self.get_logger().warning(
            'HAND_FIST held for 2 s: requesting OFFBOARD mode and ARM.'
        )
        if not self.wait_for_command_subscribers(timeout_sec=5.0):
            self.get_logger().error(
                'Gesture ARM blocked: PX4 command or ACK endpoint is missing.'
            )
            return
        if not self._fist_is_current():
            self.get_logger().warning(
                'Gesture ARM cancelled before OFFBOARD request because HAND_FIST was released.'
            )
            return
        if not self._gesture_arm_state_ready():
            return
        if not self.set_offboard_mode(wait_ack=True):
            self.get_logger().error('Gesture ARM stopped: OFFBOARD mode was not confirmed.')
            return
        _spin_for_duration(self, duration_sec=0.20)
        if not self._fist_is_current():
            self.get_logger().warning(
                'Gesture ARM cancelled before ARM command because HAND_FIST was released.'
            )
            return
        if not self._gesture_arm_state_ready(require_offboard=True):
            return
        self.arm(wait_ack=True)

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
        self._ack_events.append(self._last_ack)
        result_name = CMD_ACK_RESULT_NAMES.get(msg.result, f'UNKNOWN({msg.result})')
        if (
            msg.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            and self._pending_arm_state is not None
            and msg.result != VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS
        ):
            if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
                self.is_armed = self._pending_arm_state
            self._pending_arm_state = None

        if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            self.get_logger().info(f'PX4 ACK cmd={msg.command}: {result_name}')
        elif msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
            self.get_logger().info(f'PX4 ACK cmd={msg.command}: {result_name}')
        else:
            self.get_logger().error(
                f'PX4 ACK cmd={msg.command}: {result_name} '
                f'(param1={msg.result_param1}, param2={msg.result_param2})'
            )

    def _on_vehicle_status(self, msg):
        """Track fresh PX4 state so a lost best-effort ACK is not mistaken for failure."""
        received_at = time.monotonic()
        self._last_vehicle_status = (received_at, msg)
        self.is_armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        if self._pending_arm_state is not None and self.is_armed == self._pending_arm_state:
            self._pending_arm_state = None

    def wait_for_command_subscribers(self, timeout_sec=1.0):
        """Spin until PX4 receives commands and publishes command acknowledgements."""
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if (
                self.vehicle_cmd_pub.get_subscription_count() > 0
                and self._ack_sub.get_publisher_count() > 0
            ):
                return True
            rclpy.spin_once(self, timeout_sec=0.02)
        return (
            self.vehicle_cmd_pub.get_subscription_count() > 0
            and self._ack_sub.get_publisher_count() > 0
        )

    def wait_for_offboard_publisher(self, timeout_sec=5.0):
        """Wait for the persistent T3 process to publish OffboardControlMode."""
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if self.count_publishers('/fmu/in/offboard_control_mode') > 0:
                return True
            rclpy.spin_once(self, timeout_sec=0.02)
        return self.count_publishers('/fmu/in/offboard_control_mode') > 0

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

    def _send_command_and_wait_ack(
        self, command, param1=0.0, param2=0.0, timeout_sec=5.0,
        expected_status=None,
    ):
        """Publish a command; accept its ACK or confirm its requested VehicleStatus."""
        start_seq = self._ack_seq
        sent_at = time.monotonic()
        self._publish_vehicle_command(command, param1=param1, param2=param2)
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            for seq, ack_cmd, result, _, _ in self._ack_events:
                if seq <= start_seq or ack_cmd != command:
                    continue
                start_seq = seq
                if result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
                    continue
                return result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED

            if expected_status is not None and self._last_vehicle_status is not None:
                received_at, status = self._last_vehicle_status
                field_name, expected_value = expected_status
                if (
                    received_at >= sent_at
                    and getattr(status, field_name) == expected_value
                ):
                    self.get_logger().warning(
                        f'No ACK for cmd={command}, but fresh VehicleStatus confirms '
                        f'{field_name}={expected_value}.'
                    )
                    return True

        status_note = ' VehicleStatus is unavailable or did not confirm the requested state.'
        if self._last_vehicle_status is not None:
            _, status = self._last_vehicle_status
            status_note = (
                f' Latest VehicleStatus: arming_state={status.arming_state}, '
                f'nav_state={status.nav_state}, '
                f'pre_flight_checks_pass={status.pre_flight_checks_pass}.'
            )
        self.get_logger().error(
            f'Timed out waiting for PX4 ACK for cmd={command}.{status_note} '
            'Do not retry until the PX4 state is checked.'
        )
        return False

    def set_offboard_mode(self, wait_ack=False):
        """Send command to switch PX4 into OFFBOARD mode."""
        self.get_logger().info('Sending OFFBOARD mode command to PX4...')
        if wait_ack:
            return self._send_command_and_wait_ack(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                param1=1.0,  # Custom mode enabled
                param2=6.0,  # PX4_CUSTOM_MAIN_MODE_OFFBOARD
                expected_status=('nav_state', VehicleStatus.NAVIGATION_STATE_OFFBOARD),
            )
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,  # Custom mode enabled
            param2=6.0,  # PX4_CUSTOM_MAIN_MODE_OFFBOARD
        )
        return True

    def arm(self, wait_ack=False):
        """Send ARM command to PX4."""
        self._pending_arm_state = True
        self.get_logger().info('Sending ARM command to PX4...')
        if wait_ack:
            return self._send_command_and_wait_ack(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=1.0,  # 1.0 = Arm
                expected_status=('arming_state', VehicleStatus.ARMING_STATE_ARMED),
            )
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,  # 1.0 = Arm
        )
        return True

    def disarm(self, wait_ack=False, force=False):
        """Send DISARM command to PX4 (with param2=21196.0 force override when force=True)."""
        param2 = FORCE_DISARM_MAGIC if force else 0.0
        self._pending_arm_state = False
        if force:
            self.get_logger().warning('Sending FORCE DISARM (param2=21196.0) command to PX4...')
        else:
            self.get_logger().info('Sending DISARM command to PX4...')
        if wait_ack:
            return self._send_command_and_wait_ack(
                VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                param1=0.0,  # 0.0 = Disarm
                param2=param2,
                expected_status=('arming_state', VehicleStatus.ARMING_STATE_DISARMED),
            )
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0,  # 0.0 = Disarm
            param2=param2,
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
    parser.add_argument(
        '--gesture-arm',
        action='store_true',
        help=(
            '(main --live only) Enable arming from a hand-only HAND_FIST held '
            'continuously for 2 seconds.'
        ),
    )
    parser.add_argument(
        '--force',
        action='store_true',
        help='Force disarm (param2=21196.0) on disarm command or main shutdown.',
    )
    args = parser.parse_args(argv)
    if args.gesture_arm and (args.command != 'main' or not args.live):
        parser.error('--gesture-arm requires command main and the --live option')
    return args


def _spin_for_duration(node, duration_sec=1.2):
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
    node = HandGesturePX4Controller(
        live_hand=cli_args.live,
        force_disarm_on_exit=cli_args.force,
        publish_setpoints=(cli_args.command == 'main'),
        gesture_arm_enabled=cli_args.gesture_arm,
    )
    exit_code = 0
    try:
        if cli_args.command == 'main':
            try:
                while rclpy.ok() and not stop_requested:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if cli_args.gesture_arm:
                        node.process_gesture_arm_request()
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
            if rclpy.ok():
                node.disarm(wait_ack=True, force=node.force_disarm_on_exit)
        elif cli_args.command == 'arm':
            if not node.wait_for_offboard_publisher(timeout_sec=5.0):
                node.get_logger().error(
                    'T3 Offboard heartbeat publisher is missing; '
                    'no mode or arm command was sent.'
                )
                exit_code = 1
            elif not node.wait_for_command_subscribers(timeout_sec=5.0):
                command_subscribers = node.vehicle_cmd_pub.get_subscription_count()
                ack_publishers = node._ack_sub.get_publisher_count()
                node.get_logger().error(
                    'PX4 command subscriber or command-ACK publisher is missing; '
                    f'command_subscribers={command_subscribers}, '
                    f'ack_publishers={ack_publishers}; no mode or arm command was sent.'
                )
                exit_code = 1
            # T3 is the sole setpoint publisher; confirm its stream has time to prestream.
            if exit_code == 0:
                _spin_for_duration(node, duration_sec=1.2)
                if node.count_publishers('/fmu/in/offboard_control_mode') == 0:
                    node.get_logger().error(
                        'T3 Offboard heartbeat publisher disappeared; '
                        'no mode or arm command was sent.'
                    )
                    exit_code = 1
                elif not node.set_offboard_mode(wait_ack=True):
                    exit_code = 1
                else:
                    _spin_for_duration(node, duration_sec=0.20)
                    if not node.arm(wait_ack=True):
                        exit_code = 1
        elif cli_args.command == 'disarm':
            if not node.wait_for_command_subscribers(timeout_sec=5.0):
                command_subscribers = node.vehicle_cmd_pub.get_subscription_count()
                ack_publishers = node._ack_sub.get_publisher_count()
                node.get_logger().error(
                    'PX4 command subscriber or command-ACK publisher is missing; '
                    f'command_subscribers={command_subscribers}, '
                    f'ack_publishers={ack_publishers}; no disarm command was sent.'
                )
                exit_code = 1
            elif not node.disarm(wait_ack=True, force=cli_args.force):
                exit_code = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        if cli_args.command == 'main' and rclpy.ok():
            node.disarm(wait_ack=True, force=node.force_disarm_on_exit)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if exit_code != 0:
        sys.exit(exit_code)


if __name__ == '__main__':
    main()
