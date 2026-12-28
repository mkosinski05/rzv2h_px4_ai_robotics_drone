#!/usr/bin/env python3
"""
force_disarm_px4.py
Standalone ROS 2 bench utility to force-disarm PX4 via Micro-XRCE-DDS
regardless of landed state (uses MAV_CMD_COMPONENT_ARM_DISARM param2=21196.0).

WARNING: Intended strictly for bench testing with propellers removed.
"""
import argparse
import sys
import time

from px4_msgs.msg import VehicleCommand, VehicleCommandAck
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.utilities import remove_ros_args

FORCE_DISARM_MAGIC = 21196.0

CMD_ACK_RESULT_NAMES = {
    VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED: 'ACCEPTED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED: 'TEMPORARILY_REJECTED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED: 'DENIED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_UNSUPPORTED: 'UNSUPPORTED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_FAILED: 'FAILED',
    VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS: 'IN_PROGRESS',
    VehicleCommandAck.VEHICLE_CMD_RESULT_CANCELLED: 'CANCELLED',
}


class ForceDisarmNode(Node):

    def __init__(self, target_system=1, target_component=1):
        super().__init__('px4_force_disarm_backup')
        self.target_system = target_system
        self.target_component = target_component

        # Micro-XRCE-DDS QoS matching PX4 /fmu/in/vehicle_command
        cmd_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        ack_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self._cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', cmd_qos
        )
        self._ack_sub = self.create_subscription(
            VehicleCommandAck, '/fmu/out/vehicle_command_ack', self._on_ack, ack_qos
        )

        self._ack_seq = 0
        self._last_ack = None

    def _on_ack(self, msg: VehicleCommandAck):
        self._ack_seq += 1
        self._last_ack = (
            self._ack_seq,
            msg.command,
            msg.result,
            msg.result_param1,
            msg.result_param2,
        )
        result_name = CMD_ACK_RESULT_NAMES.get(msg.result, f'UNKNOWN({msg.result})')
        if msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
            self.get_logger().info(f'PX4 ACK cmd={msg.command}: {result_name}')
        elif msg.result == VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS:
            self.get_logger().info(f'PX4 ACK cmd={msg.command}: {result_name}')
        else:
            self.get_logger().error(
                f'PX4 ACK cmd={msg.command}: {result_name} '
                f'(param1={msg.result_param1}, param2={msg.result_param2})'
            )

    def wait_for_px4(self, timeout_sec=1.5):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if (
                self._cmd_pub.get_subscription_count() > 0
                and self._ack_sub.get_publisher_count() > 0
            ):
                return True
            rclpy.spin_once(self, timeout_sec=0.02)
        return self._cmd_pub.get_subscription_count() > 0

    def send_force_disarm(self, timeout_sec=1.5):
        start_seq = self._ack_seq

        cmd = VehicleCommand()
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        cmd.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
        cmd.param1 = 0.0                  # 0.0 = Disarm
        cmd.param2 = FORCE_DISARM_MAGIC   # 21196.0 = Force disarm (ignore landed/in-air checks)
        cmd.target_system = self.target_system
        cmd.target_component = self.target_component
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True

        self.get_logger().warning(
            'Sending FORCE DISARM (param1=0.0, param2=21196.0) to PX4...'
        )
        self._cmd_pub.publish(cmd)

        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self._last_ack is not None and self._last_ack[0] > start_seq:
                seq, ack_cmd, result, _, _ = self._last_ack
                start_seq = seq
                if (
                    ack_cmd == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
                    and result != VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS
                ):
                    return result == VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED

        self.get_logger().error('Timed out waiting for PX4 FORCE DISARM ACK.')
        return False


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description='Standalone bench backup script to force-disarm PX4 via ROS 2 DDS.'
    )
    parser.add_argument(
        '--wait-timeout',
        type=float,
        default=1.5,
        help='Seconds to wait for PX4 DDS discovery (default: 1.5).',
    )
    parser.add_argument(
        '--ack-timeout',
        type=float,
        default=1.5,
        help='Seconds to wait for VehicleCommandAck per attempt (default: 1.5).',
    )
    parser.add_argument(
        '--retries',
        type=int,
        default=2,
        help='Number of force-disarm attempts if ACK fails or times out (default: 2).',
    )
    parser.add_argument(
        '--target-system',
        type=int,
        default=1,
        help='PX4 target_system ID (default: 1).',
    )
    parser.add_argument(
        '--target-component',
        type=int,
        default=1,
        help='PX4 target_component ID (default: 1).',
    )
    return parser.parse_args(argv)


def main(args=None):
    raw_args = sys.argv[1:] if args is None else args
    cli_args = parse_args(remove_ros_args(raw_args))

    rclpy.init(args=raw_args)
    node = ForceDisarmNode(
        target_system=cli_args.target_system,
        target_component=cli_args.target_component,
    )

    exit_code = 1
    try:
        if not node.wait_for_px4(timeout_sec=cli_args.wait_timeout):
            node.get_logger().warning(
                'PX4 subscriber not confirmed before timeout; sending command anyway.'
            )

        for attempt in range(1, max(cli_args.retries, 1) + 1):
            node.get_logger().info(
                f'Force-disarm attempt {attempt}/{max(cli_args.retries, 1)}...'
            )
            if node.send_force_disarm(timeout_sec=cli_args.ack_timeout):
                node.get_logger().info('FORCE DISARM accepted by PX4.')
                exit_code = 0
                break
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    sys.exit(exit_code)


if __name__ == '__main__':
    main()
