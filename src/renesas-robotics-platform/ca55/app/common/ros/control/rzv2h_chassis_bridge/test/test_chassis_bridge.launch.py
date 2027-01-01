# SPDX-License-Identifier: Apache-2.0
#
# Smoke test for cmd_bridge_node + odom_to_tf_node end-to-end:
#   - sustained /cmd_vel @ 20 Hz produces non-zero /wl/in/cmd_body
#   - sustained /odom @ 20 Hz with correct frame IDs produces a
#     /tf transform odom -> base_footprint
#   - stale /cmd_vel (publisher killed) → /wl/in/cmd_body zeroes out
#   - /odom with wrong header.frame_id drops TF (no odom->base_footprint)
#   - /odom with wrong child_frame_id drops TF
#   - static base_footprint->base_link TF present when enable_base_footprint_tf=true
#     (TRANSIENT_LOCAL — received even by a late-joining subscriber)
#
# Phase 5A: generate_test_description launches chassis_bridge.launch.py via
# IncludeLaunchDescription (avoids double-launching nodes that manual Node()
# declarations would cause when both are present in the same graph).
#
# Stale-input + frame-mismatch behaviour is covered by the gtest core
# tests (deterministic with fake clock). This launch_test confirms the
# DDS graph wiring + QoS compatibility on the real rclcpp runtime.

import os
import time
import unittest

import launch
import launch.actions
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest

from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rzv2h_chassis_msgs.msg import CmdBody
from tf2_msgs.msg import TFMessage


@pytest.mark.launch_test
def generate_test_description():
    pkg_share = get_package_share_directory('rzv2h_chassis_bridge')
    launch_file = os.path.join(pkg_share, 'launch', 'chassis_bridge.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={
                'enable_base_footprint_tf': 'true',
                'base_link_z_offset': '0.3',
                'use_ros_now_stamp': 'false',
            }.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestChassisBridge(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('chassis_bridge_smoke')

        cls.cmd_body_msgs = []
        cls.tf_msgs = []

        cmd_body_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )

        cls.node.create_subscription(
            CmdBody, '/wl/in/cmd_body',
            lambda m: cls.cmd_body_msgs.append(m),
            cmd_body_qos)

        cls.node.create_subscription(
            TFMessage, '/tf',
            lambda m: cls.tf_msgs.extend(m.transforms),
            10)

        # NOTE: the /tf_static subscription is intentionally NOT created here.
        # static_transform_publisher latches its sample with TRANSIENT_LOCAL
        # durability and delivers it to a subscriber only at the moment QoS
        # matches. If we subscribed in setUpClass and cleared the buffer in the
        # test, a sample that arrived before the clear would be lost forever
        # (the publisher will not republish). The static-TF test creates its own
        # fresh subscription inside the test method and never clears it.

        # Publishers (Reliable / depth 10 -- match nodes' subscriptions)
        cls.cmd_vel_pub = cls.node.create_publisher(Twist, '/cmd_vel', 10)
        cls.odom_pub    = cls.node.create_publisher(Odometry, '/odom', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_sustained_cmd_vel_produces_nonzero_cmd_body(self):
        type(self).cmd_body_msgs.clear()
        twist = Twist()
        twist.linear.x = 0.3
        twist.angular.z = 0.5
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            self.cmd_vel_pub.publish(twist)
            self._spin_for(0.05)
        nonzero = [m for m in self.cmd_body_msgs
                   if abs(m.linear_x_mps) > 1e-3 or abs(m.angular_z_radps) > 1e-3]
        self.assertGreater(len(nonzero), 0,
                           f'expected non-zero CmdBody; received {len(self.cmd_body_msgs)} '
                           f'messages, all zeroed')

    def test_odom_with_correct_frames_produces_tf(self):
        type(self).tf_msgs.clear()
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = 1.0
        odom.pose.pose.position.y = 2.0
        odom.pose.pose.position.z = 0.5
        odom.pose.pose.orientation.w = 1.0
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            self.odom_pub.publish(odom)
            self._spin_for(0.05)

        matches = [t for t in self.tf_msgs
                   if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint']
        self.assertGreater(len(matches), 0,
                           f'expected odom -> base_footprint transform; received '
                           f'{len(self.tf_msgs)} TF messages')
        last = matches[-1]
        self.assertAlmostEqual(last.transform.translation.x, 1.0, places=3)
        self.assertAlmostEqual(last.transform.translation.y, 2.0, places=3)
        self.assertAlmostEqual(last.transform.translation.z, 0.0, places=6)

    def test_odom_with_wrong_header_frame_id_produces_no_tf(self):
        type(self).tf_msgs.clear()
        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = 5.0
        odom.pose.pose.orientation.w = 1.0
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            self.odom_pub.publish(odom)
            self._spin_for(0.05)

        matches = [t for t in self.tf_msgs
                   if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint']
        self.assertEqual(len(matches), 0,
                         f'expected no odom->base_footprint TF on header frame mismatch; '
                         f'got {len(matches)} transforms')

    def test_odom_with_wrong_child_frame_id_produces_no_tf(self):
        type(self).tf_msgs.clear()
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = 5.0
        odom.pose.pose.orientation.w = 1.0
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            self.odom_pub.publish(odom)
            self._spin_for(0.05)

        matches = [t for t in self.tf_msgs
                   if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint']
        self.assertEqual(len(matches), 0,
                         f'expected no odom->base_footprint TF on child frame mismatch; '
                         f'got {len(matches)} transforms')

    def test_static_base_footprint_tf_broadcast(self):
        # TRANSIENT_LOCAL late-join test. Create a FRESH subscription here, after
        # the static_transform_publisher has already started and latched its
        # sample. A TRANSIENT_LOCAL publisher replays its latched sample to each
        # newly-matched subscriber, so this late-joining subscriber must receive
        # base_footprint -> base_link without the publisher republishing. The
        # buffer is never cleared after creation (clearing could discard the
        # one-shot latched sample irrecoverably).
        tf_static_msgs = []
        tf_static_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        sub = self.node.create_subscription(
            TFMessage, '/tf_static',
            lambda m: tf_static_msgs.extend(m.transforms),
            tf_static_qos)
        try:
            # Spin to let the latched sample propagate to the fresh subscriber.
            self._spin_for(2.0)
        finally:
            self.node.destroy_subscription(sub)

        matches = [t for t in tf_static_msgs
                   if t.header.frame_id == 'base_footprint'
                   and t.child_frame_id == 'base_link']
        self.assertGreater(
            len(matches), 0,
            f'expected base_footprint->base_link in /tf_static '
            f'(enable_base_footprint_tf=true); received {len(tf_static_msgs)} '
            f'static transforms total')

        last = matches[-1]
        self.assertAlmostEqual(last.transform.translation.x, 0.0, places=6)
        self.assertAlmostEqual(last.transform.translation.y, 0.0, places=6)
        self.assertAlmostEqual(last.transform.translation.z, 0.3, places=3,
                               msg='base_link_z_offset=0.3 expected')
        self.assertAlmostEqual(last.transform.rotation.x, 0.0, places=6)
        self.assertAlmostEqual(last.transform.rotation.y, 0.0, places=6)
        self.assertAlmostEqual(last.transform.rotation.z, 0.0, places=6)
        self.assertAlmostEqual(last.transform.rotation.w, 1.0, places=6,
                               msg='identity rotation expected')
