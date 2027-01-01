# SPDX-License-Identifier: Apache-2.0
#
# Launch test: odom_to_tf_node with use_ros_now_stamp=true.
# Verifies that the TF broadcast timestamp is overridden with the CA55
# system clock (not the original /odom header.stamp from CR8).
#
# Uses time.time_ns() (Python wall clock) for timestamp assertions — NOT
# rclpy.clock.Clock() which respects use_sim_time and could return 0 or
# sim time. time.time_ns() is always the real system wall clock.
#
# Isolation: os.environ["ROS_DOMAIN_ID"] = "98" at top-level module body
# affects both this test process and all launched child processes via env
# inheritance. Fixed domain 98 is acceptable because colcon test runs
# launch_test files sequentially. If parallel CI is added in the future,
# switch to unique topic remaps or dynamic domain assignment.

import os
os.environ["ROS_DOMAIN_ID"] = "98"  # must be before any import that touches DDS

import time
import unittest

import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest

import rclpy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage


@pytest.mark.launch_test
def generate_test_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='rzv2h_chassis_bridge',
            executable='odom_to_tf_node',
            parameters=[{
                'use_ros_now_stamp': True,
                'use_sim_time': False,
                'odom_frame_id': 'odom',
                'base_frame_id': 'base_footprint',
            }],
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestOdomToTfUseRosNowStamp(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_use_ros_now_stamp')
        cls.tf_msgs = []

        cls.node.create_subscription(
            TFMessage, '/tf',
            lambda m: cls.tf_msgs.extend(m.transforms),
            10)
        cls.odom_pub = cls.node.create_publisher(Odometry, '/odom', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def test_tf_stamp_is_ca55_wall_clock(self):
        # Clear before publishing to avoid startup-race transforms.
        type(self).tf_msgs.clear()

        # Record wall-clock window before publishing.
        # time.time_ns() is used — NOT rclpy.clock.Clock() — because rclpy
        # respects use_sim_time and would return 0 in sim context.
        t_before_ns = time.time_ns()

        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.header.stamp.sec = 100   # intentionally stale CR8 stamp
        odom.header.stamp.nanosec = 0
        odom.pose.pose.orientation.w = 1.0

        # Publish at 20 Hz for 500 ms.
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self.odom_pub.publish(odom)
            self._spin_for(0.05)

        t_after_ns = time.time_ns()
        # Add 200 ms CI margin to the upper bound.
        t_upper_ns = t_after_ns + 200_000_000

        odom_footprint = [
            t for t in self.tf_msgs
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint'
        ]
        self.assertGreater(len(odom_footprint), 0,
                           'expected at least one odom->base_footprint TF')

        def stamp_ns(t):
            return t.header.stamp.sec * 1_000_000_000 + t.header.stamp.nanosec

        # At least one TF must have a stamp within the wall-clock window.
        in_window = [
            t for t in odom_footprint
            if t_before_ns <= stamp_ns(t) <= t_upper_ns
        ]
        self.assertGreater(
            len(in_window), 0,
            f'expected at least one TF with CA55 wall-clock stamp '
            f'(t_before={t_before_ns}, t_after+200ms={t_upper_ns}); '
            f'found stamps (ns): {[stamp_ns(t) for t in odom_footprint[:5]]}')

        # None of the captured TFs should have the stale CR8 stamp (sec==100).
        with_old_stamp = [t for t in odom_footprint if t.header.stamp.sec == 100]
        self.assertEqual(
            len(with_old_stamp), 0,
            f'expected no TF with the original CR8 stamp (sec==100); '
            f'use_ros_now_stamp=true should override all stamps. '
            f'Found {len(with_old_stamp)} with old stamp.')
