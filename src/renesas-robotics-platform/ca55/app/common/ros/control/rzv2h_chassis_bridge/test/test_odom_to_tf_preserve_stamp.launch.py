# SPDX-License-Identifier: Apache-2.0
#
# Launch test: odom_to_tf_node with use_ros_now_stamp=false.
# Verifies that the TF broadcast preserves the original /odom header.stamp
# (CR8 clock passthrough — stamps not overridden by CA55 clock).
#
# Isolation: os.environ["ROS_DOMAIN_ID"] = "97" at top-level module body
# affects both this test process and all launched child processes via env
# inheritance (unlike additional_env which only affects individual Node actions).
# Fixed domain 97 is acceptable because colcon test runs launch_test files
# sequentially, not in parallel. If parallel CI is added in the future,
# switch to unique topic remaps or dynamic domain assignment.

import os
os.environ["ROS_DOMAIN_ID"] = "97"  # must be before any import that touches DDS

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
                'use_ros_now_stamp': False,
                'use_sim_time': False,
                'odom_frame_id': 'odom',
                'base_frame_id': 'base_footprint',
            }],
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestOdomToTfPreserveStamp(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_preserve_stamp')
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

    def test_tf_preserves_original_stamp(self):
        # Clear before publishing to avoid any startup-race transforms.
        type(self).tf_msgs.clear()

        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.header.stamp.sec = 100
        odom.header.stamp.nanosec = 0
        odom.pose.pose.position.x = 1.0
        odom.pose.pose.orientation.w = 1.0

        # Publish at 20 Hz for 500 ms.
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            odom.header.stamp.sec = 100
            self.odom_pub.publish(odom)
            self._spin_for(0.05)

        odom_footprint = [
            t for t in self.tf_msgs
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint'
        ]
        self.assertGreater(len(odom_footprint), 0,
                           'expected at least one odom->base_footprint TF')

        with_correct_stamp = [t for t in odom_footprint if t.header.stamp.sec == 100]
        self.assertGreater(
            len(with_correct_stamp), 0,
            f'expected at least one TF with stamp.sec==100 (original CR8 stamp); '
            f'found stamps: {[t.header.stamp.sec for t in odom_footprint]}')

        wrong_stamp = [t for t in odom_footprint if t.header.stamp.sec != 100]
        self.assertEqual(
            len(wrong_stamp), 0,
            f'expected no TF with stamp.sec != 100 (use_ros_now_stamp=false); '
            f'found {len(wrong_stamp)} with unexpected stamps: '
            f'{[t.header.stamp.sec for t in wrong_stamp]}')
