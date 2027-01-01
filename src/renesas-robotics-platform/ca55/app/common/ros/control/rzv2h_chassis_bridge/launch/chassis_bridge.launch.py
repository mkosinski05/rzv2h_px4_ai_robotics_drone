# SPDX-License-Identifier: Apache-2.0
#
# rzv2h_chassis_bridge — Phase 4/5A launch.
# Starts cmd_bridge_node (/cmd_vel -> /wl/in/cmd_body) and
# odom_to_tf_node (/odom -> /tf odom -> base_footprint).
#
# Phase 5A additions:
#   enable_base_footprint_tf  — opt-in static base_footprint->base_link TF (default false)
#   base_link_z_offset        — z offset in metres for standing posture (default 0.3)
#   use_ros_now_stamp         — restamp TF broadcast with CA55 clock (bring-up workaround only)
#
# WARNING: Do NOT set enable_base_footprint_tf=true if the robot URDF already declares a
# 'base_footprint->base_link' fixed joint and robot_state_publisher is running — that would
# produce a duplicate TF and tf2 will reject one of them silently.
#
# Spec: docs/wl_chassis_interfaces.md §"Phase 4 CA55 bridge contract"
#       docs/wl_chassis_interfaces.md §"Phase 5A CA55 static TF completion"

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        # ── cmd_bridge_node params ───────────────────────────────────
        DeclareLaunchArgument('publish_rate_hz',  default_value='50'),
        DeclareLaunchArgument('stale_timeout_ms', default_value='200'),
        DeclareLaunchArgument('cmd_vel_topic',    default_value='/cmd_vel'),
        DeclareLaunchArgument('cmd_body_topic',   default_value='/wl/in/cmd_body'),

        # ── odom_to_tf_node params ───────────────────────────────────
        DeclareLaunchArgument('odom_topic',         default_value='/odom'),
        DeclareLaunchArgument('odom_frame_id',      default_value='odom'),
        DeclareLaunchArgument('base_frame_id',      default_value='base_footprint'),
        DeclareLaunchArgument('project_to_planar',  default_value='true'),

        # ── Phase 5A params ──────────────────────────────────────────
        DeclareLaunchArgument(
            'use_ros_now_stamp', default_value='false',
            description=(
                'Restamp /tf broadcast with CA55 clock. '
                'Bring-up workaround only — does NOT fix /odom.header.stamp '
                'or /joint_states.header.stamp. Nav2 EKF and rosbag2 remain '
                'unsupported until CR8 clock sync (Phase 5B). '
                'Must be false in production once CR8 clock_settime RPC is working.'
            ),
        ),
        DeclareLaunchArgument(
            'enable_base_footprint_tf', default_value='false',
            description=(
                'Publish static base_footprint->base_link TF. '
                'Opt-in (default false) — set true for standing-pose bring-up only. '
                'Set false if URDF already contains a base_footprint->base_link fixed joint '
                'and robot_state_publisher is running (prevents duplicate TF).'
            ),
        ),
        DeclareLaunchArgument(
            'base_link_z_offset', default_value='0.3',
            description=(
                'Standing height offset (metres) for the static base_footprint->base_link TF. '
                'Default 0.3 m is an approximation for WL standing posture — '
                'chassis-specific, NOT a platform constant. '
                'Only used when enable_base_footprint_tf=true.'
            ),
        ),

        Node(
            package='rzv2h_chassis_bridge',
            executable='cmd_bridge_node',
            name='cmd_bridge_node',
            output='screen',
            parameters=[{
                'publish_rate_hz':  LaunchConfiguration('publish_rate_hz'),
                'stale_timeout_ms': LaunchConfiguration('stale_timeout_ms'),
                'cmd_vel_topic':    LaunchConfiguration('cmd_vel_topic'),
                'cmd_body_topic':   LaunchConfiguration('cmd_body_topic'),
            }],
        ),

        Node(
            package='rzv2h_chassis_bridge',
            executable='odom_to_tf_node',
            name='odom_to_tf_node',
            output='screen',
            # All five params in one dict — a second parameters=[{...}] entry would
            # overwrite the first on the param server, losing Phase 4 params.
            parameters=[{
                'odom_topic':        LaunchConfiguration('odom_topic'),
                'odom_frame_id':     LaunchConfiguration('odom_frame_id'),
                'base_frame_id':     LaunchConfiguration('base_frame_id'),
                'project_to_planar': LaunchConfiguration('project_to_planar'),
                'use_ros_now_stamp': LaunchConfiguration('use_ros_now_stamp'),
            }],
        ),

        # ── Phase 5A: static base_footprint->base_link TF (opt-in) ──
        # Verified syntax: ros2 run tf2_ros static_transform_publisher --help
        # (Jazzy named-flag form; --frame-id and --child-frame-id are required flags)
        #
        # Phase 5B requirement: when robot_state_publisher is activated with a URDF
        # that contains a base_footprint->base_link fixed joint, set
        # enable_base_footprint_tf=false to prevent tf2 duplicate-TF rejection.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_base_link',
            arguments=[
                '--x', '0', '--y', '0', '--z', LaunchConfiguration('base_link_z_offset'),
                '--qx', '0', '--qy', '0', '--qz', '0', '--qw', '1',
                '--frame-id', 'base_footprint',
                '--child-frame-id', 'base_link',
            ],
            condition=IfCondition(LaunchConfiguration('enable_base_footprint_tf')),
        ),
    ])
