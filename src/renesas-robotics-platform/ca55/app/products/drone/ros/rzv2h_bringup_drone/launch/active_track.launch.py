"""
active_track.launch.py

Launches the full ActiveTrack pipeline:
  - detector        (default: detection_bridge_node — receives detections over UDP from
                     CustomXRCEAgent, which owns V4L2+DRP-AI. Override detector_executable:=
                     detector_node for the standalone V4L2+DRP-AI node, which is built only
                     when active_track_detector is built with -DBUILD_DETECTOR_NODE=ON.)
  - tracker_node    (composed in a single process with selector)
  - selector_node
  - px4_follower    (optional, enable_follower:=true) — closes the loop to PX4

Usage:
  ros2 launch rzv2h_bringup_drone active_track.launch.py \
    [target_class:=0] [policy:=highest_confidence] [enable_follower:=false] \
    [detector_executable:=detection_bridge_node]

To change target class at runtime:
  ros2 service call /active_track/set_target rzv2h_perception_2d_msgs/srv/SetTrack2DSelection \
    "{mode: 0, class_id: 2, policy: 'nearest_center'}"   # follow cars
  ros2 service call /active_track/set_target rzv2h_perception_2d_msgs/srv/SetTrack2DSelection \
    "{mode: 0, class_id: 0, policy: 'highest_confidence'}" # follow person
  ros2 service call /active_track/set_target rzv2h_perception_2d_msgs/srv/SetTrack2DSelection \
    "{mode: 2}"                                            # stop following

To engage follower (drone must already be airborne in OFFBOARD mode):
  ros2 service call /px4_follower/set_follow_enable px4_follower/srv/SetFollowEnable \
    "{enable: true, desired_distance_m: 10.0, desired_height_m: 7.0}"
"""
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('rzv2h_bringup_drone')
    config = os.path.join(pkg, 'config', 'active_track.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('target_class', default_value='0',
                              description='COCO class to follow (0=person, 2=car, 15=cat)'),
        DeclareLaunchArgument('policy', default_value='highest_confidence',
                              description='highest_confidence | nearest_center | largest_bbox'),
        DeclareLaunchArgument('enable_follower', default_value='false',
                              description='If true, also launch px4_follower (PX4 OFFBOARD loop).'),
        DeclareLaunchArgument('enable_qgc_lock', default_value='true',
                              description='If true, launch qgc_track_bridge for QGC clickable LOCK.'),
        DeclareLaunchArgument('qgc_lock_port', default_value='14560',
                              description='UDP port the QGC track bridge binds (peer to QGC).'),
        DeclareLaunchArgument(
            'detector_executable', default_value='detection_bridge_node',
            description='detection_bridge_node (default; UDP detections from CustomXRCEAgent) | '
                        'detector_node (standalone V4L2+DRP-AI; only built with '
                        'active_track_detector -DBUILD_DETECTOR_NODE=ON).'),

        # Detector — default detection_bridge_node (the package's default build target; the
        # standalone detector_node owns DRP-AI and is built only with BUILD_DETECTOR_NODE=ON).
        Node(
            package='active_track_detector',
            executable=LaunchConfiguration('detector_executable'),
            name='active_track_detector',
            output='screen',
            parameters=[config],
            # Note: the standalone detector_node sets CPU affinity to Core 2 in main().
        ),

        # Tracker — lightweight, can share process with selector
        Node(
            package='active_track_tracker',
            executable='tracker_node',
            name='active_track_tracker',
            output='screen',
            parameters=[config],
        ),

        # Selector
        Node(
            package='active_track_selector',
            executable='selector_node',
            name='active_track_selector',
            output='screen',
            parameters=[
                config,
                {
                    'default_class_id': LaunchConfiguration('target_class'),
                    'default_policy':   LaunchConfiguration('policy'),
                }
            ],
        ),

        # Optional follower — disabled by default. The follower itself stays in IDLE
        # until /px4_follower/set_follow_enable is called.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('px4_follower'),
                'launch',
                'px4_follower.launch.py',
            ])),
            condition=IfCondition(LaunchConfiguration('enable_follower')),
        ),

        # QGC clickable LOCK bridge — advertises CA55 as a MAVLink camera
        # component (peer to QGC, NOT via PX4 SiK link). QGC: add a 2nd
        # MAVLink Comm Link "UDP" pointing to RDK IP, port=qgc_lock_port.
        Node(
            package='qgc_track_bridge',
            executable='qgc_track_bridge',
            name='qgc_track_bridge',
            output='screen',
            parameters=[{
                'bind_port':    LaunchConfiguration('qgc_lock_port'),
                'frame_width':  640,
                'frame_height': 480,
                'overlay_host': '127.0.0.1',
                'overlay_port': 50013,
            }],
            condition=IfCondition(LaunchConfiguration('enable_qgc_lock')),
        ),
    ])
