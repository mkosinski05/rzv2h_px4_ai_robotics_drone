"""Standalone launch for qgc_track_bridge.

Use this for bench bring-up after `rzv2h_bringup_drone` (active_track) is already running:
    ros2 launch qgc_track_bridge qgc_track_bridge.launch.py
Override e.g. the bind port:
    ros2 launch qgc_track_bridge qgc_track_bridge.launch.py bind_port:=14562
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bind_port    = LaunchConfiguration('bind_port',    default='14560')
    frame_width  = LaunchConfiguration('frame_width',  default='640')
    frame_height = LaunchConfiguration('frame_height', default='480')
    overlay_host = LaunchConfiguration('overlay_host', default='127.0.0.1')
    overlay_port = LaunchConfiguration('overlay_port', default='50013')
    video_uri    = LaunchConfiguration('video_uri',    default='rtp://0.0.0.0:5600')

    return LaunchDescription([
        DeclareLaunchArgument('bind_port',    default_value='14560'),
        DeclareLaunchArgument('frame_width',  default_value='640'),
        DeclareLaunchArgument('frame_height', default_value='480'),
        DeclareLaunchArgument('overlay_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('overlay_port', default_value='50013'),
        DeclareLaunchArgument('video_uri',    default_value='rtp://0.0.0.0:5600'),

        Node(
            package='qgc_track_bridge',
            executable='qgc_track_bridge',
            name='qgc_track_bridge',
            output='screen',
            parameters=[{
                'bind_port':    bind_port,
                'frame_width':  frame_width,
                'frame_height': frame_height,
                'overlay_host': overlay_host,
                'overlay_port': overlay_port,
                'video_uri':    video_uri,
            }],
        ),
        # Arm-gated recording trigger — subscribes to /fmu/out/vehicle_status
        # and pings the CustomXRCEAgent's UDP listener so the local MP4
        # recording branch tracks the arming_state transitions.
        Node(
            package='qgc_track_bridge',
            executable='rec_trigger',
            name='rec_trigger',
            output='screen',
        ),
    ])
