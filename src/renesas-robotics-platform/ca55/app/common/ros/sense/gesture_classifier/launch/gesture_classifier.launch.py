"""
gesture_classifier.launch.py

Launch the gesture_classifier C++ node.

Usage:
  ros2 launch gesture_classifier gesture_classifier.launch.py
  ros2 launch gesture_classifier gesture_classifier.launch.py \\
       config_file:=/path/to/my.yaml all_gestures_off:=true

Mock pose publisher: removed in Phase 1b (the Python helper depended on
the Python package source that was replaced by the C++ port). For bench
testing without a real pose source, run the standalone helper:
`ros2 run rzv2h_bringup_drone mock_gesture_publisher.py`.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('gesture_classifier'),
            'config',
            'gesture_classifier.yaml',
        ]),
        description='Parameter YAML for gesture_classifier.',
    )
    all_off_arg = DeclareLaunchArgument(
        'all_gestures_off', default_value='false',
        description='Override: publish only GESTURE_NONE (safe bench mode).',
    )
    # Compatibility no-ops. rzv2h_bringup_drone forwards these to us; the C++
    # port dropped the Python mock_pose_publisher, but accepting the args
    # keeps the bringup composition working without edits.
    mock_arg = DeclareLaunchArgument(
        'mock', default_value='false',
        description='(Deprecated, no-op in C++ port) Used to start mock_pose_publisher.',
    )
    gesture_arg = DeclareLaunchArgument(
        'gesture', default_value='HOVER',
        description='(Deprecated, no-op in C++ port) Mock pose gesture name.',
    )
    pose_source_arg = DeclareLaunchArgument(
        'pose_source', default_value='udp',
        description='Pose input path: "udp" (legacy bridge) or "shm" (direct SHM from agent).',
    )

    classifier = Node(
        package='gesture_classifier',
        executable='classifier_node',
        name='gesture_classifier',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {'all_gestures_off': LaunchConfiguration('all_gestures_off')},
            {'pose_source': LaunchConfiguration('pose_source')},
        ],
    )

    return LaunchDescription([
        config_arg, all_off_arg, mock_arg, gesture_arg, pose_source_arg,
        classifier,
    ])
