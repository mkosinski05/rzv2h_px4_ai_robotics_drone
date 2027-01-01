from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('gesture_controller'),
            'config',
            'gesture_controller.yaml',
        ]),
        description='Path to gesture_controller parameter YAML.',
    )

    return LaunchDescription([
        config_arg,
        Node(
            package='gesture_controller',
            executable='gesture_controller_node',
            name='gesture_controller',
            output='screen',
            parameters=[LaunchConfiguration('config_file')],
        ),
    ])
