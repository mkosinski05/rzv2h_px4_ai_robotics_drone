from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('px4_follower'),
            'config',
            'px4_follower.yaml',
        ]),
        description='Path to px4_follower parameter YAML.',
    )

    return LaunchDescription([
        config_file_arg,
        Node(
            package='px4_follower',
            executable='px4_follower_node',
            name='px4_follower',
            output='screen',
            parameters=[LaunchConfiguration('config_file')],
        ),
    ])
