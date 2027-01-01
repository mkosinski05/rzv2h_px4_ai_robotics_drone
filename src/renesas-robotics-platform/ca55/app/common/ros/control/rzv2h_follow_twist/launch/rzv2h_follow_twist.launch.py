from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('rzv2h_follow_twist')
    config = os.path.join(pkg, 'config', 'rzv2h_follow_twist.yaml')

    return LaunchDescription([
        Node(
            package='rzv2h_follow_twist',
            executable='rzv2h_follow_twist_node',
            name='rzv2h_follow_twist',
            output='screen',
            parameters=[config],
        ),
    ])
