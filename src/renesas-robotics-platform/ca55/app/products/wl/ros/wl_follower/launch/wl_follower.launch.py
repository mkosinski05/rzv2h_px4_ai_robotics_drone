from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('wl_follower')
    config = os.path.join(pkg, 'config', 'wl_follower.yaml')

    return LaunchDescription([
        Node(
            package='wl_follower',
            executable='wl_follower_node',
            name='wl_follower',
            output='screen',
            parameters=[config],
        ),
    ])
