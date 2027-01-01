"""
demo_person_centering.launch.py

End-to-end launch for the autonomous person-centering demo:
  active_track stack (detector + tracker + selector with policy=largest_bbox)
  + px4_follower (PX4 OFFBOARD loop, vz=0 altitude hold, yaw + vx tracking)

The demo defaults to **indoor_test_mode=false / require_xy_valid=false**
so the follower commands real forward velocity (vx) — which is the whole
point of the demo. Set indoor_test_mode:=true on the bench when you only
want the agent + perception pipeline running without any vx setpoint.

We launch px4_follower **directly here** (not via active_track wrapper's
`enable_follower:=true` include) so we can override the YAML's
indoor_test_mode / require_xy_valid via Node.parameters.

Pre-requisites on the board:
  - CustomXRCEAgent must already be running so /active_track/detections is fed.
    `systemctl restart active-track` if it's not currently feeding.

Usage:
  # Real demo (yaw + vx, no GPS lock required):
  ros2 launch rzv2h_bringup_drone demo_person_centering.launch.py

  # Bench / no real flight — yaw-only, vx clamped to NaN:
  ros2 launch rzv2h_bringup_drone demo_person_centering.launch.py indoor_test_mode:=true

  # Outdoor (require GPS fix before publishing setpoints):
  ros2 launch rzv2h_bringup_drone demo_person_centering.launch.py require_xy_valid:=true
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'target_class', default_value='0',
            description='COCO class to follow (0 = person).'),
        DeclareLaunchArgument(
            'policy', default_value='largest_bbox',
            description='Selector policy. "largest_bbox" picks the closest '
                        'person — recommended for this demo.'),
        DeclareLaunchArgument(
            'indoor_test_mode', default_value='false',
            description='When true, follower yaws + holds altitude but does '
                        'NOT command forward velocity (no GPS required). '
                        'Default false so the demo actually flies forward.'),
        DeclareLaunchArgument(
            'require_xy_valid', default_value='false',
            description='Require GPS xy_valid + v_xy_valid before publishing '
                        'setpoints (true for outdoor flight).'),

        # active_track stack only — DO NOT enable_follower here, we launch
        # px4_follower directly below so we can override its parameters.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('rzv2h_bringup_drone'),
                'launch',
                'active_track.launch.py',
            ])),
            launch_arguments={
                'target_class': LaunchConfiguration('target_class'),
                'policy': LaunchConfiguration('policy'),
                'enable_follower': 'false',
            }.items(),
        ),

        # px4_follower with explicit overrides for the two flags that
        # otherwise default to the (safer) bench values in YAML.
        Node(
            package='px4_follower',
            executable='px4_follower_node',
            name='px4_follower',
            output='screen',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('px4_follower'),
                    'config',
                    'px4_follower.yaml',
                ]),
                {
                    'indoor_test_mode': LaunchConfiguration('indoor_test_mode'),
                    'require_xy_valid': LaunchConfiguration('require_xy_valid'),
                },
            ],
        ),
    ])
