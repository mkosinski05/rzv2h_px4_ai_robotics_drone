"""
gesture.launch.py

Full gesture control bringup.  Composes gesture_controller + (Phase G2)
gesture_classifier + (Phase P5) gesture_bridge nodes.

Phase G1 (controller only):
  ros2 launch rzv2h_bringup_drone gesture.launch.py

Phase G2 (controller + classifier, real pose source from bridge):
  ros2 launch rzv2h_bringup_drone gesture.launch.py classifier:=true bridge:=true

Phase G1 bench (controller + mock GestureObservation publisher, no classifier):
  ros2 launch rzv2h_bringup_drone gesture.launch.py mock_gesture:=true

Bench e2e against the C++ classifier (publishes synthetic
PoseKeypointsArray, asserts gesture emission):
  ros2 run rzv2h_bringup_drone e2e_smoke_test.py --verbose

Enable controller after launch (must be in OFFBOARD + armed, or dry_run=true):
  ros2 service call /gesture_controller/set_mode drone_gesture_msgs/srv/SetGestureMode \\
    "{enable: true, max_vx_mps: 1.0, max_vy_mps: 1.0, max_vz_mps: 0.5, \\
      max_yaw_rate_rps: 0.5, dry_run: true}"

CLI helpers:
  ros2 run rzv2h_bringup_drone send_gesture.py LOCK_ME --track-id 7 --hold 30

Deprecated args (no-ops, kept only for backward compatibility with
existing bench scripts):
  mock:=true             — the Python mock_pose_publisher was removed in
                           Phase 1b along with the rest of the
                           gesture_classifier Python package; no node is
                           started even when this is true.
  gesture:=<NAME>        — was the gesture the mock publisher would emit;
                           no longer has any effect.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([

        # ── Arguments ──────────────────────────────────────────────────────
        DeclareLaunchArgument(
            'classifier', default_value='false',
            description='(Phase G2) Launch gesture_classifier node.'),

        DeclareLaunchArgument(
            'bridge', default_value='false',
            description='(Phase P5) Launch gesture_bridge nodes '
                        '(pose_bridge + hand_bridge, requires classifier:=true).'),

        DeclareLaunchArgument(
            'mock', default_value='false',
            description='(Deprecated, no-op) Was used to start the Python '
                        'mock_pose_publisher; that node was removed in Phase 1b.'),

        DeclareLaunchArgument(
            'gesture', default_value='HOVER',
            description='(Deprecated, no-op) Was the gesture the mock publisher '
                        'would emit.'),

        DeclareLaunchArgument(
            'mock_gesture', default_value='false',
            description='(Phase G1) Launch mock GESTURE publisher '
                        '(direct GestureObservation, no classifier needed).'),

        DeclareLaunchArgument(
            'pose_source', default_value='udp',
            description='Pose input: "udp" (bridge nodes) or "shm" (direct SHM from agent).'),

        # ── gesture_controller ─────────────────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('gesture_controller'),
                'launch',
                'gesture_controller.launch.py',
            ])),
        ),

        # ── gesture_classifier (Phase G2) ──────────────────────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('gesture_classifier'),
                'launch',
                'gesture_classifier.launch.py',
            ])),
            launch_arguments={
                'mock':        LaunchConfiguration('mock'),
                'gesture':     LaunchConfiguration('gesture'),
                'pose_source': LaunchConfiguration('pose_source'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('classifier')),
        ),

        # ── gesture_bridge: pose_bridge + hand_bridge (Phase P5) ──────────
        Node(
            package='gesture_bridge',
            executable='pose_bridge_node',
            name='pose_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('bridge')),
        ),
        Node(
            package='gesture_bridge',
            executable='hand_bridge_node',
            name='hand_bridge',
            output='screen',
            condition=IfCondition(LaunchConfiguration('bridge')),
        ),

        # ── mock_gesture_publisher (Phase G1 bench only) ───────────────────
        Node(
            package='rzv2h_bringup_drone',
            executable='mock_gesture_publisher.py',
            name='mock_gesture_publisher',
            output='screen',
            condition=IfCondition(LaunchConfiguration('mock_gesture')),
        ),
    ])
