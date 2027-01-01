"""
hand_attitude.launch.py — Phase 1 (props-off) hand-gesture attitude-mirror controller.

Starts hand_attitude_controller_node ALONE with config/phase1.yaml. The node mirrors hand
roll into a PX4 OFFBOARD attitude setpoint once the pilot has armed + selected OFFBOARD on
the RC; it does not arm or switch mode itself.

PRECONDITIONS (operator, before launch — plan D10 / Verification):
  1. Run the preflight param gate so the node can be admitted out of PREFLIGHT_FAILED:
       ros2 run hand_attitude_controller preflight_hand_attitude.py \\
         --url udp:0.0.0.0:14550 --out /run/hand_attitude/preflight_result.json \\
         --rc-mode offboard_implicit
     (If run on the GCS, scp the result-file to the CA55 path BEFORE launching.)
  2. Launch STANDALONE: no other node may publish /fmu/in/offboard_control_mode or
     /fmu/in/*setpoint (px4_follower / gesture_controller). The node's runtime graph guard
     latches HARD_FAIL + explicit-disarm if it sees a foreign publisher anyway.
  3. The graph guard ignores foreign publishers during graph_guard.settle_ms (~2 s) after
     launch. Do NOT arm / select OFFBOARD until that settle window has elapsed and the node
     logs a steady state, so a stray controller cannot slip in before the guard is live.
  4. With rc_mode=offboard_implicit the OFFBOARD switch IS the enable. Start the sequence with
     NO valid hand in frame (or hand lowered) BEFORE selecting OFFBOARD — otherwise an open-palm
     upright-stable hand can satisfy the engage debounce immediately and ramp thrust on entry.

Usage:
  ros2 launch rzv2h_bringup_drone hand_attitude.launch.py
  ros2 launch rzv2h_bringup_drone hand_attitude.launch.py rc_mode:=aux1
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('hand_attitude_controller'),
        'config',
        'phase1.yaml',
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'rc_mode', default_value='offboard_implicit',
            description='RC enable gate: "aux1" (RC_MAP_AUX1=9) or "offboard_implicit".'),
        DeclareLaunchArgument(
            'result_file', default_value='/run/hand_attitude/preflight_result.json',
            description='CA55-local preflight result-file the node admits at startup.'),

        Node(
            package='hand_attitude_controller',
            executable='hand_attitude_controller_node',
            name='hand_attitude_controller',
            output='screen',
            parameters=[
                config,
                {
                    'rc_gate.mode': LaunchConfiguration('rc_mode'),
                    'preflight.result_file': LaunchConfiguration('result_file'),
                },
            ],
        ),
    ])
