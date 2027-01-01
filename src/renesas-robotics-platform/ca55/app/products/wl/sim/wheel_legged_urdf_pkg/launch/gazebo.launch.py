#!/usr/bin/env python3
"""
Gazebo Launch File for Wheel-Legged Robot
Spawns the robot in Gazebo Harmonic with ros2_control
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    AppendEnvironmentVariable
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    Command,
    PathJoinSubstitution,
    FindExecutable
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Package share directory
    pkg_share = get_package_share_directory('wheel_legged_urdf_pkg')
    
    # Paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'wheel_legged_gazebo.urdf')
    controllers_file = os.path.join(pkg_share, 'config', 'ros2_controllers.yaml')
    
    # Read URDF
    with open(urdf_file, 'r') as f:
        robot_description_content = f.read()
    
    # Replace $(find ...) with actual path
    robot_description_content = robot_description_content.replace(
        '$(find wheel_legged_urdf_pkg)', pkg_share
    )
    
    robot_description = {'robot_description': robot_description_content}
    
    # Declare launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')
    
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    
    declare_world = DeclareLaunchArgument(
        'world',
        default_value='empty',
        description='World file to load in Gazebo'
    )
    
    # Append GZ_SIM_RESOURCE_PATH for meshes
    set_gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(pkg_share)
    )
    
    # Append GZ_SIM_SYSTEM_PLUGIN_PATH for ros2_control plugin
    set_gz_plugin_path = AppendEnvironmentVariable(
        name='GZ_SIM_SYSTEM_PLUGIN_PATH',
        value='/opt/ros/jazzy/lib'
    )
    
    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time}]
    )
    
    # Start Gazebo Harmonic with custom world (includes sensors plugin)
    world_file = os.path.join(pkg_share, 'worlds', 'robot_world.sdf')
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-v', '4', '-r', world_file],
        output='screen'
    )
    
    # Spawn robot in Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'wheel_legged_robot',
            '-topic', '/robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.5',  # Spawn slightly above ground
        ],
        output='screen'
    )
    
    # Spawn Controller Manager & Broadcasters (DISABLED FOR HIL UDP MODE)
    # Since we use HilIgnitionPlugin instead of ros2_control, these nodes will fail to connect.
    # We comment them out to clean up the logs.
    
    # Controller Manager Node (using ros2_control_node)
    # controller_manager_node = Node(
    #     package='controller_manager',
    #     executable='ros2_control_node',
    #     parameters=[robot_description, controllers_file, {'use_sim_time': use_sim_time}],
    #     output='screen',
    # )
    
    # Spawn Joint State Broadcaster
    # spawn_joint_state_broadcaster = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
    #          'joint_state_broadcaster'],
    #     output='screen'
    # )
    
    # Spawn Leg Position Controller
    # spawn_leg_controller = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
    #          'leg_joint_position_controller'],
    #     output='screen'
    # )
    
    # Spawn Wheel Velocity Controller
    # spawn_wheel_controller = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
    #          'wheel_velocity_controller'],
    #     output='screen'
    # )
    
    # Spawn IMU Broadcaster
    # spawn_imu_broadcaster = ExecuteProcess(
    #     cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
    #          'imu_sensor_broadcaster'],
    #     output='screen'
    # )
    
    # Bridge for clock (Gazebo -> ROS2)
    gz_ros_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
            # IMU bridged via imu_sensor_broadcaster instead
        ],
        output='screen'
    )
    
    
    # Chain controller spawners after joint_state_broadcaster
    # delay_leg_controller = RegisterEventHandler(
    #     event_handler=OnProcessExit(
    #         target_action=spawn_joint_state_broadcaster,
    #         on_exit=[spawn_leg_controller],
    #     )
    # )
    
    # delay_wheel_controller = RegisterEventHandler(
    #     event_handler=OnProcessExit(
    #         target_action=spawn_leg_controller,
    #         on_exit=[spawn_wheel_controller],
    #     )
    # )
    
    # delay_imu_broadcaster = RegisterEventHandler(
    #     event_handler=OnProcessExit(
    #         target_action=spawn_joint_state_broadcaster,
    #         on_exit=[spawn_imu_broadcaster],
    #     )
    # )
    
    
    return LaunchDescription([
        declare_use_sim_time,
        declare_world,
        set_gz_resource_path,
        set_gz_plugin_path,
        robot_state_publisher_node,
        gazebo,
        spawn_robot,
        gz_ros_bridge,
        # spawn_joint_state_broadcaster,
        # delay_leg_controller,
        # delay_wheel_controller,
        # delay_imu_broadcaster,
    ])
