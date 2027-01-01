
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    
    # Declare arguments
    model_path = LaunchConfiguration('model')
    rviz_config_path = LaunchConfiguration('rviz_config')

    # Parse URDF using xacro
    robot_description_content = Command(['xacro ', model_path])

    # Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': ParameterValue(robot_description_content, value_type=str)}]
    )

    # Joint State Publisher GUI
    use_gui = LaunchConfiguration('use_gui')

    from launch.conditions import IfCondition
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        condition=IfCondition(use_gui)
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path]
    )

    # Get package share directory
    pkg_share = FindPackageShare(package='wheel_legged_urdf_pkg')
    default_model_path = PathJoinSubstitution([pkg_share, 'urdf', 'wheel_legged_urdf_pkg.urdf'])
    default_rviz_config_path = PathJoinSubstitution([pkg_share, 'rviz', 'wheel_legged_display.rviz'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'model',
            default_value=default_model_path,
            description='Absolute path to URDF file'
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz_config_path,
            description='Absolute path to RViz config file'
        ),
        DeclareLaunchArgument(
            'use_gui',
            default_value='true',
            description='Whether to use joint_state_publisher_gui'
        ),
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])
