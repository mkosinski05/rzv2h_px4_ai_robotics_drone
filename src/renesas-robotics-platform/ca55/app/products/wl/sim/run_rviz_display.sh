#!/bin/bash
# =============================================================================
# RViz Display for Wheel-Legged Robot
# 
# This script visualizes the robot URDF in RViz2.
# - With GUI sliders (default): Control joints manually with sliders
# - HIL mode (use_gui:=false): Receive joint states from /joint_states topic
#
# Usage:
#   ./run_rviz_display.sh                 # Default: with GUI sliders
#   ./run_rviz_display.sh use_gui:=false  # HIL mode: wait for /joint_states
#   ./run_rviz_display.sh use_gui:=false board:=192.168.1.140
# =============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=== Wheel-Legged Robot RViz Display ==="
echo ""

# Source ROS2
source /opt/ros/jazzy/setup.bash

# Path to URDF file
URDF_SRC="$SCRIPT_DIR/wheel_legged_urdf_pkg/urdf/wheel_legged_urdf_pkg.urdf"
MESHES_DIR="$SCRIPT_DIR/wheel_legged_urdf_pkg/meshes"

# Check if URDF exists
if [ ! -f "$URDF_SRC" ]; then
    echo "❌ Error: URDF file not found: $URDF_SRC"
    exit 1
fi

# Create temp URDF with absolute mesh paths (fixes package:// resolution issue)
URDF_TMP="/tmp/wheel_legged_rviz.urdf"

echo "📝 Creating URDF with absolute mesh paths..."
sed "s|package://wheel_legged_urdf_pkg/meshes/|file://$MESHES_DIR/|g" "$URDF_SRC" > "$URDF_TMP"
echo "✅ URDF: $URDF_TMP"

# Parse arguments
USE_GUI="False"
BRIDGE_BOARD_IP="${RDK_IP:-${BOARD_IP:-192.168.1.140}}"
for arg in "$@"; do
    case $arg in
        use_gui:=false)
            USE_GUI="False"
            ;;
        use_gui:=true)
            USE_GUI="True"
            ;;
        board:=*)
            BRIDGE_BOARD_IP="${arg#board:=}"
            ;;
    esac
done

# Set Fixed Frame based on mode
if [ "$USE_GUI" = "True" ]; then
    FIXED_FRAME="base_link"  # GUI mode: robot-centric view
else
    FIXED_FRAME="map"  # HIL mode: world-centric view for trajectory
fi

# Create ROS2 launch file dynamically
LAUNCH_FILE="/tmp/rviz_display_launch.py"
cat > "$LAUNCH_FILE" << LAUNCH_EOF
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command

def generate_launch_description():
    robot_description = ParameterValue(
        Command(['xacro ', '$URDF_TMP']),
        value_type=str
    )

    nodes = [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'publish_frequency': 100.0}]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', '/tmp/wheel_legged_rviz.rviz']
        )
    ]
    
    # Add joint_state_publisher_gui if use_gui is True
    if $USE_GUI:
        nodes.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ))
    
    return LaunchDescription(nodes)
LAUNCH_EOF

# Create RViz config
RVIZ_CONFIG="/tmp/wheel_legged_rviz.rviz"
cat > "$RVIZ_CONFIG" << EOF
Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Displays:
    - Alpha: 0.5
      Cell Size: 2
      Class: rviz_default_plugins/Grid
      Color: 160; 160; 164
      Enabled: true
      Name: Grid
    - Alpha: 1
      Class: rviz_default_plugins/RobotModel
      Description Topic:
        Value: /robot_description
      Enabled: true
      Name: RobotModel
      Visual Enabled: true
    - Class: rviz_default_plugins/TF
      Enabled: false
      Name: TF
      Show Names: false
      Show Axes: true
  Global Options:
    Background Color: 48; 48; 48
    Fixed Frame: $FIXED_FRAME
    Frame Rate: 60
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 1.0
      Focal Point:
        X: 0
        Y: 0
        Z: 0.1
      Name: Current View
      Near Clip Distance: 0.01
      Pitch: 0.4
      Target Frame: base_link
      Yaw: 0.785
EOF

echo ""
if [ "$USE_GUI" = "True" ]; then
    echo "🎮 Mode: GUI Sliders (use sliders to move joints)"
else
    echo "📡 Mode: HIL (waiting for /joint_states topic)"
    echo "🌐 Board IP for registration: $BRIDGE_BOARD_IP"
fi
echo ""
echo "Press Ctrl+C to exit."
echo ""

# Run using ros2 launch
if [ "$USE_GUI" = "True" ]; then
    ros2 launch "$LAUNCH_FILE"
else
    echo "🚀 Starting HIL Joint State Bridge..."
    # Run bridge in background
    python3 "$SCRIPT_DIR/hil_joint_state_bridge.py" --board "$BRIDGE_BOARD_IP" &
    BRIDGE_PID=$!
    
    # Run ROS2 launch (RViz + RSP)
    ros2 launch "$LAUNCH_FILE"
    
    # Cleanup bridge when launch exits
    kill $BRIDGE_PID 2>/dev/null || true
fi

# Cleanup
rm -f "$URDF_TMP" "$RVIZ_CONFIG" "$LAUNCH_FILE"
