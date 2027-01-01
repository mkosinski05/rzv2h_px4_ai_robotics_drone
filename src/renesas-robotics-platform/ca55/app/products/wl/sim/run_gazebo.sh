#!/bin/bash
# Quick script to run Gazebo simulation
# Run this after setup_gazebo.sh has been executed

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

# Source ROS2 environment
source /opt/ros/jazzy/setup.bash

# Source workspace
if [ -f "$PROJECT_DIR/ros2_ws/install/setup.bash" ]; then
    source "$PROJECT_DIR/ros2_ws/install/setup.bash"
else
    echo "[ERROR] Workspace not built. Please run setup_gazebo.sh first."
    exit 1
fi

# Set resource path for Gazebo to find meshes
export GZ_SIM_RESOURCE_PATH="$SCRIPT_DIR:$GZ_SIM_RESOURCE_PATH"

# Set plugin path for Gazebo to find ros2_control plugin or HIL plugin
export GZ_SIM_SYSTEM_PLUGIN_PATH="$SCRIPT_DIR/gazebo_plugin/build:/opt/ros/jazzy/lib:$GZ_SIM_SYSTEM_PLUGIN_PATH"

echo "=========================================="
echo " Starting Gazebo Simulation"
echo "=========================================="
echo ""
echo "Robot will spawn at z=0.5m and fall due to gravity."
echo "Use controllers to maintain posture."
echo ""
echo "Available commands (in another terminal):"
echo "  # List controllers"
echo "  ros2 control list_controllers"
echo ""
echo "  # Check joint states"
echo "  ros2 topic echo /joint_states"
echo ""
echo "=========================================="
echo ""

# Launch Gazebo
ros2 launch wheel_legged_urdf_pkg gazebo.launch.py
