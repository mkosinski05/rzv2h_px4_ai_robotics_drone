#!/bin/bash
# Setup script for Gazebo Simulation
# This script installs dependencies and sets up the package

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
PKG_DIR="$SCRIPT_DIR/wheel_legged_urdf_pkg"

echo "=========================================="
echo " Wheel-Legged Robot Gazebo Setup Script"
echo "=========================================="
echo ""

# Source ROS2
if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
    echo "[OK] Sourced ROS 2 Jazzy"
else
    echo "[ERROR] ROS 2 Jazzy not found. Please install it first."
    exit 1
fi

# Fix permissions if needed
if [ "$(stat -c '%U' $PKG_DIR/launch 2>/dev/null)" = "root" ]; then
    echo "[INFO] Fixing permissions for launch directory..."
    sudo chown -R $(whoami):$(whoami) "$PKG_DIR/launch"
    echo "[OK] Fixed permissions"
fi

# Copy gazebo.launch.py if it exists in /tmp (from previous creation)
if [ -f /tmp/gazebo.launch.py ]; then
    cp /tmp/gazebo.launch.py "$PKG_DIR/launch/gazebo.launch.py"
    echo "[OK] Copied gazebo.launch.py to package"
fi

# Install dependencies
echo ""
echo "[INFO] Installing ROS 2 dependencies..."
sudo apt update
sudo apt install -y \
    ros-jazzy-ros-gz \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-controller-manager \
    ros-jazzy-joint-state-broadcaster \
    ros-jazzy-joint-trajectory-controller \
    ros-jazzy-velocity-controllers \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-xacro

echo "[OK] Dependencies installed"

# Build the workspace
echo ""
echo "[INFO] Building workspace..."

# Check if ros2_ws exists
if [ -d "$PROJECT_DIR/ros2_ws" ]; then
    cd "$PROJECT_DIR/ros2_ws"
    
    # Create src directory if not exists
    mkdir -p src
    
    # Create symbolic link to package if not exists
    if [ ! -L "src/wheel_legged_urdf_pkg" ] && [ ! -d "src/wheel_legged_urdf_pkg" ]; then
        ln -sf "$PKG_DIR" src/wheel_legged_urdf_pkg
        echo "[OK] Created symlink to package"
    fi
    
    # Build
    colcon build --packages-select wheel_legged_urdf_pkg --symlink-install
    
    echo "[OK] Package built successfully"
    echo ""
    echo "=========================================="
    echo " Setup Complete!"
    echo "=========================================="
    echo ""
    echo "To run Gazebo simulation:"
    echo "  1. Source the workspace:"
    echo "     source $PROJECT_DIR/ros2_ws/install/setup.bash"
    echo ""
    echo "  2. Launch Gazebo:"
    echo "     ros2 launch wheel_legged_urdf_pkg gazebo.launch.py"
    echo ""
    echo "  Or use the quick script:"
    echo "     ./simulation/run_gazebo.sh"
    echo ""
else
    echo "[ERROR] ros2_ws directory not found at $PROJECT_DIR/ros2_ws"
    echo "[INFO] Please create it and try again"
    exit 1
fi
