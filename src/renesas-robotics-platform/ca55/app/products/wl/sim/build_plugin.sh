#!/bin/bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PLUGIN_DIR="$SCRIPT_DIR/gazebo_plugin"
BUILD_DIR="$PLUGIN_DIR/build"

# Source ROS2 and Gazebo environment
if [ -f /opt/ros/jazzy/setup.bash ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "Warning: ROS2 Jazzy setup.bash not found!"
fi

echo "Building HIL Gazebo Plugin..."
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"
cmake ..
make -j4

echo "Build Complete. Plugin is at $BUILD_DIR/libhil_ignition_plugin.so"
