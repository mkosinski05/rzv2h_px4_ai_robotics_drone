#!/bin/bash
set -e

# Get the directory where this script is located
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
PROJECT_ROOT="$SCRIPT_DIR/.."
WS_DIR="$PROJECT_ROOT/ros2_ws"

echo "=========================================="
echo "🧹 Cleaning packages..."
echo "=========================================="

rm -rf "$WS_DIR/build/wl_sil_node" "$WS_DIR/install/wl_sil_node"
rm -rf "$WS_DIR/build/wheel_legged_urdf_pkg" "$WS_DIR/install/wheel_legged_urdf_pkg"

echo ""
echo "=========================================="
echo "🚀 Rebuilding packages..."
echo "=========================================="

cd "$WS_DIR"
source /opt/ros/jazzy/setup.bash
colcon build --packages-select wl_sil_node wheel_legged_urdf_pkg --symlink-install

echo ""
echo "✅ Build Success! Remember to source install/setup.bash"
echo "=========================================="
