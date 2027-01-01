#!/bin/bash
set -e

BOARD_IP="${BOARD_IP:-192.168.1.150}"

# Define color codes
GREEN='\033[0;32m'
NC='\033[0m'

if ! command -v colcon &> /dev/null; then
    echo "colcon not found. Installing build tools..."
    sudo apt update
    sudo apt install -y python3-colcon-common-extensions
fi

if ! command -v rosdep &> /dev/null; then
    echo "rosdep not found. Installing..."
    sudo apt install -y python3-rosdep
fi

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    echo "Initializing rosdep..."
    sudo rosdep init
fi

echo -e "${GREEN}2. Sourcing ROS 2 Jazzy...${NC}"
source /opt/ros/jazzy/setup.bash

echo -e "${GREEN}3. Preparing Workspace...${NC}"

# Navigate to workspace root
mkdir -p ../ros2_ws
cd ../ros2_ws

# Clean up old source symlinks if they exist
rm -rf src

# Clean up build artifacts to prevent caching issues (crucial when changing paths)
rm -rf build install log

echo -e "${GREEN}4. Building workspace...${NC}"
# Use --base-paths to build packages directly from simulation directory causing no duplication
colcon build --base-paths ../simulation/wheeled_legged_pkg ../simulation/wheel_legged_urdf_pkg --symlink-install

echo -e "${GREEN}5. Source new workspace...${NC}"
source install/setup.bash

echo -e "${GREEN}Build Complete!${NC}"
echo
echo -e "${GREEN}Network Configuration:${NC}"
echo "To communicate with RDK at ${BOARD_IP}, ensure PC and RDK are on the same subnet (e.g. 192.168.1.x or 192.168.0.x)."
echo "Checking connectivity..."
if ping -c 1 "${BOARD_IP}" &> /dev/null; then
    echo -e "${GREEN}Success: ${BOARD_IP} is reachable.${NC}"
else
    echo "Warning: Cannot ping ${BOARD_IP}. Check subnet/profile (or LAN/WiFi path)."
fi

echo
echo "To run the base node (connects to local serial):"
echo "  ros2 run wheeled_legged_pkg wl_base_node"
echo
echo "To run RViz visualization:"
echo "  ros2 launch wheel_legged_urdf_pkg display.launch.py"
