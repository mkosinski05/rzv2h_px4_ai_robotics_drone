#!/bin/bash
# =============================================================================
# RViz2 Environment Setup Script for Wheel-Legged Robot
# For Ubuntu 24.04 (Noble Numbat) with ROS 2 Jazzy
# =============================================================================

set -e

echo "=== RViz2 Environment Setup for Wheel-Legged Robot ==="
echo ""

# Check Ubuntu version
if ! grep -q "24.04" /etc/os-release; then
    echo "⚠️  This script is designed for Ubuntu 24.04. You are running a different version."
    read -p "Continue anyway? (y/n): " confirm
    if [ "$confirm" != "y" ]; then
        exit 1
    fi
fi

# 1. Install ROS 2 Jazzy (if not already installed)
echo ""
echo "📦 Step 1: Checking and installing ROS 2 Jazzy..."
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
    echo "ROS 2 Jazzy is not installed. Installing now..."
    
    # Add ROS 2 repository
    sudo apt update || echo "⚠️  apt update had some errors (e.g. broken PPAs). Proceeding..."
    sudo apt install -y software-properties-common curl
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    
    sudo apt update || echo "⚠️  apt update had some errors. Proceeding..."
    sudo apt install -y ros-jazzy-ros-base
    
    echo "✅ ROS 2 Jazzy has been installed!"
else
    echo "✅ ROS 2 Jazzy is already installed."
fi

# 2. Install required ROS 2 packages for RViz
echo ""
echo "📦 Step 2: Installing RViz2 and dependencies..."
sudo apt update || echo "⚠️  apt update had some errors. Proceeding..."
sudo apt install -y \
    ros-jazzy-rviz2 \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-xacro \
    ros-jazzy-ros2run \
    ros-jazzy-ros2launch

echo "✅ RViz2 packages have been installed!"

# 3. Add ROS 2 source to .bashrc (if not already present)
echo ""
echo "📦 Step 3: Configuring shell environment..."
if ! grep -q "source /opt/ros/jazzy/setup.bash" ~/.bashrc; then
    echo "" >> ~/.bashrc
    echo "# ROS 2 Jazzy" >> ~/.bashrc
    echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
    echo "✅ Added ROS 2 source to ~/.bashrc"
else
    echo "✅ ROS 2 is already sourced in ~/.bashrc"
fi

# 4. Source immediately
source /opt/ros/jazzy/setup.bash

# 5. Verify installation
echo ""
echo "🔍 Step 4: Verifying installation..."
echo "ROS 2 distro: $ROS_DISTRO"
ros2 --help > /dev/null && echo "✅ ros2 CLI is working"
rviz2 --help > /dev/null 2>&1 && echo "✅ rviz2 is working"

echo ""
echo "========================================"
echo "✅ INSTALLATION COMPLETE!"
echo "========================================"
echo ""
echo "Usage instructions:"
echo "  1. Open a new terminal (or run: source ~/.bashrc)"
echo "  2. Navigate to the simulation directory:"
echo "     cd /path/to/wheel_legged_robot/simulation"
echo "  3. Run RViz display:"
echo "     ./run_rviz_display.sh"
echo ""
echo "Good luck! 🦾"
