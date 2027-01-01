#!/bin/bash
set -e

echo "=== HIL Setup Script ==="

# 1. Add OSRF Repository (for libgz-sim8-dev)
echo "[INFO] Adding OSRF Repository..."
sudo apt-get update
sudo apt-get install -y lsb-release gnupg curl wget

if [ ! -f /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg ]; then
    sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
fi

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

sudo apt-get update

# 2. Install Development Libraries
echo "[INFO] Installing Gazebo Dev Libraries..."
sudo apt-get install -y libgz-sim8-dev

# 3. Configure IP Alias
echo "[INFO] Configuring IP Alias 192.168.1.100 on wlp5s0..."
# Check if already exists
if ip addr show wlp5s0 | grep -q "192.168.1.100"; then
    echo "[INFO] IP 192.168.1.100 already exists."
else
    sudo ip addr add 192.168.1.100/24 dev wlp5s0
    echo "[OK] IP added."
fi

echo ""
echo "=== Setup Complete! ==="
echo "You can now run: ./simulation/build_plugin.sh"
