#!/bin/bash
# ==============================================================================
# Installation Script for Unitree Go2 ROS2 & Lichtblick
# Suitable for a fresh Ubuntu 22.04 LTS (Jammy Jellyfish) system.
# ==============================================================================

set -e

# Detect script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

echo "========================================="
echo " Starting Automated Installation Script "
echo "========================================="

# 1. Verify OS compatibility
OS_VER=$(lsb_release -rs)
if [ "$OS_VER" != "22.04" ]; then
    echo "WARNING: This script is configured for Ubuntu 22.04. Detected version: $OS_VER."
    echo "Press Ctrl+C to abort, or Enter to continue..."
    read
fi

# 2. Configure system locale
echo "Configuring system locale..."
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 3. Setup ROS2 Humble repositories
echo "Adding ROS2 Humble repositories..."
sudo apt install -y software-properties-common
sudo add-apt-repository -y universe
sudo apt update && sudo apt install -y curl
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 4. Install ROS2 Humble and driver packages
echo "Installing ROS2 Humble and required system dependencies..."
sudo apt update
sudo apt install -y \
    ros-humble-desktop \
    ros-dev-tools \
    ros-humble-image-tools \
    ros-humble-vision-msgs \
    python3-pip \
    clang \
    portaudio19-dev \
    ros-humble-foxglove-bridge \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-pointcloud-to-laserscan \
    ros-humble-image-transport \
    ros-humble-compressed-image-transport \
    ros-humble-cv-bridge \
    ros-humble-rmw-cyclonedds-cpp

# 5. Download and Install Lichtblick
if ! dpkg -s lichtblick >/dev/null 2>&1; then
    echo "Downloading and installing Lichtblick..."
    wget -q --show-progress https://github.com/lichtblick-suite/lichtblick/releases/download/v1.25.1/lichtblick-1.25.1-linux-amd64.deb -O /tmp/lichtblick.deb
    sudo dpkg -i /tmp/lichtblick.deb || sudo apt-get install -f -y
    rm /tmp/lichtblick.deb
else
    echo "Lichtblick is already installed."
fi

# 6. Install Python dependencies
if [ -f "$SCRIPT_DIR/ros2_ws/src/requirements.txt" ]; then
    echo "Installing Python dependencies for SDK..."
    pip3 install -r "$SCRIPT_DIR/ros2_ws/src/requirements.txt"
fi

# 7. Build workspaces
echo "Building workspaces..."
source /opt/ros/humble/setup.bash

# Python Workspace
if [ -d "$SCRIPT_DIR/ros2_ws" ]; then
    cd "$SCRIPT_DIR/ros2_ws"
    colcon build --symlink-install
fi

# C++ Workspace
if [ -d "$SCRIPT_DIR/hugo_docu/go2_ws" ]; then
    cd "$SCRIPT_DIR/hugo_docu/go2_ws"
    colcon build
fi

echo "========================================="
echo " Installation completed successfully!     "
echo "========================================="
