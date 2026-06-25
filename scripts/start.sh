#!/bin/bash
# ==============================================================================
# Startup Script for Unitree Go2 ROS2 & Lichtblick
# ==============================================================================

# Detect script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

# Read ROBOT_IP, default to 192.168.123.161 if not provided as first parameter
ROBOT_IP="${1:-192.168.123.161}"

echo "========================================="
echo " Starting Unitree Go2 Driver & Lichtblick"
echo " Target Robot IP: $ROBOT_IP"
echo "========================================="

# Source ROS2 and workspace
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
else
    echo "ERROR: ROS2 Humble setup file not found at /opt/ros/humble/setup.bash"
    exit 1
fi

WORKSPACE_SETUP=""
if [ -f "$SCRIPT_DIR/ros2_ws/install/setup.bash" ]; then
    WORKSPACE_SETUP="$SCRIPT_DIR/ros2_ws/install/setup.bash"
elif [ -f "$SCRIPT_DIR/../ros2_ws/install/setup.bash" ]; then
    WORKSPACE_SETUP="$SCRIPT_DIR/../ros2_ws/install/setup.bash"
fi

if [ -n "$WORKSPACE_SETUP" ]; then
    source "$WORKSPACE_SETUP"
else
    echo "ERROR: Workspace setup file setup.bash not found relative to script."
    exit 1
fi

# Configure connection variables
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROBOT_IP="$ROBOT_IP"
export CONN_TYPE="cyclonedds"

# Load CycloneDDS configuration if template file exists
DDS_CONFIG=""
if [ -f "$SCRIPT_DIR/dds_config_workstation.xml" ]; then
    DDS_CONFIG="$SCRIPT_DIR/dds_config_workstation.xml"
elif [ -f "$SCRIPT_DIR/../dds_config_workstation.xml" ]; then
    DDS_CONFIG="$SCRIPT_DIR/../dds_config_workstation.xml"
fi

if [ -n "$DDS_CONFIG" ]; then
    export CYCLONEDDS_URI="file://$DDS_CONFIG"
    echo "Using CycloneDDS Configuration: $CYCLONEDDS_URI"
fi

# Launch Go2 robot driver and bridge in background
echo "Starting driver nodes & Foxglove WebSocket Bridge..."
ros2 launch go2_robot_sdk robot.launch.py rviz2:=false > /tmp/go2_driver_start.log 2>&1 &
DRIVER_PID=$!

echo "Driver running in background with PID: $DRIVER_PID"
echo "Logs are written to: /tmp/go2_driver_start.log"
sleep 3

# Start Lichtblick GUI in background
echo "Starting Lichtblick GUI..."
if [ -x "/opt/Lichtblick/lichtblick" ]; then
    /opt/Lichtblick/lichtblick &
    LICHTBLICK_PID=$!
else
    echo "WARNING: Lichtblick executable not found at /opt/Lichtblick/lichtblick"
fi

echo "-----------------------------------------"
echo " System is active!"
echo " Press [ENTER] to stop the driver and exit..."
echo "-----------------------------------------"
read -r

echo "Cleaning up processes..."
kill "$DRIVER_PID" 2>/dev/null || true
echo "Driver stopped. Goodbye!"
