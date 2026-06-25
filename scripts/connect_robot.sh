#!/bin/bash
# ==============================================================================
# Connection & Launch Script for Unitree Go2 ROS2 Driver
# ==============================================================================

ROBOT_IP="192.168.123.161"
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

echo "=================================================="
echo " Connecting to Unitree Go2 Robot ($ROBOT_IP)"
echo "=================================================="

# 1. Ping the robot to ensure it is online
echo "[1/4] Checking network connection to robot..."
if ping -c 2 -W 2 "$ROBOT_IP" > /dev/null; then
    echo "  -> Robot is ONLINE and reachable."
else
    echo "  -> ERROR: Robot is OFFLINE or unreachable!"
    echo "     Please check if the robot is powered on and the ethernet cable is connected."
    exit 1
fi

# 2. Check and clean up any existing driver processes
echo "[2/4] Checking for existing ROS2 driver instances..."
EXISTING_PID=$(pgrep -f "robot.launch.py")
if [ -n "$EXISTING_PID" ]; then
    echo "  -> Found running driver instance. Cleaning up old processes..."
    pkill -f "go2_robot_sdk"
    pkill -f "robot.launch.py"
    sleep 2
    echo "  -> Cleaned up old instances."
else
    echo "  -> No active driver instances found."
fi

# 3. Source ROS2 environment
echo "[3/4] Sourcing ROS2 environment..."
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
else
    echo "  -> ERROR: ROS2 Humble setup not found at /opt/ros/humble/setup.bash"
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
    echo "  -> ERROR: Local workspace install setup.bash not found relative to script."
    exit 1
fi

# 4. Set connection variables and launch
echo "[4/4] Starting ROS2 Go2 Robot SDK..."
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROBOT_IP="$ROBOT_IP"
export CONN_TYPE="webrtc"

ros2 launch go2_robot_sdk robot.launch.py rviz2:=false
