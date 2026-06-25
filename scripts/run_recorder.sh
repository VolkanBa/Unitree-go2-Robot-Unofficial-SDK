#!/bin/bash
# ==============================================================================
# Startup Script for Unitree Go2 Data Recorder
# ==============================================================================

# Detect script directory
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

# Source ROS2 Humble
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
else
    echo "ERROR: ROS2 Humble setup file not found at /opt/ros/humble/setup.bash"
    exit 1
fi

# Source workspace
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

echo "========================================="
echo " Starting Unitree Go2 Data Recorder App"
echo "========================================="

# Execute recorder
python3 "$SCRIPT_DIR/data_recorder.py"
