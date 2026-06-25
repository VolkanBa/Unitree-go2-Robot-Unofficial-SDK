#!/bin/bash
# ==============================================================================
# Sourcing & Launcher for Go2 PLY Publisher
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

# Source workspace setup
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

# Run publisher script
python3 "$SCRIPT_DIR/publish_ply.py" "$@"
