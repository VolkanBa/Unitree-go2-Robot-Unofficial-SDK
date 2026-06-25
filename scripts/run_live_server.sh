#!/usr/bin/env bash
# ==============================================================================
#  Unitree Go2 — Live Robot Data Server Launcher
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVER_SCRIPT="$SCRIPT_DIR/robot_live_server.py"

# ── Source ROS2 environment ───────────────────────────────────────────────────
source /opt/ros/humble/setup.bash
source "$SCRIPT_DIR/../ros2_ws/install/setup.bash" 2>/dev/null || true

# ── DDS configuration ─────────────────────────────────────────────────────────
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$SCRIPT_DIR/dds_config_workstation.xml"

# ── Start server ──────────────────────────────────────────────────────────────
echo "Starting Unitree Go2 Live Robot Data Server..."
python3 "$SERVER_SCRIPT"
