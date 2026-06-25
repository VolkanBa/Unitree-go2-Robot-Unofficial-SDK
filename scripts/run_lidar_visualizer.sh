#!/bin/bash
# ==============================================================================
#  run_lidar_visualizer.sh  —  Start the Go2 Live LiDAR 3D Visualizer
#
#  What this does:
#    1. Sources ROS2 Humble and the Go2 workspace
#    2. Launches lidar_visualizer.py which:
#       • subscribes to /point_cloud2 from the robot driver
#       • republishes a colour-coded cloud on /lidar/coloured
#       • broadcasts the TF frames Lichtblick needs
#       • saves periodic .ply snapshots to LidarDaten/
#
#  Open Lichtblick → ws://localhost:8765 → add a 3D panel →
#  set topic to /lidar/coloured  → enjoy the rainbow point cloud!
# ==============================================================================

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )"

# ── Source ROS2 ────────────────────────────────────────────────────────────────
if [ ! -f "/opt/ros/humble/setup.bash" ]; then
    echo "ERROR: ROS2 Humble not found at /opt/ros/humble/setup.bash"
    exit 1
fi
source /opt/ros/humble/setup.bash

# ── Source Go2 workspace ───────────────────────────────────────────────────────
WORKSPACE_SETUP=""
if   [ -f "$SCRIPT_DIR/ros2_ws/install/setup.bash" ]; then
    WORKSPACE_SETUP="$SCRIPT_DIR/ros2_ws/install/setup.bash"
elif [ -f "$SCRIPT_DIR/../ros2_ws/install/setup.bash" ]; then
    WORKSPACE_SETUP="$SCRIPT_DIR/../ros2_ws/install/setup.bash"
fi

if [ -z "$WORKSPACE_SETUP" ]; then
    echo "ERROR: Could not locate ros2_ws/install/setup.bash"
    exit 1
fi
source "$WORKSPACE_SETUP"

# ── CycloneDDS config ──────────────────────────────────────────────────────────
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

# Only apply the XML config if the interface address inside it is actually
# reachable (avoids "optional interface was not found" errors).
_apply_dds_config() {
    local cfg="$1"
    # Extract the name= OR address= value from the XML
    local iface
    iface=$(grep -oP 'name="\K[^"]+' "$cfg" 2>/dev/null | head -1)
    if [ -z "$iface" ]; then
        # Fallback: try address=
        iface=$(grep -oP 'address="\K[^"]+' "$cfg" 2>/dev/null | head -1)
    fi
    if [ -z "$iface" ]; then
        return 1  # nothing found, skip
    fi
    # Check if interface or IP prefix exists
    if ip link show "$iface" &>/dev/null || ip addr 2>/dev/null | grep -q "$iface"; then
        export CYCLONEDDS_URI="file://$cfg"
        echo "✅ Using CycloneDDS config: $cfg  (interface '$iface' found)"
        return 0
    else
        echo "ℹ️  CycloneDDS config skipped: interface '$iface' not present — inheriting environment."
        return 1
    fi
}

for cfg in "$SCRIPT_DIR/dds_config_workstation.xml" "$SCRIPT_DIR/../dds_config_workstation.xml"; do
    if [ -f "$cfg" ]; then
        _apply_dds_config "$cfg" && break
        break
    fi
done

# ── Launch ─────────────────────────────────────────────────────────────────────
echo ""
echo "============================================================"
echo "  🚀 Starting Unitree Go2 LiDAR 3D Visualizer"
echo "============================================================"
echo "  Colourised cloud topic : /lidar/coloured"
echo "  TF frames published    : map → odom → base_link → lidar_link"
echo "  Snapshots saved to     : $(realpath "$SCRIPT_DIR/../LidarDaten" 2>/dev/null || echo '…/LidarDaten')"
echo ""
echo "  In Lichtblick:"
echo "    1. Open  ws://localhost:8765"
echo "    2. Add a '3D' panel"
echo "    3. Click the panel → set topic → /lidar/coloured"
echo "    4. Set Fixed Frame to 'map'  (or 'lidar_link')"
echo "============================================================"
echo ""

python3 "$SCRIPT_DIR/lidar_visualizer.py"
