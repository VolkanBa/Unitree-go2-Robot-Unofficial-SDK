<div align="center">

# 🐾 Unitree Go2 — Unofficial ROS2 SDK

**A complete, production-ready toolkit for integrating the Unitree Go2 robot dog with ROS2, enabling live LiDAR visualization, camera streaming, sensor data recording, and a real-time web dashboard — all out of the box.**

[![ROS2 Humble](https://img.shields.io/badge/ROS2-Humble-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04_LTS-orange?logo=ubuntu)](https://releases.ubuntu.com/22.04/)
[![Python](https://img.shields.io/badge/Python-3.10+-green?logo=python)](https://www.python.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow)](LICENSE)
[![Lichtblick](https://img.shields.io/badge/Visualizer-Lichtblick-purple)](https://github.com/lichtblick-suite/lichtblick)

</div>

---

## 📖 Table of Contents

- [Overview](#-overview)
- [Architecture](#-architecture)
- [Repository Structure](#-repository-structure)
- [Prerequisites](#-prerequisites)
- [Installation](#-installation)
- [Network Setup](#-network-setup)
- [Quick Start](#-quick-start)
- [Tools Reference](#-tools-reference)
  - [LiDAR Visualizer](#1-lidar-visualizer)
  - [Live Robot Dashboard](#2-live-robot-dashboard)
  - [Data Recorder](#3-data-recorder)
  - [PLY Publisher](#4-ply-publisher)
- [ROS2 Topics](#-ros2-topics)
- [Configuration](#-configuration)
- [Lichtblick Setup](#-lichtblick-setup)
- [Unreal Engine Integration](#-unreal-engine-integration)
- [Troubleshooting](#-troubleshooting)
- [Contributing](#-contributing)

---

## 🔭 Overview

This SDK bridges the gap between the **Unitree Go2** robot dog and the standard ROS2 ecosystem. The official Unitree SDK uses proprietary DDS protocols and custom message types that are not natively compatible with third-party visualization and data tools.

This toolkit solves that by:

- **Translating** raw Unitree SDK topics into standard `sensor_msgs`, `nav_msgs`, and `geometry_msgs`
- **Publishing** live data to `/point_cloud2`, `/camera/image_raw`, `/imu/data`, `/odom`, and more
- **Providing** a beautiful web-based live dashboard with camera stream, LiDAR stats, and IMU data
- **Recording** synchronized video, LiDAR scans, and sensor data to disk
- **Streaming** camera feed as MJPEG for use in **VLC, OBS, or Unreal Engine 5**

---

## 🏗 Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                       Unitree Go2 Robot                         │
│  ┌─────────────┐  ┌────────────┐  ┌──────────┐  ┌──────────┐  │
│  │  UTLiDAR    │  │  Front Cam │  │   IMU    │  │  Joints  │  │
│  └──────┬──────┘  └─────┬──────┘  └────┬─────┘  └────┬─────┘  │
│         │               │              │              │         │
│         └───────────────┴──────────────┴──────────────┘        │
│                    Unitree SDK (DDS / WebRTC)                    │
└──────────────────────────────┬──────────────────────────────────┘
                               │ Ethernet / WiFi
                               ▼
┌──────────────────────────────────────────────────────────────────┐
│                   Developer Workstation (Ubuntu 22.04)           │
│                                                                  │
│  ┌────────────────────────────────────────────────────────────┐  │
│  │              go2_robot_sdk  (ROS2 Driver Node)             │  │
│  │  Publishes: /utlidar/cloud  /frontvideostream  /lf/*       │  │
│  └──────────────────────────┬─────────────────────────────────┘  │
│                             │                                    │
│         ┌───────────────────┼────────────────────┐              │
│         ▼                   ▼                    ▼              │
│  ┌─────────────┐  ┌──────────────────┐  ┌──────────────────┐   │
│  │   lidar_    │  │  robot_live_     │  │  data_           │   │
│  │  visualizer │  │    server        │  │  recorder        │   │
│  │    .py      │  │      .py         │  │     .py          │   │
│  └──────┬──────┘  └────────┬─────────┘  └──────────────────┘   │
│         │                  │                                     │
│         ▼                  ▼                                     │
│  /lidar/coloured    http://localhost:5000                        │
│  /point_cloud2      ws://localhost:5001                         │
│         │                  │                                     │
│         ▼                  ▼                                     │
│  ┌─────────────┐  ┌──────────────────┐  ┌──────────────────┐   │
│  │  Lichtblick │  │  Web Browser /   │  │  Unreal Engine   │   │
│  │  (Foxglove) │  │  Custom App      │  │  Media Player    │   │
│  └─────────────┘  └──────────────────┘  └──────────────────┘   │
└──────────────────────────────────────────────────────────────────┘
```

---

## 📁 Repository Structure

```
Unitree-go2-Robot-Unofficial-SDK/
│
├── README.md                          # This file
│
├── scripts/                           # Bash entry-point scripts
│   ├── install.sh                     # One-click installer (ROS2, Lichtblick, deps)
│   ├── start.sh                       # Full system startup (driver + Lichtblick)
│   ├── connect_robot.sh               # Connect to robot and launch driver only
│   ├── run_lidar_visualizer.sh        # Start the LiDAR 3D visualizer node
│   ├── run_live_server.sh             # Start the web dashboard server
│   ├── run_recorder.sh                # Start the data recording tool
│   └── run_publish_ply.sh             # Replay a saved .ply file into ROS2
│
├── tools/                             # Python tools (the core of the SDK)
│   ├── lidar_visualizer.py            # LiDAR colorizer + TF broadcaster node
│   ├── robot_live_server.py           # Flask/WebSocket live data web server
│   ├── data_recorder.py               # Synchronized sensor data recorder
│   ├── publish_ply.py                 # Replay PLY point clouds into ROS2
│   └── view_ply.py                    # Local PLY file viewer (Open3D)
│
├── config/                            # Configuration files
│   ├── dds_config_workstation.xml     # CycloneDDS config for your PC
│   ├── dds_config_robot.xml           # CycloneDDS config for the Jetson board
│   └── lichtblick_lidar_layout.json   # Pre-configured Lichtblick layout
│
└── docs/
    └── images/                        # Documentation screenshots
        ├── lichtblick_view.png
        └── lichtblick_camera.png
```

---

## ✅ Prerequisites

| Requirement | Version | Notes |
|---|---|---|
| **Ubuntu** | 22.04 LTS | Tested platform. Other distros may work but are unsupported. |
| **ROS2** | Humble | Full desktop install required |
| **Python** | 3.10+ | Included with Ubuntu 22.04 |
| **CycloneDDS** | `rmw_cyclonedds_cpp` | Required for Unitree's DDS transport |
| **Lichtblick** | v1.25.1+ | Open-source Foxglove Studio fork |
| **OpenCV** | 4.x | `pip3 install opencv-python` |
| **NumPy** | 1.24+ | `pip3 install numpy` |
| **Flask** | 3.x | `pip3 install flask` |

> **Hardware:** Unitree Go2 (EDU or PRO variant recommended). The robot must be reachable over Ethernet (`192.168.123.x` subnet) or WiFi (`go2-jetson` hotspot).

---

## 🔧 Installation

### Automated (Recommended)

Run the one-click installer on a fresh **Ubuntu 22.04** machine:

```bash
git clone https://github.com/VolkanBa/Unitree-go2-Robot-Unofficial-SDK.git
cd Unitree-go2-Robot-Unofficial-SDK

chmod +x scripts/install.sh
./scripts/install.sh
```

This script will automatically:
1. Verify Ubuntu 22.04 compatibility
2. Configure system locale (`en_US.UTF-8`)
3. Add the official ROS2 Humble package repository
4. Install `ros-humble-desktop`, `foxglove-bridge`, `nav2`, SLAM toolbox, and all required ROS packages
5. Download and install **Lichtblick** (`.deb` package)
6. Install Python dependencies (`pip3 install -r requirements.txt`)
7. Build the `ros2_ws` and `hugo_docu/go2_ws` workspaces with `colcon`

> **Note:** The installer requires `sudo` for `apt` operations. You will be prompted for your password.

### Manual Installation

<details>
<summary>Click to expand manual steps</summary>

```bash
# 1. Install ROS2 Humble
sudo apt update && sudo apt install -y ros-humble-desktop ros-dev-tools

# 2. Install ROS2 packages
sudo apt install -y \
    ros-humble-foxglove-bridge \
    ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-slam-toolbox \
    ros-humble-pointcloud-to-laserscan \
    ros-humble-cv-bridge \
    ros-humble-rmw-cyclonedds-cpp

# 3. Install Python dependencies
pip3 install opencv-python numpy flask websockets

# 4. Build ROS2 workspace
source /opt/ros/humble/setup.bash
cd ros2_ws && colcon build --symlink-install

# 5. Download Lichtblick
wget https://github.com/lichtblick-suite/lichtblick/releases/download/v1.25.1/lichtblick-1.25.1-linux-amd64.deb
sudo dpkg -i lichtblick-1.25.1-linux-amd64.deb
```

</details>

---

## 🌐 Network Setup

The Go2 robot operates on two network interfaces:

### Option A: Ethernet (Wired)

| Device | IP Address |
|---|---|
| Go2 Mainboard | `192.168.123.161` |
| Go2 Jetson Orin Nano | `192.168.123.18` |
| **Your Workstation** | `192.168.123.x` (e.g. `.99`) |

Configure your PC's Ethernet interface with a static IP in the `192.168.123.0/24` subnet.

### Option B: WiFi Hotspot

| Device | IP Address |
|---|---|
| Go2 Jetson (hotspot) | `192.168.122.1` |
| **Your Workstation** | `192.168.122.x` (DHCP) |

Connect to the **`go2-jetson`** WiFi network. Your PC will receive an IP automatically.

### CycloneDDS Configuration

The SDK uses **CycloneDDS** (`rmw_cyclonedds_cpp`) as the DDS middleware. Two pre-configured XML files are provided:

| File | Purpose |
|---|---|
| `config/dds_config_workstation.xml` | Use on **your PC** — binds DDS to the correct network interface |
| `config/dds_config_robot.xml` | Use on the **Jetson board** on the robot |

The startup scripts load the correct config automatically. You should not need to edit these unless you change your network setup.

---

## 🚀 Quick Start

### Step 1 — Connect to the robot and start the driver

```bash
chmod +x scripts/start.sh
./scripts/start.sh [ROBOT_IP]

# Default IP if omitted:
./scripts/start.sh
# → connects to 192.168.123.161
```

This script:
- Sources ROS2 Humble and the local workspace
- Sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
- Auto-detects and loads the correct CycloneDDS XML config
- Launches `go2_robot_sdk` (`robot.launch.py`) in the background
- Opens Lichtblick
- Press **`[ENTER]`** to stop everything cleanly

### Step 2 — Start the LiDAR Visualizer

Open a second terminal:

```bash
./scripts/run_lidar_visualizer.sh
```

This publishes a height-colored 3D point cloud on `/lidar/coloured` and `/point_cloud2`.

### Step 3 — Open the Live Web Dashboard

Open a third terminal:

```bash
./scripts/run_live_server.sh
```

Then open **http://localhost:5000** in your browser.

---

## 🛠 Tools Reference

### 1. LiDAR Visualizer

**File:** `tools/lidar_visualizer.py`  
**Launcher:** `scripts/run_lidar_visualizer.sh`

A ROS2 node that subscribes to the raw Unitree LiDAR topics and republishes a height-colorized, TF-enabled point cloud that works natively in Lichtblick.

**What it does:**
- Subscribes to `/utlidar/cloud` and `/utlidar/cloud_deskewed`
- Applies **rainbow height colorization** (red = low, violet = high)
- Fixes clock synchronization (stamps output with workstation time to match the TF cache)
- Broadcasts static TF frames: `radar → lidar_link`
- Publishes to three topics simultaneously:
  - `/lidar/coloured` — primary Lichtblick topic
  - `/point_cloud2` — standard topic for compatibility
  - `/robot0/point_cloud2` — robot-namespaced standard topic
- Auto-saves binary `.ply` snapshots to `LidarDaten/` every 30 seconds
- Interactive terminal: press **`[S]`** for manual snapshot, **`[Q]`** to quit

**Lichtblick view:**

![Lichtblick LiDAR View](docs/images/lichtblick_view.png)

```bash
# Start the visualizer
./scripts/run_lidar_visualizer.sh

# Verify it's publishing
ros2 topic hz /lidar/coloured
# → average rate: ~12.0 Hz
```

---

### 2. Live Robot Dashboard

**File:** `tools/robot_live_server.py`  
**Launcher:** `scripts/run_live_server.sh`

A Flask + WebSocket web server that provides a professional live data dashboard accessible from any browser on the local network.

**Endpoints:**

| Endpoint | Type | Description |
|---|---|---|
| `http://localhost:5000/` | Web UI | Interactive dashboard with 3 view modes |
| `http://localhost:5000/stream/camera` | MJPEG | Continuous camera stream (VLC, OBS, UE5) |
| `http://localhost:5000/stream/camera.jpg` | JPEG | Single latest frame |
| `http://localhost:5000/api/status` | JSON REST | All live sensor values |
| `http://localhost:5000/api/snapshot` | File download | Latest LiDAR `.ply` snapshot |
| `ws://localhost:5001/` | WebSocket | Real-time JSON + Base64 JPEG frames |

**Dashboard Views:**

The dashboard has 3 switchable views:

| View | Contents |
|---|---|
| 📷 **Live Camera** | Full-screen MJPEG camera stream with HUD overlay, screenshot, pause, and external link buttons |
| 📡 **Sensor Data** | Live charts and stat cards for LiDAR (Hz, points, Z-range), IMU (accel/gyro with gauge bars), Odometry (XYZ, velocity) |
| ⊞ **Split View** | Camera (left) + Sensors (right) side-by-side with a **draggable divider** |

**Camera view:**

![Lichtblick Camera View](docs/images/lichtblick_camera.png)

**ROS2 topics subscribed:**

| Topic | Type | Used for |
|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Camera stream |
| `/lidar/coloured` | `sensor_msgs/PointCloud2` | LiDAR stats |
| `/imu/data` | `sensor_msgs/Imu` | IMU display |
| `/odom` | `nav_msgs/Odometry` | Position tracking |

```bash
# Start the server
./scripts/run_live_server.sh

# Test the API
curl http://localhost:5000/api/status | python3 -m json.tool
```

---

### 3. Data Recorder

**File:** `tools/data_recorder.py`  
**Launcher:** `scripts/run_recorder.sh`

A synchronized multi-sensor recording tool that saves video, LiDAR scans, and JSON sensor data simultaneously to disk with timestamp-based filenames.

**What it records:**

| Data | Format | Output Directory |
|---|---|---|
| Camera video | `.mp4` (H.264) | `Videodaten/` |
| LiDAR point clouds | `.ply` (binary) | `LidarDaten/` |
| IMU + Foot forces | `.json` | `Scandaten/` |

**Usage:**

```bash
./scripts/run_recorder.sh

# Interactive controls:
# [R] → Start recording
# [S] → Stop recording
# [Q] → Quit
```

You can also specify a recording duration (in seconds) to automatically stop:

```python
# In data_recorder.py — set record_duration to a value > 0
self.record_duration = 30  # records for 30 seconds then stops
```

---

### 4. PLY Publisher

**File:** `tools/publish_ply.py`  
**Launcher:** `scripts/run_publish_ply.sh`

Replays a saved `.ply` point cloud file back into ROS2 as a `sensor_msgs/PointCloud2` message. Useful for post-processing, testing, or demoing without a live robot.

```bash
./scripts/run_publish_ply.sh /path/to/scan.ply

# The point cloud will be published to /point_cloud2
# Open Lichtblick to visualize it
```

**Local viewer (no ROS2 required):**

```bash
python3 tools/view_ply.py /path/to/scan.ply
# Opens the file in Open3D interactive viewer
```

---

## 📡 ROS2 Topics

### Topics Published by the Go2 Driver

These are the raw topics published by the `go2_robot_sdk` driver:

| Topic | Type | Rate | Description |
|---|---|---|---|
| `/utlidar/cloud` | `sensor_msgs/PointCloud2` | ~15 Hz | Raw LiDAR point cloud |
| `/utlidar/cloud_deskewed` | `sensor_msgs/PointCloud2` | ~15 Hz | Motion-corrected LiDAR |
| `/utlidar/voxel_map` | Custom | ~1 Hz | SLAM voxel occupancy map |
| `/frontvideostream` | `unitree_go/Go2FrontVideoData` | ~30 Hz | Raw video (custom type) |
| `/camera/image_raw` | `sensor_msgs/Image` | ~13 Hz | Standard camera image |
| `/imu/data` | `sensor_msgs/Imu` | ~100 Hz | IMU with accel + gyro |
| `/odom` | `nav_msgs/Odometry` | ~50 Hz | Robot odometry |
| `/joint_states` | `sensor_msgs/JointState` | ~50 Hz | 12 leg joint positions |
| `/lf/lowstate` | Custom | ~50 Hz | Low-level state (feet, battery) |

### Topics Published by This SDK

These are **standard** topics published by the SDK tools on top of the driver:

| Topic | Type | Published by | Description |
|---|---|---|---|
| `/lidar/coloured` | `sensor_msgs/PointCloud2` | `lidar_visualizer.py` | Height-colorized cloud (XYZRGB) |
| `/point_cloud2` | `sensor_msgs/PointCloud2` | `lidar_visualizer.py` | Standard alias for `/lidar/coloured` |
| `/robot0/point_cloud2` | `sensor_msgs/PointCloud2` | `lidar_visualizer.py` | Namespaced alias |
| `/tf_static` | `tf2_msgs/TFMessage` | `lidar_visualizer.py` | `radar → lidar_link` transform |

---

## ⚙️ Configuration

### DDS Configuration

Edit `config/dds_config_workstation.xml` to match your network interface:

```xml
<CycloneDDS>
  <Domain>
    <General>
      <!-- Change this to your actual network interface name or IP -->
      <NetworkInterfaceAddress>192.168.122.0</NetworkInterfaceAddress>
    </General>
  </Domain>
</CycloneDDS>
```

To find your interface name:
```bash
ip addr show
# Look for the interface in the 192.168.122.x or 192.168.123.x range
```

### Robot IP

The default robot IP is `192.168.123.161` (Ethernet). Pass a custom IP to the startup script:

```bash
./scripts/start.sh 192.168.123.161   # Ethernet
./scripts/start.sh 192.168.122.1     # WiFi
```

### LiDAR Colorization Range

In `tools/lidar_visualizer.py`, the height colorization range is dynamic (auto-adapts) but can be fixed by editing the `height_to_rgb` call defaults:

```python
def height_to_rgb(z: float, z_min: float = -0.5, z_max: float = 1.5):
    # Adjust z_min and z_max to your environment
```

### Live Server Ports

In `tools/robot_live_server.py`:

```python
HTTP_PORT = 5000   # Web dashboard + REST API
WS_PORT   = 5001   # WebSocket server
```

---

## 📺 Lichtblick Setup

### Connecting

1. Start the system with `./scripts/start.sh`
2. Lichtblick opens automatically
3. Click **Open Connection** → **Foxglove WebSocket**
4. Enter: `ws://localhost:8765`
5. Click **Open**

### Import Pre-configured Layout

A ready-to-use layout is provided in `config/lichtblick_lidar_layout.json`:

1. In Lichtblick press `Ctrl+K` → type `Import layout from file`
2. Select `config/lichtblick_lidar_layout.json`
3. The 3D panel with `/lidar/coloured` is configured automatically

### Recommended Panel Setup

| Panel | Topic | Notes |
|---|---|---|
| **3D** | `/lidar/coloured` | Set Fixed Frame to `map` or `radar` |
| **Image** | `/camera/image_raw` | Front camera live view |
| **Plot** | `/imu/data` | Linear acceleration X/Y/Z |
| **Plot** | `/lf/lowstate` | Foot contact forces |
| **Raw Messages** | `/odom` | Position + velocity |

---

## 🎮 Unreal Engine Integration

The live server provides multiple integration points for Unreal Engine 5:

### Option A: Media Player (MJPEG)

1. Install the **Web Media Player** plugin in UE5
2. Create a `Media Source` asset
3. Set URL to: `http://localhost:5000/stream/camera`
4. Use in a `Media Player` + `Media Texture` → apply to any `Material`

### Option B: HTTP Blueprint (Sensor Data)

Use the UE5 **HTTP** module to poll sensor data:

```
GET http://localhost:5000/api/status
```

Returns JSON with all live sensor values:

```json
{
  "camera_hz": 13.2,
  "lidar_hz": 12.0,
  "lidar_pts": 10999,
  "lidar_z_min": -0.55,
  "lidar_z_max": 2.27,
  "imu_ax": 0.012,
  "imu_ay": -0.003,
  "imu_az": 9.812,
  "odom_x": 1.234,
  "odom_y": 0.012,
  "odom_vx": 0.0,
  "connected": true
}
```

### Option C: WebSocket (Real-time Frames)

Connect to `ws://localhost:5001/` to receive:
- `{"type": "camera", "data": "<base64 JPEG>", "ts": 1234567890.0}` — every camera frame
- `{"type": "status", "data": {...}}` — on connect

### Option D: Single Frame JPEG

For simple texture updates via HTTP:
```
GET http://localhost:5000/stream/camera.jpg
```
Returns the latest camera frame as a plain JPEG. Poll at any rate from a Blueprint `HTTP Get` node.

---

## 🔍 Troubleshooting

### Robot not reachable

```bash
ping 192.168.123.161
# If no response: check Ethernet cable and static IP on your PC
```

Verify your PC's IP is in the correct subnet:
```bash
ip addr show  # should show 192.168.123.x
```

### ROS2 topics not visible

```bash
# Verify DDS is configured correctly
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$(pwd)/config/dds_config_workstation.xml"
ros2 topic list
```

### `ModuleNotFoundError: No module named 'rclpy'`

You must run the Python tools through the launcher scripts which source the ROS2 environment:

```bash
# ❌ Wrong — rclpy not available
python3 tools/lidar_visualizer.py

# ✅ Correct — environment is sourced
./scripts/run_lidar_visualizer.sh
```

### LiDAR cloud not visible in Lichtblick

1. Verify the visualizer is running: `ros2 topic hz /lidar/coloured`
2. In Lichtblick 3D panel → click the panel → set **Topic** to `/lidar/coloured`
3. Set **Fixed Frame** to `map` (or `radar` if `map` is unavailable)
4. Check TF tree: `ros2 run tf2_tools view_frames`

### `float32 is not JSON serializable` in api/status

This was a known bug — fixed in current version. Update to the latest `tools/robot_live_server.py`.

### Lichtblick layout not loading

```bash
# Re-import manually
# Ctrl+K → "Import layout from file" → select config/lichtblick_lidar_layout.json
```

---

## 🤝 Contributing

Contributions are welcome! This is an unofficial community project.

1. Fork the repository
2. Create a feature branch: `git checkout -b feature/my-feature`
3. Commit your changes: `git commit -m 'Add my feature'`
4. Push to the branch: `git push origin feature/my-feature`
5. Open a Pull Request

### Reporting Issues

Please include:
- Ubuntu version (`lsb_release -a`)
- ROS2 version (`ros2 --version`)
- Go2 firmware version (shown in the Unitree app)
- Full error output

---

## 📄 License

This project is licensed under the **MIT License** — see [LICENSE](LICENSE) for details.

This is an **unofficial** community project and is not affiliated with or endorsed by Unitree Robotics.

---

<div align="center">

**Built with ❤️ for the robotics community**

[🐛 Report Bug](https://github.com/VolkanBa/Unitree-go2-Robot-Unofficial-SDK/issues) · [💡 Request Feature](https://github.com/VolkanBa/Unitree-go2-Robot-Unofficial-SDK/issues) · [📖 Wiki](https://github.com/VolkanBa/Unitree-go2-Robot-Unofficial-SDK/wiki)

</div>
