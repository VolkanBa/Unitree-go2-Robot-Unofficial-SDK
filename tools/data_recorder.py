#!/usr/bin/env python3
# Copyright (c) 2026, RoboVerse community
# SPDX-License-Identifier: BSD-3-Clause

import os
import sys
import time
import datetime
import threading
import json
import select
import tty
import termios
import numpy as np
import cv2

# ROS2 imports
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image as ROSImage
from sensor_msgs.msg import PointCloud2, Imu
from std_msgs.msg import Float32MultiArray
from sensor_msgs_py import point_cloud2
from cv_bridge import CvBridge

# Output Directories
BASE_DIR = "/home/luc/RobVR/Github/Unitree go2"
VIDEO_DIR = os.path.join(BASE_DIR, "Videodaten")
SCAN_DIR = os.path.join(BASE_DIR, "Scandaten")
LIDAR_DIR = os.path.join(BASE_DIR, "LidarDaten")

class ROS2RecorderNode(Node):
    """ROS2 node that subscribes to topics and caches data during recording sessions."""
    def __init__(self, log_callback):
        super().__init__('go2_data_recorder_node')
        self.log_callback = log_callback
        self.bridge = CvBridge()
        
        # Recording state
        self.is_recording = False
        self.record_duration = 0 # 0 means manual
        self.start_time = 0.0
        self.recorded_frames_count = 0
        
        # Output paths
        self.video_path = ""
        self.scan_path = ""
        self.sensor_path = ""
        
        # Data accumulation
        self.video_writer = None
        self.accumulated_points = []
        self.sensor_logs = []
        
        # Thread safety lock
        self.data_lock = threading.Lock()
        
        # Telemetry metrics
        self.fps_counter = 0
        self.last_fps_time = time.time()
        self.current_fps = 0.0
        
        self.lidar_points_received = 0
        self.last_lidar_time = 0.0
        self.lidar_hz_counter = 0
        self.current_lidar_hz = 0.0
        
        self.imu_received_count = 0
        self.last_imu_time = 0.0
        self.imu_hz_counter = 0
        self.current_imu_hz = 0.0
        self.last_imu_msg = None
        
        self.foot_forces_received_count = 0
        self.last_foot_forces = None
        
        # QoS profiles for high-frequency data
        best_effort_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # Subscriptions
        self.camera_sub = self.create_subscription(
            ROSImage,
            '/camera/image_raw',
            self._camera_callback,
            best_effort_qos
        )
        
        self.lidar_sub = self.create_subscription(
            PointCloud2,
            '/utlidar/cloud',
            self._lidar_callback,
            best_effort_qos
        )
        
        # Also subscribe to deskewed variant (motion-corrected)
        self.lidar_deskewed_sub = self.create_subscription(
            PointCloud2,
            '/utlidar/cloud_deskewed',
            self._lidar_callback,
            best_effort_qos
        )
        
        self.imu_sub = self.create_subscription(
            Imu,
            '/imu/data',
            self._imu_callback,
            best_effort_qos
        )
        
        self.foot_sub = self.create_subscription(
            Float32MultiArray,
            '/foot_forces',
            self._foot_forces_callback,
            best_effort_qos
        )

    def log(self, message):
        self.log_callback(message)

    def start_recording(self, duration_secs):
        """Starts a recording session."""
        with self.data_lock:
            if self.is_recording:
                return
            
            # Setup directories
            os.makedirs(VIDEO_DIR, exist_ok=True)
            os.makedirs(SCAN_DIR, exist_ok=True)
            os.makedirs(LIDAR_DIR, exist_ok=True)
            
            timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            self.video_path = os.path.join(VIDEO_DIR, f"video_{timestamp}.mp4")
            self.scan_path = os.path.join(LIDAR_DIR, f"lidar_{timestamp}.ply")
            self.sensor_path = os.path.join(SCAN_DIR, f"sensors_{timestamp}.json")
            
            self.is_recording = True
            self.record_duration = duration_secs
            self.start_time = time.time()
            self.recorded_frames_count = 0
            
            self.video_writer = None
            self.accumulated_points = []
            self.sensor_logs = []
            
            duration_str = f"{duration_secs}s" if duration_secs > 0 else "Manual"
            self.log(f"🔴 Start recording ({duration_str})...")

    def stop_recording(self):
        """Stops the current recording session and saves data to files asynchronously."""
        video_writer_to_release = None
        points_to_save = []
        sensors_to_save = []
        video_file = ""
        scan_file = ""
        sensor_file = ""
        
        with self.data_lock:
            if not self.is_recording:
                return
            
            self.is_recording = False
            video_writer_to_release = self.video_writer
            self.video_writer = None
            
            points_to_save = list(self.accumulated_points)
            self.accumulated_points = []
            
            sensors_to_save = list(self.sensor_logs)
            self.sensor_logs = []
            
            video_file = self.video_path
            scan_file = self.scan_path
            sensor_file = self.sensor_path
        
        # Save files in a background thread
        def save_worker():
            self.log("💾 Saving files...")
            
            # Save Video
            if video_writer_to_release is not None:
                video_writer_to_release.release()
                self.log(f"✅ Video saved: {os.path.basename(video_file)}")
            else:
                self.log("⚠️ No video frames recorded.")
                
            # Save point cloud data as binary PLY
            if points_to_save:
                try:
                    header = (
                        f"ply\n"
                        f"format binary_little_endian 1.0\n"
                        f"element vertex {len(points_to_save)}\n"
                        f"property float x\n"
                        f"property float y\n"
                        f"property float z\n"
                        f"end_header\n"
                    )
                    with open(scan_file, 'wb') as f:
                        f.write(header.encode('ascii'))
                        f.write(np.array(points_to_save, dtype=np.float32).tobytes())
                    self.log(f"✅ Lidar scan saved: {os.path.basename(scan_file)} ({len(points_to_save):,} pts)")
                except Exception as e:
                    self.log(f"❌ Error saving PLY: {e}")
            else:
                self.log("⚠️ No Lidar points recorded.")
                
            # Save numeric sensors JSON
            if sensors_to_save:
                try:
                    with open(sensor_file, 'w') as f:
                        json.dump(sensors_to_save, f, indent=4)
                    self.log(f"✅ Telemetry saved: {os.path.basename(sensor_file)} ({len(sensors_to_save)} samples)")
                except Exception as e:
                    self.log(f"❌ Error saving JSON: {e}")
            else:
                self.log("⚠️ No telemetry data recorded.")
                
            self.log("🏁 Recording saved successfully.")
            
        threading.Thread(target=save_worker, daemon=True).start()

    def _camera_callback(self, msg: ROSImage):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            
            # FPS tracking
            self.fps_counter += 1
            now = time.time()
            if now - self.last_fps_time >= 1.0:
                self.current_fps = self.fps_counter / (now - self.last_fps_time)
                self.fps_counter = 0
                self.last_fps_time = now
            
            with self.data_lock:
                if self.is_recording:
                    elapsed = now - self.start_time
                    if self.record_duration > 0 and elapsed >= self.record_duration:
                        # Stop recording triggers async file save
                        threading.Thread(target=self.stop_recording, daemon=True).start()
                        return
                        
                    if self.video_writer is None:
                        height, width, _ = frame.shape
                        self.video_writer = cv2.VideoWriter(
                            self.video_path,
                            cv2.VideoWriter_fourcc(*'mp4v'),
                            10.0, # Target 10 FPS
                            (width, height)
                        )
                    
                    self.video_writer.write(frame)
                    self.recorded_frames_count += 1
                    
        except Exception as e:
            pass

    def _lidar_callback(self, msg: PointCloud2):
        try:
            points = []
            for p in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
                points.append((float(p[0]), float(p[1]), float(p[2])))
            
            self.lidar_points_received = len(points)
            self.lidar_hz_counter += 1
            now = time.time()
            if self.last_lidar_time == 0.0:
                self.last_lidar_time = now
            elif now - self.last_lidar_time >= 1.0:
                self.current_lidar_hz = self.lidar_hz_counter / (now - self.last_lidar_time)
                self.lidar_hz_counter = 0
                self.last_lidar_time = now
                
            with self.data_lock:
                if self.is_recording:
                    if self.record_duration > 0 and (now - self.start_time) >= self.record_duration:
                        return
                    self.accumulated_points.extend(points)
                    
        except Exception:
            pass

    def _imu_callback(self, msg: Imu):
        now = time.time()
        self.last_imu_msg = msg
        self.imu_received_count += 1
        self.imu_hz_counter += 1
        if self.last_imu_time == 0.0:
            self.last_imu_time = now
        elif now - self.last_imu_time >= 1.0:
            self.current_imu_hz = self.imu_hz_counter / (now - self.last_imu_time)
            self.imu_hz_counter = 0
            self.last_imu_time = now
            
        with self.data_lock:
            if self.is_recording:
                if self.record_duration > 0 and (now - self.start_time) >= self.record_duration:
                    return
                sample = {
                    "timestamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                    "rel_time": now - self.start_time,
                    "sensor": "imu",
                    "orientation": {"x": msg.orientation.x, "y": msg.orientation.y, "z": msg.orientation.z, "w": msg.orientation.w},
                    "angular_velocity": {"x": msg.angular_velocity.x, "y": msg.angular_velocity.y, "z": msg.angular_velocity.z},
                    "linear_acceleration": {"x": msg.linear_acceleration.x, "y": msg.linear_acceleration.y, "z": msg.linear_acceleration.z}
                }
                self.sensor_logs.append(sample)

    def _foot_forces_callback(self, msg: Float32MultiArray):
        now = time.time()
        self.last_foot_forces = list(msg.data)
        self.foot_forces_received_count += 1
        
        with self.data_lock:
            if self.is_recording:
                if self.record_duration > 0 and (now - self.start_time) >= self.record_duration:
                    return
                sample = {
                    "timestamp": now,
                    "rel_time": now - self.start_time,
                    "sensor": "foot_forces",
                    "forces": list(msg.data)
                }
                self.sensor_logs.append(sample)


class RawTerminalMode:
    """Context manager to configure standard input in non-blocking raw mode."""
    def __enter__(self):
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        return self
        
    def __exit__(self, type, value, traceback):
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old_settings)

def get_key_non_blocking():
    """Checks stdin for keys and returns a single char if pressed, otherwise None."""
    if select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1)
    return None


class Go2RecorderTUI:
    """Terminal User Interface (TUI) for dashboard telemetry and recording control."""
    def __init__(self):
        self.log_messages = []
        self.log_lock = threading.Lock()
        self.ros_node = None
        self.ros_thread = None
        self.running = True
        
    def log(self, message):
        """Append log message to display console."""
        with self.log_lock:
            self.log_messages.append(f"[{datetime.datetime.now().strftime('%H:%M:%S')}] {message}")
            if len(self.log_messages) > 6:
                self.log_messages.pop(0)

    def start_ros(self):
        """Spins the ROS2 node in a background thread."""
        def ros_worker():
            try:
                rclpy.init()
                self.ros_node = ROS2RecorderNode(self.log)
                rclpy.spin(self.ros_node)
            except Exception as e:
                self.log(f"ERROR: ROS2 Thread died: {e}")
            finally:
                if self.ros_node:
                    try:
                        self.ros_node.destroy_node()
                    except Exception:
                        pass
                try:
                    rclpy.shutdown()
                except Exception:
                    pass
                
        self.ros_thread = threading.Thread(target=ros_worker, daemon=True)
        self.ros_thread.start()

    def draw_ui(self):
        """Renders the dashboard UI to the terminal."""
        # 1. Gather stats from node
        is_rec = False
        duration = 0
        elapsed = 0.0
        frames_saved = 0
        points_saved = 0
        sensors_saved = 0
        
        cam_fps = 0.0
        lidar_hz = 0.0
        lidar_pts = 0
        imu_hz = 0.0
        foot_forces = [0.0, 0.0, 0.0, 0.0]
        
        if self.ros_node:
            with self.ros_node.data_lock:
                is_rec = self.ros_node.is_recording
                duration = self.ros_node.record_duration
                if is_rec:
                    elapsed = time.time() - self.ros_node.start_time
                frames_saved = self.ros_node.recorded_frames_count
                points_saved = len(self.ros_node.accumulated_points)
                sensors_saved = len(self.ros_node.sensor_logs)
                
                cam_fps = self.ros_node.current_fps
                lidar_hz = self.ros_node.current_lidar_hz
                lidar_pts = self.ros_node.lidar_points_received
                imu_hz = self.ros_node.current_imu_hz
                if self.ros_node.last_foot_forces:
                    foot_forces = self.ros_node.last_foot_forces
        
        # 2. Compile output string (building in memory first prevents terminal flicker)
        out = []
        # Clear screen and home cursor
        out.append("\033[2J\033[H")
        
        # Title Bar
        out.append("\033[1;36m┌────────────────────────────────────────────────────────┐\033[0m")
        out.append("\033[1;36m│ 🐾            UNITREE GO2 SENSOR DATA RECORDER        │\033[0m")
        out.append("\033[1;36m└────────────────────────────────────────────────────────┘\033[0m")
        
        # Telemetry Status Blocks
        out.append(f"\033[1mTELEMETRY FEED STATUS:\033[0m")
        
        # Camera
        cam_status = f"\033[1;32mCONNECTED ({cam_fps:.1f} FPS)\033[0m" if cam_fps > 0 else "\033[1;31mOFFLINE\033[0m"
        out.append(f" 📹 Camera Stream : {cam_status}")
        
        # Lidar
        lidar_status = f"\033[1;32mCONNECTED ({lidar_hz:.1f} Hz, {lidar_pts:,} pts/msg)\033[0m" if lidar_hz > 0 else "\033[1;31mOFFLINE\033[0m"
        out.append(f" 📡 LiDAR Points  : {lidar_status}")
        
        # IMU
        imu_status = f"\033[1;32mCONNECTED ({imu_hz:.1f} Hz)\033[0m" if imu_hz > 0 else "\033[1;31mOFFLINE\033[0m"
        out.append(f" 🧭 IMU Gyro      : {imu_status}")
        
        # Foot Forces
        forces_str = ", ".join([f"{f:.1f}" for f in foot_forces])
        out.append(f" 🐾 Foot Contacts : \033[33m[{forces_str}]\033[0m Newton")
        
        out.append("\033[1;90m──────────────────────────────────────────────────────────\033[0m")
        
        # Recording Status Card
        out.append("\033[1mRECORDING DASHBOARD:\033[0m")
        if is_rec:
            # Flashing red REC indicator using standard terminal formatting
            flash = "\033[1;31m● REC\033[0m" if int(time.time() * 2) % 2 == 0 else "     "
            dur_limit = f" / {duration}s" if duration > 0 else " (Manual)"
            out.append(f"  Status   : {flash} \033[1;31m[ACTIVE]\033[0m")
            out.append(f"  Time     : \033[1;31m{elapsed:.1f}s{dur_limit}\033[0m")
            out.append(f"  Buffered : 🎥 {frames_saved} video frames | 🗺️  {points_saved:,} 3D pts | 📊 {sensors_saved} telemetry samples")
        else:
            out.append("  Status   : ⚪ \033[90mIDLE (Standby)\033[0m")
            out.append("  Time     : 0.0s")
            out.append("  Buffered : --")
            
        out.append("\033[1;90m──────────────────────────────────────────────────────────\033[0m")
        
        # User Keys Map
        out.append("\033[1mCONTROL KEYBOARD HOTKEYS:\033[0m")
        out.append("  \033[1;32m[Space]\033[0m Start/Stop Manual Rec    \033[1;32m[1]\033[0m Timed 10 Seconds Rec")
        out.append("  \033[1;32m[2]\033[0m     Timed 15 Seconds Rec    \033[1;32m[3]\033[0m Timed 30 Seconds Rec")
        out.append("  \033[1;31m[Q]\033[0m     Shutdown Application")
        
        out.append("\033[1;90m──────────────────────────────────────────────────────────\033[0m")
        
        # Log Console
        out.append("\033[1mCONSOLE EXECUTION LOGS:\033[0m")
        with self.log_lock:
            for msg in self.log_messages:
                out.append(f"  \033[92m{msg}\033[0m")
            # Fill empty lines if logs are few
            for _ in range(6 - len(self.log_messages)):
                out.append("")
                
        out.append("\033[1;90m──────────────────────────────────────────────────────────\033[0m")
        
        # Output to screen
        sys.stdout.write("\n".join(out) + "\n")
        sys.stdout.flush()

    def run(self):
        """Starts the main TUI keyboard listener and refresh loop."""
        self.start_ros()
        self.log("System initialized. Sourcing ROS2 topics...")
        
        # Wait a moment for ROS node to establish
        time.sleep(1.0)
        
        # Raw cbreak terminal context
        with RawTerminalMode():
            while self.running:
                # 1. Update/Draw TUI Dashboard
                self.draw_ui()
                
                # 2. Check and handle non-blocking hotkeys
                key = get_key_non_blocking()
                if key is not None:
                    self.handle_key(key)
                
                # 100ms refresh rate
                time.sleep(0.1)
                
        # Clean shutdown sequence
        self.log("Stopping ROS2 node...")
        try:
            rclpy.shutdown()
        except Exception:
            pass
        if self.ros_thread:
            self.ros_thread.join(timeout=2.0)

    def handle_key(self, key):
        """Hotkeys router."""
        if not self.ros_node:
            return
            
        if key == 'q' or key == 'Q':
            self.log("Exiting application...")
            if self.ros_node.is_recording:
                self.ros_node.stop_recording()
            self.running = False
            
        elif key == ' ':
            # Space triggers Manual Recording toggle
            if self.ros_node.is_recording:
                self.ros_node.stop_recording()
            else:
                self.ros_node.start_recording(0) # 0 = Manual
                
        elif key == '1':
            if not self.ros_node.is_recording:
                self.ros_node.start_recording(10) # 10 seconds
            else:
                self.log("⚠️ Already recording. Stop current first.")
                
        elif key == '2':
            if not self.ros_node.is_recording:
                self.ros_node.start_recording(15) # 15 seconds
            else:
                self.log("⚠️ Already recording. Stop current first.")
                
        elif key == '3':
            if not self.ros_node.is_recording:
                self.ros_node.start_recording(30) # 30 seconds
            else:
                self.log("⚠️ Already recording. Stop current first.")


def main():
    tui = Go2RecorderTUI()
    try:
        tui.run()
    except KeyboardInterrupt:
        tui.log("Force shutdown by user.")
    finally:
        # Reset cursor and clear screen on exit
        sys.stdout.write("\033[?25h\033[2J\033[H")
        sys.stdout.flush()

if __name__ == "__main__":
    main()
