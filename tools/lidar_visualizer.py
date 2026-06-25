#!/usr/bin/env python3
# ==============================================================================
#  Unitree Go2 — Live LiDAR Visualizer for Lichtblick / Foxglove
#  Publishes a colourised PointCloud2 on /lidar/coloured and broadcasts
#  the required TF frames so Lichtblick can render a beautiful 3-D point cloud.
#  Also writes periodic .ply snapshots to LidarDaten/.
# ==============================================================================

import os
import sys
import time
import datetime
import threading
import struct
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header
import numpy as np

try:
    from tf2_ros import TransformBroadcaster
    from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
    from geometry_msgs.msg import TransformStamped
    TF2_AVAILABLE = True
except ImportError:
    TF2_AVAILABLE = False

# ── Paths ─────────────────────────────────────────────────────────────────────
BASE_DIR  = "/home/luc/RobVR/Github/Unitree go2"
LIDAR_DIR = os.path.join(BASE_DIR, "LidarDaten")
os.makedirs(LIDAR_DIR, exist_ok=True)

# ── Colour helpers ─────────────────────────────────────────────────────────────

def height_to_rgb(z: float, z_min: float = -0.5, z_max: float = 1.5):
    """Map height z → vivid HSV rainbow (red=low → violet=high)."""
    t = max(0.0, min(1.0, (z - z_min) / max(z_max - z_min, 1e-6)))
    # Hue: 0 (red) → 0.75 (violet)
    h = (1.0 - t) * 0.75
    # HSV → RGB (s=1, v=1)
    i = int(h * 6)
    f = h * 6 - i
    q = 1.0 - f
    mapping = [
        (1.0, f,   0.0),
        (q,   1.0, 0.0),
        (0.0, 1.0, f  ),
        (0.0, q,   1.0),
        (f,   0.0, 1.0),
        (1.0, 0.0, q  ),
    ]
    r, g, b = mapping[i % 6]
    return int(r * 255), int(g * 255), int(b * 255)


def pack_rgb(r: int, g: int, b: int) -> float:
    """Pack 3 bytes into a float32 for PointCloud2 RGB field."""
    packed = (r << 16) | (g << 8) | b
    return struct.unpack('f', struct.pack('I', packed))[0]


# ── ROS2 Node ─────────────────────────────────────────────────────────────────

class LidarVisualizerNode(Node):
    def __init__(self):
        super().__init__('go2_lidar_visualizer')

        best_effort = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )

        # Subscriber for raw Go2 point cloud (utlidar direct topic @ ~15 Hz)
        self.sub = self.create_subscription(
            PointCloud2, '/utlidar/cloud', self._cloud_cb, best_effort)

        # Also try /utlidar/cloud_deskewed (motion-corrected, same rate)
        self.sub2 = self.create_subscription(
            PointCloud2, '/utlidar/cloud_deskewed', self._cloud_cb, best_effort)

        # Publisher for colour-enhanced cloud (Lichtblick reads this)
        self.pub = self.create_publisher(
            PointCloud2, '/lidar/coloured', reliable)

        # Additional publishers for standard topics to ensure reliability
        self.pub_standard = self.create_publisher(
            PointCloud2, '/point_cloud2', reliable)
        self.pub_robot0 = self.create_publisher(
            PointCloud2, '/robot0/point_cloud2', reliable)

        # TF broadcaster so Lichtblick can place the cloud in the scene
        if TF2_AVAILABLE:
            self.tf_broadcaster = TransformBroadcaster(self)
            self.static_tf_broadcaster = StaticTransformBroadcaster(self)
            self._publish_static_transforms()
        else:
            self.tf_broadcaster = None
            self.static_tf_broadcaster = None
            self.get_logger().warn('tf2_ros not available – TF frames will NOT be published.')

        # State
        self._last_points = None
        self._lock = threading.Lock()
        self._msg_count = 0
        self._pts_per_msg = 0
        self._snapshot_interval = 30   # seconds between auto-snapshots
        self._last_snapshot = time.time()
        self._z_min =  9999.0
        self._z_max = -9999.0

        # Periodic TF broadcast (10 Hz) even when no cloud arrives
        # self.create_timer(0.1, self._broadcast_tf)

        self.get_logger().info('✅  LiDAR Visualizer ready.')
        self.get_logger().info('    Listening on /utlidar/cloud + /utlidar/cloud_deskewed')
        self.get_logger().info(f'    Coloured cloud → /lidar/coloured')
        self.get_logger().info(f'    Auto-snapshots  → {LIDAR_DIR}  (every {self._snapshot_interval}s)')

    # ── Callbacks ──────────────────────────────────────────────────────────────

    def _publish_static_transforms(self):
        """Publish static transform radar -> lidar_link to ensure compatibility."""
        if self.static_tf_broadcaster is None:
            return
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'radar'
        t.child_frame_id = 'lidar_link'
        t.transform.rotation.w = 1.0  # Identity transform
        self.static_tf_broadcaster.sendTransform(t)

    def _broadcast_tf(self):
        """Publish static identity transform: map → base_link → lidar_frame."""
        if self.tf_broadcaster is None:
            return
        now = self.get_clock().now().to_msg()

        def _make_tf(parent, child):
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.rotation.w = 1.0   # identity quaternion
            return t

        self.tf_broadcaster.sendTransform([
            _make_tf('map',       'odom'),
            _make_tf('odom',      'base_link'),
            _make_tf('base_link', 'lidar_link'),
        ])

    def _cloud_cb(self, msg: PointCloud2):
        """Receive raw cloud, colourise by height, republish + maybe snapshot."""
        try:
            raw = list(pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True))
            if not raw:
                return

            # read_points may return structured array elements — convert safely
            pts = np.array([(p[0], p[1], p[2]) for p in raw], dtype=np.float32)  # (N, 3)
            self._pts_per_msg = len(pts)
            self._msg_count += 1

            # Update global z-range with exponential smoothing
            z_lo = float(pts[:, 2].min())
            z_hi = float(pts[:, 2].max())
            self._z_min = min(self._z_min, z_lo) * 0.99 + z_lo * 0.01
            self._z_max = max(self._z_max, z_hi) * 0.99 + z_hi * 0.01

            # Build XYZRGB array
            coloured = []
            for x, y, z in pts:
                r, g, b = height_to_rgb(z, self._z_min, self._z_max)
                rgb = pack_rgb(r, g, b)
                coloured.append([x, y, z, rgb])

            # Build PointCloud2 message with XYZRGB fields
            fields = [
                PointField(name='x',   offset=0,  datatype=PointField.FLOAT32, count=1),
                PointField(name='y',   offset=4,  datatype=PointField.FLOAT32, count=1),
                PointField(name='z',   offset=8,  datatype=PointField.FLOAT32, count=1),
                PointField(name='rgb', offset=12, datatype=PointField.FLOAT32, count=1),
            ]
            header = Header()
            header.stamp = self.get_clock().now().to_msg()
            header.frame_id = 'radar'

            out_msg = pc2.create_cloud(header, fields, coloured)
            self.pub.publish(out_msg)
            self.pub_standard.publish(out_msg)
            self.pub_robot0.publish(out_msg)

            # Cache for snapshot
            with self._lock:
                self._last_points = pts.copy()

            # Auto-snapshot
            now = time.time()
            if now - self._last_snapshot >= self._snapshot_interval:
                self._last_snapshot = now
                threading.Thread(
                    target=self._save_snapshot,
                    args=(pts.copy(),),
                    daemon=True
                ).start()

        except Exception as e:
            self.get_logger().error(f'Cloud callback error: {e}')

    # ── Snapshot writer ────────────────────────────────────────────────────────

    def _save_snapshot(self, pts: np.ndarray):
        """Save a binary PLY snapshot of the current point cloud to LidarDaten/."""
        try:
            timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            path = os.path.join(LIDAR_DIR, f'lidar_{timestamp}.ply')
            header = (
                f'ply\n'
                f'format binary_little_endian 1.0\n'
                f'element vertex {len(pts)}\n'
                f'property float x\n'
                f'property float y\n'
                f'property float z\n'
                f'end_header\n'
            )
            with open(path, 'wb') as f:
                f.write(header.encode('ascii'))
                f.write(pts.astype(np.float32).tobytes())
            self.get_logger().info(f'📸 Snapshot saved: {os.path.basename(path)} ({len(pts):,} pts)')
        except Exception as e:
            self.get_logger().error(f'Snapshot save error: {e}')

    def save_snapshot_now(self):
        """Manually trigger a snapshot (called from stdin handler)."""
        with self._lock:
            pts = self._last_points.copy() if self._last_points is not None else None
        if pts is not None:
            self._save_snapshot(pts)
        else:
            print('⚠️  No point cloud received yet — cannot save snapshot.')


# ── Status printer (runs in main thread) ─────────────────────────────────────

def print_status(node: LidarVisualizerNode):
    status_line = (
        f'\r📡 LiDAR Visualizer | '
        f'msgs: {node._msg_count:6d} | '
        f'pts/msg: {node._pts_per_msg:6,} | '
        f'z-range: [{node._z_min:.2f} … {node._z_max:.2f}] m | '
        f'[S]=snapshot  [Q]=quit   '
    )
    sys.stdout.write(status_line)
    sys.stdout.flush()


# ── Main ───────────────────────────────────────────────────────────────────────

def main():
    print('=' * 70)
    print('  Unitree Go2 — Live LiDAR 3D Visualizer')
    print('  Colourised cloud: /lidar/coloured  (open in Lichtblick 3D panel)')
    print(f'  Auto-snapshots : {LIDAR_DIR}')
    print('=' * 70)
    print()

    rclpy.init()
    node = LidarVisualizerNode()

    # Spin in background thread so we can handle stdin
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    import termios, tty, select
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)

    try:
        tty.setcbreak(fd)
        print('Press [S] to save a manual snapshot, [Q] to quit.\n')
        while rclpy.ok():
            print_status(node)
            # Non-blocking key check
            if select.select([sys.stdin], [], [], 0.2)[0]:
                ch = sys.stdin.read(1).lower()
                if ch == 'q':
                    print('\n\n👋 Shutting down visualizer...')
                    break
                elif ch == 's':
                    print()
                    node.save_snapshot_now()
    except KeyboardInterrupt:
        print('\n\n👋 Interrupted by user.')
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)
        print('Done.')


if __name__ == '__main__':
    main()
