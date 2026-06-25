#!/usr/bin/env python3
# ==============================================================================
#  Unitree Go2 — Live Robot Data Server  v2
#  ─────────────────────────────────────────────────────────────────────────────
#  🌐  Dashboard:        http://localhost:5000/
#  📷  MJPEG Camera:     http://localhost:5000/stream/camera
#  🖼️  Single JPEG:      http://localhost:5000/stream/camera.jpg
#  📊  API Status:       http://localhost:5000/api/status
#  💾  PLY Download:     http://localhost:5000/api/snapshot
#  🔌  WebSocket:        ws://localhost:5001/
# ==============================================================================

import os, sys, time, json, math, base64, struct, datetime, threading
import numpy as np
import cv2
from flask import Flask, Response, jsonify, render_template_string, send_file

# ── ROS2 ─────────────────────────────────────────────────────────────────────
ROS_AVAILABLE = False
try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
    from sensor_msgs.msg import Image, PointCloud2, Imu
    from sensor_msgs_py import point_cloud2 as pc2
    from nav_msgs.msg import Odometry
    ROS_AVAILABLE = True
except ImportError:
    pass

# ── WebSocket ─────────────────────────────────────────────────────────────────
import asyncio, websockets as ws_lib

BASE_DIR  = "/home/luc/RobVR/Github/Unitree go2"
LIDAR_DIR = os.path.join(BASE_DIR, "LidarDaten")
HTTP_PORT = 5000
WS_PORT   = 5001

# ── Shared state ──────────────────────────────────────────────────────────────
state = {
    # camera
    "camera_frame_jpg": None,
    "camera_hz": 0.0,
    "camera_frame_count": 0,
    # lidar
    "lidar_hz": 0.0,
    "lidar_msg_count": 0,
    "lidar_pts": 0,
    "lidar_z_min": 0.0,
    "lidar_z_max": 0.0,
    # imu
    "imu_ax": 0.0, "imu_ay": 0.0, "imu_az": 0.0,
    "imu_gx": 0.0, "imu_gy": 0.0, "imu_gz": 0.0,
    "imu_hz": 0.0,
    # odom
    "odom_x": 0.0, "odom_y": 0.0, "odom_z": 0.0,
    "odom_vx": 0.0, "odom_vy": 0.0,
    "odom_hz": 0.0,
    # general
    "connected": False,
    "start_time": time.time(),
}
state_lock  = threading.Lock()
ws_clients: set = set()
ws_lock     = threading.Lock()

# ── Helpers ───────────────────────────────────────────────────────────────────

def _f(v):
    """Convert numpy scalar / float32 to plain Python float."""
    try:
        return float(v)
    except Exception:
        return 0.0

def _hz(times):
    if len(times) >= 2:
        dt = times[-1] - times[0]
        return round(len(times) / max(dt, 1e-3), 1)
    return 0.0

# ── ROS2 Node ─────────────────────────────────────────────────────────────────

class RobotDataNode(Node if ROS_AVAILABLE else object):
    def __init__(self):
        if not ROS_AVAILABLE:
            return
        super().__init__('robot_live_server')
        be = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=1)
        re = QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                        history=QoSHistoryPolicy.KEEP_LAST, depth=5)

        self.create_subscription(Image,       '/camera/image_raw',  self._cam_cb,   be)
        self.create_subscription(PointCloud2, '/lidar/coloured',    self._lidar_cb, be)
        self.create_subscription(Imu,         '/imu/data',          self._imu_cb,   be)
        self.create_subscription(Odometry,    '/odom',              self._odom_cb,  re)

        self._cam_t   = []
        self._lidar_t = []
        self._imu_t   = []
        self._odom_t  = []
        self.get_logger().info('🤖 Robot Live Server v2 ready')

    # ── Camera ─────────────────────────────────────────────────────────────────
    def _cam_cb(self, msg):
        try:
            h, w = msg.height, msg.width
            enc  = msg.encoding.lower()
            arr  = np.frombuffer(msg.data, dtype=np.uint8)
            if enc in ('rgb8',):
                arr = arr.reshape(h, w, 3)
                arr = cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
            elif enc == 'bgr8':
                arr = arr.reshape(h, w, 3)
            elif enc == 'mono8':
                arr = arr.reshape(h, w)
            else:
                c = len(msg.data) // (h * w)
                arr = arr.reshape(h, w, c)

            ok, buf = cv2.imencode('.jpg', arr, [cv2.IMWRITE_JPEG_QUALITY, 82])
            if not ok:
                return
            jpg = bytes(buf)
            now = time.time()
            self._cam_t.append(now)
            self._cam_t = self._cam_t[-30:]
            with state_lock:
                state['camera_frame_jpg']   = jpg
                state['camera_frame_count'] += 1
                state['camera_hz']          = _hz(self._cam_t)
                state['connected']          = True
            # broadcast to WS clients
            b64 = base64.b64encode(jpg).decode()
            self._ws_push(json.dumps({"type": "camera", "data": b64, "ts": now}))
        except Exception as e:
            self.get_logger().error(f'cam_cb: {e}')

    # ── LiDAR ─────────────────────────────────────────────────────────────────
    def _lidar_cb(self, msg):
        try:
            raw = pc2.read_points(msg, field_names=('x','y','z'), skip_nans=True)
            # read_points returns a structured array – convert via field stacking
            # to avoid cast errors from padding (itemsize 16 vs 12)
            raw = list(raw)
            if not raw:
                return
            pts = np.array([(float(p[0]), float(p[1]), float(p[2])) for p in raw], dtype=np.float32)
            if len(pts) == 0:
                return
            now = time.time()
            self._lidar_t.append(now)
            self._lidar_t = self._lidar_t[-30:]
            with state_lock:
                state['lidar_msg_count'] += 1
                state['lidar_pts']       = int(len(pts))
                state['lidar_z_min']     = round(_f(pts[:,2].min()), 3)
                state['lidar_z_max']     = round(_f(pts[:,2].max()), 3)
                state['lidar_hz']        = _hz(self._lidar_t)
        except Exception as e:
            self.get_logger().error(f'lidar_cb: {e}')

    # ── IMU ───────────────────────────────────────────────────────────────────
    def _imu_cb(self, msg):
        try:
            now = time.time()
            self._imu_t.append(now)
            self._imu_t = self._imu_t[-30:]
            with state_lock:
                state['imu_ax']  = round(_f(msg.linear_acceleration.x), 3)
                state['imu_ay']  = round(_f(msg.linear_acceleration.y), 3)
                state['imu_az']  = round(_f(msg.linear_acceleration.z), 3)
                state['imu_gx']  = round(_f(msg.angular_velocity.x), 3)
                state['imu_gy']  = round(_f(msg.angular_velocity.y), 3)
                state['imu_gz']  = round(_f(msg.angular_velocity.z), 3)
                state['imu_hz']  = _hz(self._imu_t)
        except Exception as e:
            self.get_logger().error(f'imu_cb: {e}')

    # ── Odometry ──────────────────────────────────────────────────────────────
    def _odom_cb(self, msg):
        try:
            now = time.time()
            self._odom_t.append(now)
            self._odom_t = self._odom_t[-30:]
            with state_lock:
                state['odom_x']  = round(_f(msg.pose.pose.position.x), 3)
                state['odom_y']  = round(_f(msg.pose.pose.position.y), 3)
                state['odom_z']  = round(_f(msg.pose.pose.position.z), 3)
                state['odom_vx'] = round(_f(msg.twist.twist.linear.x), 3)
                state['odom_vy'] = round(_f(msg.twist.twist.linear.y), 3)
                state['odom_hz'] = _hz(self._odom_t)
        except Exception as e:
            self.get_logger().error(f'odom_cb: {e}')

    # ── WS helper ─────────────────────────────────────────────────────────────
    def _ws_push(self, payload: str):
        with ws_lock:
            dead = set()
            for c in ws_clients:
                try:
                    lp = getattr(c, '_loop', None)
                    if lp and lp.is_running():
                        asyncio.run_coroutine_threadsafe(c.send(payload), lp)
                except Exception:
                    dead.add(c)
            for c in dead:
                ws_clients.discard(c)


# ── Placeholder JPEG ──────────────────────────────────────────────────────────
def _no_signal_jpg() -> bytes:
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    img[:] = (16, 20, 27)
    cv2.putText(img, 'Kein Kamera-Signal', (90, 220),
                cv2.FONT_HERSHEY_SIMPLEX, 1.2, (80, 100, 120), 2, cv2.LINE_AA)
    cv2.putText(img, 'Unitree Go2  |  RobVR', (130, 270),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (50, 70, 90),  1, cv2.LINE_AA)
    _, buf = cv2.imencode('.jpg', img)
    return bytes(buf)

NO_SIGNAL = _no_signal_jpg()

# ── Flask ─────────────────────────────────────────────────────────────────────
app = Flask(__name__)

# ─────────────────────────────────────────────────────────────────────────────
#   DASHBOARD HTML  (single-file, no external JS frameworks)
# ─────────────────────────────────────────────────────────────────────────────
DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="de">
<head>
  <meta charset="UTF-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>🤖 Unitree Go2 — Live Dashboard</title>
  <link href="https://fonts.googleapis.com/css2?family=Inter:wght@300;400;500;600;700&family=JetBrains+Mono:wght@400;500&display=swap" rel="stylesheet">
  <style>
    /* ── Design tokens ── */
    :root {
      --bg:      #080b10;
      --bg2:     #0d1117;
      --bg3:     #161c26;
      --border:  #1e2a3a;
      --cyan:    #00d4ff;
      --purple:  #8b5cf6;
      --green:   #10b981;
      --yellow:  #f59e0b;
      --red:     #ef4444;
      --text:    #e2e8f0;
      --muted:   #64748b;
      --r: 1rem;
    }
    *, *::before, *::after { box-sizing:border-box; margin:0; padding:0; }
    html, body { height:100%; overflow:hidden; background:var(--bg); color:var(--text);
                 font-family:'Inter',sans-serif; }

    /* ── Layout shell ── */
    body { display:grid; grid-template-rows:56px 1fr; }

    /* ── Top bar ── */
    header {
      display:flex; align-items:center; gap:1rem; padding:0 1.5rem;
      background:var(--bg2); border-bottom:1px solid var(--border);
      position:relative; z-index:10;
    }
    .logo { display:flex; align-items:center; gap:.5rem; font-weight:700; font-size:.95rem; white-space:nowrap; }
    .logo-icon { font-size:1.4rem; }

    /* ── View-mode tabs ── */
    .view-tabs {
      display:flex; gap:2px; background:var(--bg); border-radius:8px;
      padding:3px; margin:0 auto;
    }
    .tab {
      display:flex; align-items:center; gap:.4rem;
      padding:.35rem .9rem; border-radius:6px; border:none;
      background:transparent; color:var(--muted); font-size:.8rem; font-weight:500;
      cursor:pointer; transition:all .2s; white-space:nowrap;
    }
    .tab.active { background:var(--bg3); color:var(--text); box-shadow:0 1px 4px rgba(0,0,0,.4); }
    .tab:hover:not(.active) { color:var(--text); }
    .tab-icon { font-size:1rem; }

    /* ── Connection badge ── */
    .badge {
      display:flex; align-items:center; gap:.4rem; margin-left:auto;
      background:var(--bg3); border:1px solid var(--border);
      border-radius:9999px; padding:.3rem .8rem; font-size:.75rem; white-space:nowrap;
    }
    .dot { width:7px; height:7px; border-radius:50%; background:var(--red); flex-shrink:0; }
    .dot.on { background:var(--green); box-shadow:0 0 8px var(--green); animation:blink 2s infinite; }
    @keyframes blink { 0%,100%{opacity:1} 50%{opacity:.4} }

    /* ── Main content area ── */
    main { overflow:hidden; position:relative; }

    /* ── Panels: camera / sensors / split ── */
    .view { display:none; height:100%; width:100%; }
    .view.active { display:flex; }

    /* ── Camera view ── */
    #view-camera { flex-direction:column; }
    .cam-wrap {
      flex:1; background:#000; display:flex; align-items:center; justify-content:center;
      overflow:hidden; position:relative;
    }
    #camImg { max-width:100%; max-height:100%; object-fit:contain; display:block; }
    .cam-hud {
      position:absolute; bottom:0; left:0; right:0;
      background:linear-gradient(transparent,rgba(0,0,0,.75));
      display:flex; gap:.75rem; padding:1.25rem 1rem .6rem;
    }
    .pill {
      background:rgba(0,0,0,.55); border:1px solid rgba(255,255,255,.1);
      border-radius:9999px; padding:.2rem .65rem; font-size:.7rem;
      font-family:'JetBrains Mono',monospace; display:flex; align-items:center; gap:.35rem;
    }
    .pill.live { border-color:var(--red); color:var(--red); }
    .cam-bar {
      display:flex; gap:.5rem; padding:.6rem 1rem;
      background:var(--bg2); border-top:1px solid var(--border);
    }
    .btn {
      flex:1; padding:.55rem; border:1px solid var(--border); border-radius:7px;
      background:var(--bg3); color:var(--text); font-size:.78rem; font-weight:500;
      cursor:pointer; transition:all .2s; display:flex; align-items:center; justify-content:center; gap:.35rem;
    }
    .btn:hover { border-color:var(--cyan); color:var(--cyan); }
    .btn.accent { background:linear-gradient(135deg,var(--purple),var(--cyan)); border:none; color:#fff; }
    .btn.accent:hover { opacity:.88; transform:translateY(-1px); }

    /* ── Sensor view ── */
    #view-sensors {
      display:none; flex-direction:column; overflow-y:auto;
      background:var(--bg);
    }
    #view-sensors.active { display:flex; }
    .sensor-grid {
      display:grid;
      grid-template-columns: repeat(auto-fit,minmax(340px,1fr));
      gap:1px; background:var(--border);
      flex:1;
    }
    .sensor-card {
      background:var(--bg2); padding:1.25rem;
      display:flex; flex-direction:column; gap:.8rem;
    }
    .card-title {
      font-size:.75rem; font-weight:600; text-transform:uppercase;
      letter-spacing:.08em; color:var(--muted);
      display:flex; align-items:center; gap:.5rem;
    }
    .hz-tag {
      margin-left:auto; font-family:'JetBrains Mono',monospace; font-size:.7rem;
      color:var(--cyan); background:var(--bg3); border:1px solid var(--border);
      padding:.1rem .4rem; border-radius:4px;
    }

    /* Stat rows */
    .stat-row { display:grid; grid-template-columns:repeat(3,1fr); gap:1px; background:var(--border); border-radius:8px; overflow:hidden; }
    .stat-row.two { grid-template-columns:repeat(2,1fr); }
    .stat { background:var(--bg3); padding:.7rem .8rem; text-align:center; }
    .stat-label { font-size:.65rem; text-transform:uppercase; letter-spacing:.07em; color:var(--muted); margin-bottom:.3rem; }
    .stat-val { font-size:1.3rem; font-weight:700; font-family:'JetBrains Mono',monospace; }
    .c-cyan   { color:var(--cyan); }
    .c-green  { color:var(--green); }
    .c-yellow { color:var(--yellow); }
    .c-purple { color:var(--purple); }
    .c-red    { color:var(--red); }

    /* Canvas charts */
    canvas { width:100%; height:120px; display:block; border-radius:7px; background:var(--bg); }
    canvas.tall { height:160px; }

    /* IMU gauge row */
    .gauge-row { display:flex; gap:.5rem; }
    .gauge-wrap { flex:1; text-align:center; }
    .gauge-label { font-size:.65rem; color:var(--muted); margin-bottom:.3rem; text-transform:uppercase; letter-spacing:.06em; }
    .gauge-bar-bg { height:6px; background:var(--bg3); border-radius:3px; overflow:hidden; }
    .gauge-bar-fill { height:100%; border-radius:3px; transition:width .3s; }
    .gauge-val { font-size:.75rem; font-family:'JetBrains Mono',monospace; margin-top:.25rem; }

    /* ── Split view ── */
    #view-split {
      display:none; flex-direction:row;
    }
    #view-split.active { display:flex; }
    .split-divider {
      width:3px; background:var(--border); cursor:col-resize; flex-shrink:0;
      transition:background .2s; position:relative;
    }
    .split-divider:hover, .split-divider.dragging { background:var(--cyan); }
    .split-divider::after {
      content:'⋮'; position:absolute; top:50%; left:50%;
      transform:translate(-50%,-50%);
      color:var(--muted); font-size:1rem; line-height:1;
    }
    .split-left, .split-right {
      display:flex; flex-direction:column; overflow:hidden; min-width:200px;
    }
    .split-left  { flex:1.2; }
    .split-right { flex:1; overflow-y:auto; background:var(--bg); }

    .pane-header {
      padding:.5rem 1rem; background:var(--bg2); border-bottom:1px solid var(--border);
      font-size:.75rem; font-weight:600; text-transform:uppercase;
      letter-spacing:.07em; color:var(--muted); display:flex; align-items:center; gap:.5rem; flex-shrink:0;
    }

    /* sensors in split: compact */
    .split-right .sensor-grid { grid-template-columns:1fr; }
    .split-right .sensor-card { padding:.9rem; }
    .split-right canvas { height:90px; }

    /* ── Scrollbar ── */
    ::-webkit-scrollbar { width:4px; height:4px; }
    ::-webkit-scrollbar-track { background:var(--bg2); }
    ::-webkit-scrollbar-thumb { background:var(--border); border-radius:2px; }

    /* ── Toast ── */
    .toast {
      position:fixed; bottom:1.5rem; right:1.5rem;
      background:var(--green); color:#000; font-weight:600; font-size:.82rem;
      padding:.55rem 1.1rem; border-radius:8px;
      opacity:0; transform:translateY(8px); transition:all .25s;
      pointer-events:none; z-index:999;
    }
    .toast.show { opacity:1; transform:none; }
  </style>
</head>
<body>

<!-- ── Header ─────────────────────────────────────────────────────────────── -->
<header>
  <div class="logo">
    <span class="logo-icon">🤖</span>
    Go2 Live Dashboard
  </div>

  <div class="view-tabs" role="tablist">
    <button class="tab active" id="tab-camera"  onclick="setView('camera')"  role="tab">
      <span class="tab-icon">📷</span> Live Kamera
    </button>
    <button class="tab"        id="tab-sensors" onclick="setView('sensors')" role="tab">
      <span class="tab-icon">📡</span> Sensordaten
    </button>
    <button class="tab"        id="tab-split"   onclick="setView('split')"   role="tab">
      <span class="tab-icon">⊞</span> Split-Ansicht
    </button>
  </div>

  <div class="badge">
    <div class="dot" id="dot"></div>
    <span id="connLabel">Verbinde…</span>
  </div>
</header>

<!-- ── Main ───────────────────────────────────────────────────────────────── -->
<main>

  <!-- ── VIEW: Camera ─────────────────────────────────────────── -->
  <div class="view active" id="view-camera">
    <div class="cam-wrap">
      <img id="camImg" src="/stream/camera" alt="Camera">
      <div class="cam-hud">
        <span class="pill live">🔴 LIVE</span>
        <span class="pill" id="camHz-pill">-- Hz</span>
        <span class="pill" id="camFrames-pill">0 Frames</span>
        <span class="pill" id="uptime-pill">00:00:00</span>
      </div>
    </div>
    <div class="cam-bar">
      <button class="btn" onclick="screenshot()">📸 Screenshot</button>
      <button class="btn" id="pauseBtn" onclick="togglePause()">⏸ Pause</button>
      <button class="btn" onclick="window.open('/stream/camera','_blank')">🔗 Extern öffnen</button>
      <button class="btn accent" onclick="window.open('/api/snapshot')">💾 PLY Download</button>
    </div>
  </div>

  <!-- ── VIEW: Sensors ────────────────────────────────────────── -->
  <div class="view" id="view-sensors">
    <div class="sensor-grid">

      <!-- LiDAR card -->
      <div class="sensor-card">
        <div class="card-title">🌐 LiDAR Punktwolke <span class="hz-tag" id="s-lidar-hz">-- Hz</span></div>
        <div class="stat-row">
          <div class="stat"><div class="stat-label">Rate</div>  <div class="stat-val c-cyan"   id="s-l-hz">--</div></div>
          <div class="stat"><div class="stat-label">Punkte</div><div class="stat-val c-green"  id="s-l-pts">--</div></div>
          <div class="stat"><div class="stat-label">Msgs</div>  <div class="stat-val c-purple" id="s-l-msgs">--</div></div>
        </div>
        <div class="stat-row two">
          <div class="stat"><div class="stat-label">Z min</div><div class="stat-val c-yellow" id="s-l-zmin">--</div></div>
          <div class="stat"><div class="stat-label">Z max</div><div class="stat-val c-red"    id="s-l-zmax">--</div></div>
        </div>
        <canvas id="cvLidar" class="tall"></canvas>
      </div>

      <!-- IMU card -->
      <div class="sensor-card">
        <div class="card-title">📐 IMU <span class="hz-tag" id="s-imu-hz">-- Hz</span></div>
        <div class="stat-row">
          <div class="stat"><div class="stat-label">Acc X</div><div class="stat-val c-cyan"   id="s-ax">--</div></div>
          <div class="stat"><div class="stat-label">Acc Y</div><div class="stat-val c-green"  id="s-ay">--</div></div>
          <div class="stat"><div class="stat-label">Acc Z</div><div class="stat-val c-yellow" id="s-az">--</div></div>
        </div>
        <div class="stat-row">
          <div class="stat"><div class="stat-label">Gyro X</div><div class="stat-val c-cyan"   id="s-gx">--</div></div>
          <div class="stat"><div class="stat-label">Gyro Y</div><div class="stat-val c-green"  id="s-gy">--</div></div>
          <div class="stat"><div class="stat-label">Gyro Z</div><div class="stat-val c-yellow" id="s-gz">--</div></div>
        </div>
        <!-- acceleration gauge bars -->
        <div class="gauge-row" id="imuGauges">
          <div class="gauge-wrap">
            <div class="gauge-label">Acc X</div>
            <div class="gauge-bar-bg"><div class="gauge-bar-fill" id="gb-ax" style="background:var(--cyan);width:50%"></div></div>
            <div class="gauge-val c-cyan" id="gv-ax">0</div>
          </div>
          <div class="gauge-wrap">
            <div class="gauge-label">Acc Y</div>
            <div class="gauge-bar-bg"><div class="gauge-bar-fill" id="gb-ay" style="background:var(--green);width:50%"></div></div>
            <div class="gauge-val c-green" id="gv-ay">0</div>
          </div>
          <div class="gauge-wrap">
            <div class="gauge-label">Acc Z</div>
            <div class="gauge-bar-bg"><div class="gauge-bar-fill" id="gb-az" style="background:var(--yellow);width:50%"></div></div>
            <div class="gauge-val c-yellow" id="gv-az">0</div>
          </div>
        </div>
        <canvas id="cvImu"></canvas>
      </div>

      <!-- Odometry card -->
      <div class="sensor-card">
        <div class="card-title">📍 Odometrie <span class="hz-tag" id="s-odom-hz">-- Hz</span></div>
        <div class="stat-row">
          <div class="stat"><div class="stat-label">X (m)</div><div class="stat-val c-cyan"   id="s-ox">--</div></div>
          <div class="stat"><div class="stat-label">Y (m)</div><div class="stat-val c-green"  id="s-oy">--</div></div>
          <div class="stat"><div class="stat-label">Z (m)</div><div class="stat-val c-yellow" id="s-oz">--</div></div>
        </div>
        <div class="stat-row two">
          <div class="stat"><div class="stat-label">Vx (m/s)</div><div class="stat-val c-purple" id="s-vx">--</div></div>
          <div class="stat"><div class="stat-label">Vy (m/s)</div><div class="stat-val c-red"    id="s-vy">--</div></div>
        </div>
        <canvas id="cvOdom" class="tall"></canvas>
      </div>

      <!-- Camera info card (in sensor view) -->
      <div class="sensor-card">
        <div class="card-title">📷 Kamera <span class="hz-tag" id="s-cam-hz">-- Hz</span></div>
        <div class="stat-row two">
          <div class="stat"><div class="stat-label">FPS</div>     <div class="stat-val c-cyan"   id="s-c-hz">--</div></div>
          <div class="stat"><div class="stat-label">Frames</div>  <div class="stat-val c-green"  id="s-c-frames">--</div></div>
        </div>
        <canvas id="cvCam"></canvas>
        <div style="margin-top:.5rem; display:flex; gap:.5rem;">
          <button class="btn" onclick="screenshot()" style="flex:1">📸 Screenshot</button>
          <button class="btn" onclick="window.open('/stream/camera','_blank')" style="flex:1">🔗 MJPEG öffnen</button>
        </div>
      </div>

    </div>
  </div>

  <!-- ── VIEW: Split ──────────────────────────────────────────── -->
  <div class="view" id="view-split">

    <!-- Left: Camera -->
    <div class="split-left">
      <div class="pane-header">📷 Live Kamera <span class="hz-tag" id="sp-cam-hz" style="margin-left:auto">-- Hz</span></div>
      <div class="cam-wrap" style="flex:1">
        <img id="camImgSplit" src="/stream/camera" alt="Camera Split">
        <div class="cam-hud">
          <span class="pill live">🔴 LIVE</span>
          <span class="pill" id="sp-frames">0 Frames</span>
        </div>
      </div>
      <div class="cam-bar" style="padding:.4rem .7rem;">
        <button class="btn" onclick="screenshot()">📸</button>
        <button class="btn" onclick="window.open('/stream/camera','_blank')">🔗 Extern</button>
      </div>
    </div>

    <!-- Divider -->
    <div class="split-divider" id="divider"></div>

    <!-- Right: Sensors -->
    <div class="split-right">
      <div class="pane-header">📡 Sensordaten</div>
      <div class="sensor-grid">

        <div class="sensor-card">
          <div class="card-title">🌐 LiDAR <span class="hz-tag" id="sp-lidar-hz">-- Hz</span></div>
          <div class="stat-row">
            <div class="stat"><div class="stat-label">Hz</div>    <div class="stat-val c-cyan"   id="sp-l-hz">--</div></div>
            <div class="stat"><div class="stat-label">Punkte</div><div class="stat-val c-green"  id="sp-l-pts">--</div></div>
            <div class="stat"><div class="stat-label">Msgs</div>  <div class="stat-val c-purple" id="sp-l-msgs">--</div></div>
          </div>
          <canvas id="cvLidarSp"></canvas>
        </div>

        <div class="sensor-card">
          <div class="card-title">📐 IMU <span class="hz-tag" id="sp-imu-hz">-- Hz</span></div>
          <div class="stat-row">
            <div class="stat"><div class="stat-label">Acc X</div><div class="stat-val c-cyan"   id="sp-ax">--</div></div>
            <div class="stat"><div class="stat-label">Acc Y</div><div class="stat-val c-green"  id="sp-ay">--</div></div>
            <div class="stat"><div class="stat-label">Acc Z</div><div class="stat-val c-yellow" id="sp-az">--</div></div>
          </div>
          <canvas id="cvImuSp"></canvas>
        </div>

        <div class="sensor-card">
          <div class="card-title">📍 Odometrie <span class="hz-tag" id="sp-odom-hz">-- Hz</span></div>
          <div class="stat-row">
            <div class="stat"><div class="stat-label">X</div><div class="stat-val c-cyan"  id="sp-ox">--</div></div>
            <div class="stat"><div class="stat-label">Y</div><div class="stat-val c-green" id="sp-oy">--</div></div>
            <div class="stat"><div class="stat-label">Vx</div><div class="stat-val c-yellow" id="sp-vx">--</div></div>
          </div>
          <canvas id="cvOdomSp"></canvas>
        </div>

      </div>
    </div>
  </div>

</main>

<div class="toast" id="toast"></div>

<!-- ── Scripts ─────────────────────────────────────────────────────────────── -->
<script>
// ── State ───────────────────────────────────────────────────────────────────
const T = 80;   // history length for charts
let data = {
  lidar_hz: Array(T).fill(0),
  imu_ax: Array(T).fill(0), imu_ay: Array(T).fill(0), imu_az: Array(T).fill(0),
  odom_x: Array(T).fill(0), odom_y: Array(T).fill(0),
  cam_hz: Array(T).fill(0),
  lidar_pts: Array(T).fill(0),
};
let paused = false;
let startTime = Date.now();
let currentView = 'camera';

// ── View switcher ────────────────────────────────────────────────────────────
function setView(v) {
  document.querySelectorAll('.view').forEach(el => el.classList.remove('active'));
  document.querySelectorAll('.tab').forEach(el => el.classList.remove('active'));
  document.getElementById('view-' + v).classList.add('active');
  document.getElementById('tab-' + v).classList.add('active');
  currentView = v;
  // Reload camera streams when switching to ensure freshness
  if (v === 'camera' || v === 'split') {
    const ts = '?' + Date.now();
    const ci = document.getElementById('camImg');
    const cs = document.getElementById('camImgSplit');
    if (ci && !paused) ci.src = '/stream/camera' + ts;
    if (cs) cs.src = '/stream/camera' + ts;
  }
}

// ── Stream pause/resume ───────────────────────────────────────────────────────
function togglePause() {
  paused = !paused;
  const btn = document.getElementById('pauseBtn');
  const ci  = document.getElementById('camImg');
  if (paused) {
    ci.src = '/stream/camera.jpg?' + Date.now();
    btn.textContent = '▶ Fortsetzen';
  } else {
    ci.src = '/stream/camera?' + Date.now();
    btn.textContent = '⏸ Pause';
  }
}

// ── Screenshot ────────────────────────────────────────────────────────────────
async function screenshot() {
  const r = await fetch('/stream/camera.jpg');
  const b = await r.blob();
  const u = URL.createObjectURL(b);
  const a = document.createElement('a');
  a.href = u; a.download = 'go2_' + Date.now() + '.jpg';
  a.click(); URL.revokeObjectURL(u);
  showToast('📸 Screenshot gespeichert!');
}

// ── Toast ─────────────────────────────────────────────────────────────────────
function showToast(msg, color) {
  const t = document.getElementById('toast');
  t.textContent = msg;
  t.style.background = color || 'var(--green)';
  t.classList.add('show');
  setTimeout(() => t.classList.remove('show'), 2200);
}

// ── Uptime ────────────────────────────────────────────────────────────────────
function uptimeStr() {
  const s = Math.floor((Date.now() - startTime) / 1000);
  return [Math.floor(s/3600), Math.floor((s%3600)/60), s%60]
    .map(n => String(n).padStart(2,'0')).join(':');
}
setInterval(() => {
  const el = document.getElementById('uptime-pill');
  if (el) el.textContent = uptimeStr();
}, 1000);

// ── Push-append helper ────────────────────────────────────────────────────────
function push(arr, v) { arr.push(v); if (arr.length > T) arr.shift(); }

// ── Poll /api/status ──────────────────────────────────────────────────────────
async function poll() {
  try {
    const d = await fetch('/api/status').then(r => r.json());

    // ── connection badge
    const online = d.lidar_hz > 0 || d.camera_hz > 0;
    document.getElementById('dot').className       = 'dot' + (online ? ' on' : '');
    document.getElementById('connLabel').textContent = online ? 'Verbunden' : 'Kein Signal';

    // ── push history
    push(data.lidar_hz,  d.lidar_hz  || 0);
    push(data.cam_hz,    d.camera_hz || 0);
    push(data.lidar_pts, d.lidar_pts || 0);
    push(data.imu_ax,    d.imu_ax    || 0);
    push(data.imu_ay,    d.imu_ay    || 0);
    push(data.imu_az,    d.imu_az    || 0);
    push(data.odom_x,    d.odom_x    || 0);
    push(data.odom_y,    d.odom_y    || 0);

    // ── Camera pills
    setText('camHz-pill',    (d.camera_hz || '--') + ' Hz');
    setText('camFrames-pill', (d.camera_frame_count || 0) + ' Frames');

    // ── Sensor view: LiDAR
    setText('s-lidar-hz', (d.lidar_hz || '--') + ' Hz');
    setText('s-l-hz',    d.lidar_hz   || '--');
    setText('s-l-pts',   d.lidar_pts  ? d.lidar_pts.toLocaleString('de') : '--');
    setText('s-l-msgs',  d.lidar_msg_count || '--');
    setText('s-l-zmin',  d.lidar_z_min ?? '--');
    setText('s-l-zmax',  d.lidar_z_max ?? '--');

    // ── Sensor view: IMU
    setText('s-imu-hz', (d.imu_hz || '--') + ' Hz');
    setText('s-ax', d.imu_ax ?? '--'); setText('s-ay', d.imu_ay ?? '--'); setText('s-az', d.imu_az ?? '--');
    setText('s-gx', d.imu_gx ?? '--'); setText('s-gy', d.imu_gy ?? '--'); setText('s-gz', d.imu_gz ?? '--');

    // IMU gauge bars (map ±20 m/s² to 0-100%)
    setGauge('ax', d.imu_ax || 0, 20);
    setGauge('ay', d.imu_ay || 0, 20);
    setGauge('az', d.imu_az || 0, 20);

    // ── Sensor view: Odometry
    setText('s-odom-hz', (d.odom_hz || '--') + ' Hz');
    setText('s-ox', d.odom_x ?? '--'); setText('s-oy', d.odom_y ?? '--'); setText('s-oz', d.odom_z ?? '--');
    setText('s-vx', d.odom_vx ?? '--'); setText('s-vy', d.odom_vy ?? '--');

    // ── Sensor view: Camera
    setText('s-cam-hz',    (d.camera_hz || '--') + ' Hz');
    setText('s-c-hz',      d.camera_hz || '--');
    setText('s-c-frames',  d.camera_frame_count || '--');

    // ── Split view
    setText('sp-cam-hz',   (d.camera_hz || '--') + ' Hz');
    setText('sp-frames',   (d.camera_frame_count || 0) + ' Frames');
    setText('sp-lidar-hz', (d.lidar_hz || '--') + ' Hz');
    setText('sp-l-hz',     d.lidar_hz  || '--');
    setText('sp-l-pts',    d.lidar_pts ? d.lidar_pts.toLocaleString('de') : '--');
    setText('sp-l-msgs',   d.lidar_msg_count || '--');
    setText('sp-imu-hz',   (d.imu_hz || '--') + ' Hz');
    setText('sp-ax', d.imu_ax ?? '--'); setText('sp-ay', d.imu_ay ?? '--'); setText('sp-az', d.imu_az ?? '--');
    setText('sp-odom-hz', (d.odom_hz || '--') + ' Hz');
    setText('sp-ox', d.odom_x ?? '--'); setText('sp-oy', d.odom_y ?? '--'); setText('sp-vx', d.odom_vx ?? '--');

    // ── Draw charts
    drawLineChart('cvLidar',   data.lidar_hz,  'var(--cyan)',   'var(--purple)', 0,  20,  'Hz');
    drawLineChart('cvImu',     data.imu_az,    'var(--yellow)', null,           -15, 25,  'm/s²');
    drawLineChart('cvOdom',    data.odom_x,    'var(--cyan)',   null,           null,null,'m');
    drawLineChart('cvCam',     data.cam_hz,    'var(--green)',  null,           0,  30,   'Hz');
    drawLineChart('cvLidarSp', data.lidar_hz,  'var(--cyan)',   'var(--purple)', 0, 20,  'Hz');
    drawLineChart('cvImuSp',   data.imu_az,    'var(--yellow)', null,           -15,25,  'm/s²');
    drawLineChart('cvOdomSp',  data.odom_x,    'var(--cyan)',   null,           null,null,'m');

  } catch(e) { /* network error during reload */ }
}

function setText(id, v) {
  const el = document.getElementById(id);
  if (el) el.textContent = v;
}

function setGauge(key, value, max) {
  const pct = Math.min(100, Math.max(0, ((value + max) / (max * 2)) * 100));
  const bar = document.getElementById('gb-' + key);
  const val = document.getElementById('gv-' + key);
  if (bar) bar.style.width = pct.toFixed(1) + '%';
  if (val) val.textContent = value.toFixed(2);
}

// ── Line chart renderer ───────────────────────────────────────────────────────
function drawLineChart(id, arr, color, fillColor2, yMin, yMax, unit) {
  const canvas = document.getElementById(id);
  if (!canvas) return;
  const ctx = canvas.getContext('2d');
  const W = canvas.width  = canvas.offsetWidth  * devicePixelRatio;
  const H = canvas.height = canvas.offsetHeight * devicePixelRatio;
  ctx.clearRect(0,0,W,H);

  const lo  = yMin  !== null && yMin  !== undefined ? yMin  : Math.min(...arr);
  const hi  = yMax  !== null && yMax  !== undefined ? yMax  : Math.max(...arr);
  const span = hi - lo || 1;
  const toY = v => H - ((v - lo) / span) * (H - 16) - 8;
  const toX = i => (i / (arr.length - 1)) * W;

  // Grid lines
  ctx.strokeStyle = 'rgba(30,42,58,0.6)';
  ctx.lineWidth = 1;
  for (let i=0; i<=3; i++) {
    const y = (i/3)*H;
    ctx.beginPath(); ctx.moveTo(0,y); ctx.lineTo(W,y); ctx.stroke();
  }

  // Area fill
  const grad = ctx.createLinearGradient(0,0,0,H);
  grad.addColorStop(0, color.replace(')', ',0.35)').replace('var(--cyan)','rgba(0,212,255,0.35)')
                                                    .replace('var(--green)','rgba(16,185,129,0.35)')
                                                    .replace('var(--yellow)','rgba(245,158,11,0.35)')
                                                    .replace('var(--purple)','rgba(139,92,246,0.35)'));
  grad.addColorStop(1, 'rgba(0,0,0,0)');

  ctx.beginPath();
  arr.forEach((v,i) => i===0 ? ctx.moveTo(toX(i),toY(v)) : ctx.lineTo(toX(i),toY(v)));
  ctx.lineTo(W, H); ctx.lineTo(0, H); ctx.closePath();
  ctx.fillStyle = grad; ctx.fill();

  // Line
  ctx.beginPath();
  ctx.strokeStyle = color; ctx.lineWidth = 1.5 * devicePixelRatio;
  arr.forEach((v,i) => i===0 ? ctx.moveTo(toX(i),toY(v)) : ctx.lineTo(toX(i),toY(v)));
  ctx.stroke();

  // Latest value label
  const last = arr[arr.length-1];
  ctx.fillStyle = color; ctx.font = `${11*devicePixelRatio}px JetBrains Mono,monospace`;
  ctx.fillText(last.toFixed(1) + (unit ? ' '+unit : ''), 6, 14*devicePixelRatio);
}

// ── Splitter drag ─────────────────────────────────────────────────────────────
(function() {
  const divider = document.getElementById('divider');
  const left    = document.querySelector('.split-left');
  let dragging  = false;
  let startX, startW;

  divider.addEventListener('mousedown', e => {
    dragging = true; startX = e.clientX; startW = left.offsetWidth;
    divider.classList.add('dragging');
    document.body.style.cursor = 'col-resize'; document.body.style.userSelect = 'none';
  });
  document.addEventListener('mousemove', e => {
    if (!dragging) return;
    const dx = e.clientX - startX;
    const nw = Math.max(200, Math.min(window.innerWidth - 220, startW + dx));
    left.style.flex = 'none';
    left.style.width = nw + 'px';
  });
  document.addEventListener('mouseup', () => {
    if (!dragging) return;
    dragging = false;
    divider.classList.remove('dragging');
    document.body.style.cursor = ''; document.body.style.userSelect = '';
  });
})();

// ── Start ──────────────────────────────────────────────────────────────────────
setInterval(poll, 900);
poll();
</script>
</body>
</html>"""


# ── Flask routes ──────────────────────────────────────────────────────────────

@app.route('/')
def dashboard():
    return render_template_string(DASHBOARD_HTML)


@app.route('/stream/camera')
def stream_camera():
    def gen():
        while True:
            with state_lock:
                frame = state.get('camera_frame_jpg') or NO_SIGNAL
            yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
            time.sleep(0.04)
    return Response(gen(), mimetype='multipart/x-mixed-replace; boundary=frame',
                    headers={'Cache-Control': 'no-cache', 'Access-Control-Allow-Origin': '*'})


@app.route('/stream/camera.jpg')
def single_jpg():
    with state_lock:
        frame = state.get('camera_frame_jpg') or NO_SIGNAL
    return Response(frame, mimetype='image/jpeg',
                    headers={'Cache-Control': 'no-store', 'Access-Control-Allow-Origin': '*'})


@app.route('/api/status')
def api_status():
    with state_lock:
        s = {k: v for k, v in state.items() if k != 'camera_frame_jpg'}
    # convert everything to plain Python types (fixes float32 bug)
    safe = {}
    for k, v in s.items():
        try:
            safe[k] = float(v) if isinstance(v, (int, float)) else v
        except Exception:
            safe[k] = str(v)
    safe['uptime_s']     = round(time.time() - state.get('start_time', time.time()), 1)
    safe['ros_available'] = ROS_AVAILABLE
    return jsonify(safe)


@app.route('/api/snapshot')
def api_snapshot():
    if not os.path.isdir(LIDAR_DIR):
        return jsonify({'error': 'No snapshot dir'}), 404
    plys = sorted([f for f in os.listdir(LIDAR_DIR) if f.endswith('.ply')], reverse=True)
    if not plys:
        return jsonify({'error': 'No snapshots yet'}), 404
    return send_file(os.path.join(LIDAR_DIR, plys[0]), as_attachment=True)


# ── WebSocket ──────────────────────────────────────────────────────────────────

async def _ws_handler(websocket):
    with ws_lock:
        ws_clients.add(websocket)
    try:
        with state_lock:
            s = {k: float(v) if isinstance(v, (int, float)) else v
                 for k, v in state.items() if k != 'camera_frame_jpg'}
        await websocket.send(json.dumps({'type': 'status', 'data': s}))
        async for msg in websocket:
            if msg == 'ping':
                await websocket.send('pong')
    except ws_lib.exceptions.ConnectionClosed:
        pass
    finally:
        with ws_lock:
            ws_clients.discard(websocket)


async def _run_ws():
    async with ws_lib.serve(_ws_handler, '0.0.0.0', WS_PORT):
        print(f'🔌 WebSocket → ws://localhost:{WS_PORT}/')
        await asyncio.get_event_loop().create_future()


def _start_ws():
    loop = asyncio.new_event_loop()
    asyncio.set_event_loop(loop)
    loop.run_until_complete(_run_ws())


# ── ROS2 spin ──────────────────────────────────────────────────────────────────

def _start_ros():
    if not ROS_AVAILABLE:
        print('⚠️  rclpy not available — no ROS2 data')
        return
    try:
        rclpy.init()
        node = RobotDataNode()
        print('✅  ROS2 → camera + LiDAR + IMU + Odometry')
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()
    except Exception as e:
        print(f'❌  ROS2 error: {e}')


# ── Main ───────────────────────────────────────────────────────────────────────

if __name__ == '__main__':
    print('=' * 60)
    print('  Unitree Go2 — Live Robot Data Server  v2')
    print('=' * 60)
    print(f'  🌐  Dashboard  →  http://localhost:{HTTP_PORT}/')
    print(f'  📷  MJPEG      →  http://localhost:{HTTP_PORT}/stream/camera')
    print(f'  🔌  WebSocket  →  ws://localhost:{WS_PORT}/')
    print(f'  📊  API        →  http://localhost:{HTTP_PORT}/api/status')
    print('=' * 60)

    threading.Thread(target=_start_ros, daemon=True).start()
    threading.Thread(target=_start_ws,  daemon=True).start()
    time.sleep(1.2)

    print(f'\n🚀 HTTP server on port {HTTP_PORT}...\n')
    app.run(host='0.0.0.0', port=HTTP_PORT, threaded=True, debug=False, use_reloader=False)
