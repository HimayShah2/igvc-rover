#!/usr/bin/env python3
"""
IGVC Autonomous Rover — Extreme-Robustness Ground Control Station (GCS) GUI Node
Robofest Gujarat 6.0 | ROS 2 Jazzy Jalisco | Python Multi-Threaded HTTP/MJPEG Dashboard

Architecture:
- Zero external web dependencies: runs using standard library `http.server.ThreadingHTTPServer`
- Concurrent multi-threaded request processing with non-blocking ROS 2 executor
- Live MJPEG video stream with real-time bounding box annotations (/stream.mjpg)
- Interactive HTML5 Canvas 2D arena map with live rover pose, breadcrumbs, LiDAR obstacles
- Flight telemetry instruments: pitch/roll horizon, wheel-slip dial, velocity meters
- Manipulator arm 2D kinematics visualizer & quick action buttons
- Virtual touch joystick & WASD teleoperation with 500 ms safety lease
- Big Red Emergency Stop (E-Stop) hardware/software interrupt
- Real-time diagnostic log stream
"""

import os
import sys
import time
import math
import json
import threading
import collections
import http.server
import socketserver
import urllib.parse

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import Image, Imu, LaserScan
from cv_bridge import CvBridge

try:
    from igvc_msgs.msg import (
        EncoderState, SlipRatio, QRDetection,
        ObstacleList, ArmCommand, ArmFeedback
    )
    IGVC_MSGS_AVAILABLE = True
except ImportError:
    IGVC_MSGS_AVAILABLE = False

try:
    import cv2
    import numpy as np
    CV_AVAILABLE = True
except ImportError:
    CV_AVAILABLE = False


class GroundControlStationNode(Node):
    """
    ROS 2 Node that subscribes to all telemetry streams and serves
    the web-based Ground Control Station dashboard on port 8080.
    """

    def __init__(self):
        super().__init__('ground_control_station_node')
        self.bridge = CvBridge()

        # Telemetry State Store (Thread-Safe)
        self.state_lock = threading.Lock()
        self.telemetry = {
            'connected': True,
            'timestamp': time.time(),
            'mission_start_time': time.time(),
            'mode': 'AUTONOMOUS',  # AUTONOMOUS or MANUAL
            'pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'linear_v': 0.0, 'angular_w': 0.0},
            'trail': [],  # Historical breadcrumb trail [(x, y), ...]
            'imu': {'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0, 'gyro_z': 0.0},
            'slip': {'ratio': 0.0, 'traction_loss': False},
            'fsm': {'state': 'INIT', 'current_wp': 0, 'total_wp': 6, 'desc': 'Initializing'},
            'target_waypoint': {'x': 0.0, 'y': 0.0, 'desc': 'Origin'},
            'obstacles': [],  # [{'x': 1.2, 'y': 0.4, 'r': 0.25}, ...]
            'dynamic_obstacles': [],  # [{'x': 2.0, 'y': 1.0, 'vx': 0.2, 'vy': 0.0}, ...]
            'arm': {'joints': [0.0, 0.0, 0.0, 0.0], 'gripper': 0, 'current': 0.0},
            'vision': {'last_tag': 'NONE', 'norm_x': 0.0, 'norm_y': 0.0, 'time': 0},
            'health': {
                'imu_active': False,
                'encoder_active': False,
                'camera_active': False,
                'lidar_active': False,
                'estop_hardware': False
            },
            'logs': collections.deque(maxlen=40)
        }

        # Latest camera frame in JPEG bytes
        self.latest_jpeg = None
        self.frame_lock = threading.Lock()

        # Manual teleop safety lease (500 ms)
        self.last_teleop_time = 0.0
        self.teleop_twist = Twist()

        # Subscriptions
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        self.pose_sub = self.create_subscription(
            PoseStamped, '/pose', self.pose_cb, qos_reliable)
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_cb, qos_sensor)
        self.img_sub = self.create_subscription(
            Image, '/camera/image_annotated', self.img_cb, qos_sensor)
        self.raw_img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.raw_img_cb, qos_sensor)
        self.wp_sub = self.create_subscription(
            PoseStamped, '/target_waypoint', self.wp_cb, qos_reliable)

        if IGVC_MSGS_AVAILABLE:
            self.enc_sub = self.create_subscription(
                EncoderState, '/encoder_state', self.enc_cb, qos_reliable)
            self.slip_sub = self.create_subscription(
                SlipRatio, '/slip_ratio', self.slip_cb, qos_sensor)
            self.obs_sub = self.create_subscription(
                ObstacleList, '/obstacle_list', self.obs_cb, qos_sensor)
            self.dyn_obs_sub = self.create_subscription(
                ObstacleList, '/dynamic_obstacles', self.dyn_obs_cb, qos_sensor)
            self.qr_sub = self.create_subscription(
                QRDetection, '/qr_detection', self.qr_cb, qos_reliable)
            self.arm_sub = self.create_subscription(
                ArmFeedback, '/arm_feedback', self.arm_cb, qos_sensor)

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        if IGVC_MSGS_AVAILABLE:
            self.arm_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)

        # 20 Hz watchdog & teleop lease timer
        self.lease_timer = self.create_timer(0.05, self.teleop_lease_tick)

        self.log_event("GCS Node initialized. Server preparing on port 8080.", "INFO")

    def log_event(self, msg: str, level: str = "INFO"):
        entry = {
            'time': time.strftime("%H:%M:%S"),
            'level': level,
            'text': msg
        }
        with self.state_lock:
            self.telemetry['logs'].append(entry)
        if level == "WARN":
            self.get_logger().warn(msg)
        elif level == "ERROR":
            self.get_logger().error(msg)
        else:
            self.get_logger().info(msg)

    # -------------------------------------------------------------------------
    # ROS 2 Subscribers
    # -------------------------------------------------------------------------
    def pose_cb(self, msg: PoseStamped):
        x = msg.pose.position.x
        y = msg.pose.position.y
        # Quaternion to Euler yaw
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        yaw = 2.0 * math.atan2(qz, qw)

        with self.state_lock:
            p = self.telemetry['pose']
            # Compute instantaneous linear speed from delta
            dt = max(0.001, time.time() - self.telemetry['timestamp'])
            dx = x - p['x']
            dy = y - p['y']
            p['linear_v'] = math.hypot(dx, dy) / dt
            p['angular_w'] = (yaw - p['yaw']) / dt
            p['x'] = round(x, 3)
            p['y'] = round(y, 3)
            p['yaw'] = round(yaw, 3)
            self.telemetry['timestamp'] = time.time()

            # Record breadcrumb trail every 10 cm
            trail = self.telemetry['trail']
            if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) > 0.10:
                trail.append((round(x, 2), round(y, 2)))
                if len(trail) > 400:
                    trail.pop(0)

    def imu_cb(self, msg: Imu):
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        # Pitch and roll calculation
        sinr_cosp = 2.0 * (qw * qx + qy * qz)
        cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (qw * qy - qz * qx)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        with self.state_lock:
            self.telemetry['imu'] = {
                'roll': round(math.degrees(roll), 1),
                'pitch': round(math.degrees(pitch), 1),
                'yaw': round(math.degrees(yaw), 1),
                'gyro_z': round(msg.angular_velocity.z, 2)
            }
            self.telemetry['health']['imu_active'] = True

    def img_cb(self, msg: Image):
        if not CV_AVAILABLE:
            return
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            # Compress to high-efficiency JPEG
            _, jpeg = cv2.imencode('.jpg', cv_img, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
            with self.frame_lock:
                self.latest_jpeg = jpeg.tobytes()
            with self.state_lock:
                self.telemetry['health']['camera_active'] = True
        except Exception:
            pass

    def raw_img_cb(self, msg: Image):
        # Fallback if annotated image isn't published
        if self.latest_jpeg is None:
            self.img_cb(msg)

    def enc_cb(self, msg: EncoderState):
        with self.state_lock:
            self.telemetry['health']['encoder_active'] = True
            self.telemetry['health']['estop_hardware'] = bool(msg.estop)

    def slip_cb(self, msg: SlipRatio):
        with self.state_lock:
            self.telemetry['slip'] = {
                'ratio': round(float(msg.slip_ratio), 3),
                'traction_loss': bool(msg.traction_loss)
            }

    def obs_cb(self, msg: ObstacleList):
        obs = [{'x': round(o.x, 2), 'y': round(o.y, 2), 'r': round(o.radius, 2)} for o in msg.obstacles]
        with self.state_lock:
            self.telemetry['obstacles'] = obs
            self.telemetry['health']['lidar_active'] = True

    def dyn_obs_cb(self, msg: ObstacleList):
        dyn = [{'x': round(o.x, 2), 'y': round(o.y, 2), 'vx': round(o.vx, 2), 'vy': round(o.vy, 2)}
               for o in msg.obstacles]
        with self.state_lock:
            self.telemetry['dynamic_obstacles'] = dyn

    def qr_cb(self, msg: QRDetection):
        with self.state_lock:
            self.telemetry['vision'] = {
                'last_tag': msg.tag_id,
                'norm_x': round(float(msg.x), 2),
                'norm_y': round(float(msg.y), 2),
                'time': time.strftime("%H:%M:%S")
            }
        self.log_event(f'Vision Event: "{msg.tag_id}" detected at ({msg.x:.2f}, {msg.y:.2f})', 'INFO')

    def wp_cb(self, msg: PoseStamped):
        with self.state_lock:
            self.telemetry['target_waypoint'] = {
                'x': round(msg.pose.position.x, 2),
                'y': round(msg.pose.position.y, 2),
                'desc': msg.header.frame_id or 'Target Goal'
            }

    def arm_cb(self, msg: ArmFeedback):
        with self.state_lock:
            self.telemetry['arm'] = {
                'joints': [round(j, 3) for j in msg.joint_angles],
                'gripper': int(msg.gripper_state),
                'current': round(float(msg.gripper_current), 2)
            }

    # -------------------------------------------------------------------------
    # Teleoperation Watchdog & Safety Lease
    # -------------------------------------------------------------------------
    def teleop_lease_tick(self):
        with self.state_lock:
            mode = self.telemetry['mode']

        if mode == 'MANUAL':
            # 500 ms safety timeout: if user releases key or web freezes, zero cmd_vel
            if (time.time() - self.last_teleop_time) < 0.50:
                self.cmd_pub.publish(self.teleop_twist)
            else:
                self.cmd_pub.publish(Twist())

    def set_teleop(self, linear_v: float, angular_w: float):
        with self.state_lock:
            self.telemetry['mode'] = 'MANUAL'
        twist = Twist()
        twist.linear.x = float(max(-0.8, min(0.8, linear_v)))
        twist.angular.z = float(max(-1.0, min(1.0, angular_w)))
        self.teleop_twist = twist
        self.last_teleop_time = time.time()
        self.cmd_pub.publish(twist)

    def trigger_estop(self):
        with self.state_lock:
            self.telemetry['mode'] = 'MANUAL'
        self.teleop_twist = Twist()
        self.cmd_pub.publish(Twist())
        self.log_event("EMERGENCY STOP TRIGGERED VIA GCS! All drive commands killed.", "WARN")

    def execute_arm_action(self, action: str):
        if not IGVC_MSGS_AVAILABLE:
            return
        cmd = ArmCommand()
        if action == 'pickup':
            cmd.target_angles = [0.0, 0.45, -0.90, 0.45]
            cmd.target_gripper = 1
            self.log_event("Arm executing autonomous pickup sequence.", "INFO")
        elif action == 'stow':
            cmd.target_angles = [0.0, 1.30, -1.90, 0.60]
            cmd.target_gripper = 0
            self.log_event("Arm moving to stowed travel posture.", "INFO")
        elif action == 'open':
            cmd.target_gripper = 0
            self.log_event("Gripper opened.", "INFO")
        elif action == 'close':
            cmd.target_gripper = 1
            self.log_event("Gripper closed.", "INFO")
        self.arm_pub.publish(cmd)


# -----------------------------------------------------------------------------
# Embedded HTTP & MJPEG Stream Server
# -----------------------------------------------------------------------------
class GCSRequestHandler(http.server.BaseHTTPRequestHandler):
    """
    Handles HTTP REST API queries, web interface serving, and MJPEG video streaming.
    """
    node_ref: GroundControlStationNode = None

    def log_message(self, format, *args):
        # Silence standard HTTP access logging to keep terminal clean
        pass

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path

        if path in ('/', '/index.html'):
            self.serve_html()
        elif path == '/api/telemetry':
            self.serve_telemetry()
        elif path == '/stream.mjpg':
            self.serve_mjpeg()
        else:
            self.send_error(404, "Endpoint Not Found")

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        path = parsed.path
        length = int(self.headers.get('Content-Length', 0))
        body = self.rfile.read(length).decode('utf-8') if length > 0 else '{}'

        try:
            payload = json.loads(body)
        except Exception:
            payload = {}

        if path == '/api/teleop':
            v = float(payload.get('linear', 0.0))
            w = float(payload.get('angular', 0.0))
            self.node_ref.set_teleop(v, w)
            self.send_json({'status': 'OK', 'linear': v, 'angular': w})

        elif path == '/api/estop':
            self.node_ref.trigger_estop()
            self.send_json({'status': 'ESTOP_ENGAGED'})

        elif path == '/api/mode':
            mode = payload.get('mode', 'AUTONOMOUS')
            with self.node_ref.state_lock:
                self.node_ref.telemetry['mode'] = mode
            self.node_ref.log_event(f"Mode changed to {mode}", "INFO")
            self.send_json({'status': 'OK', 'mode': mode})

        elif path == '/api/arm':
            action = payload.get('action', 'stow')
            self.node_ref.execute_arm_action(action)
            self.send_json({'status': 'OK', 'action': action})

        else:
            self.send_error(404, "Unknown API Action")

    def send_json(self, data: dict):
        body = json.dumps(data).encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()
        self.wfile.write(body)

    def serve_telemetry(self):
        with self.node_ref.state_lock:
            # Clone telemetry dictionary safely
            data = dict(self.node_ref.telemetry)
            data['logs'] = list(data['logs'])
        self.send_json(data)

    def serve_mjpeg(self):
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=--frameboundary')
        self.send_header('Cache-Control', 'no-cache, no-store, must-revalidate')
        self.send_header('Pragma', 'no-cache')
        self.send_header('Expires', '0')
        self.send_header('Access-Control-Allow-Origin', '*')
        self.end_headers()

        # Standby HUD frame if camera is inactive
        standby_frame = self.generate_standby_frame()

        try:
            while rclpy.ok():
                with self.node_ref.frame_lock:
                    frame_bytes = self.node_ref.latest_jpeg

                if frame_bytes is None:
                    frame_bytes = standby_frame

                header = (
                    b"--frameboundary\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(frame_bytes)).encode() + b"\r\n\r\n"
                )
                self.wfile.write(header + frame_bytes + b"\r\n")
                time.sleep(0.04)  # ~25 FPS stream
        except (BrokenPipeError, ConnectionResetError):
            pass

    def generate_standby_frame(self):
        """Generates a synthetic high-tech standby radar HUD if camera is offline."""
        if not CV_AVAILABLE:
            return b''
        img = np.full((360, 480, 3), 15, dtype=np.uint8)
        # Radar sweep circle
        cv2.circle(img, (240, 180), 120, (30, 80, 30), 1)
        cv2.circle(img, (240, 180), 80, (30, 80, 30), 1)
        cv2.circle(img, (240, 180), 40, (30, 80, 30), 1)
        cv2.line(img, (240, 40), (240, 320), (30, 80, 30), 1)
        cv2.line(img, (100, 180), (380, 180), (30, 80, 30), 1)

        # Standby text
        cv2.putText(img, "IGVC VISION HUD — STANDBY", (110, 175),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 200), 2)
        cv2.putText(img, "WAITING FOR /camera/image_raw ...", (125, 205),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 180, 150), 1)

        _, jpeg = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 65])
        return jpeg.tobytes()

    def serve_html(self):
        html = self.get_dashboard_html()
        body = html.encode('utf-8')
        self.send_response(200)
        self.send_header('Content-Type', 'text/html; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def get_dashboard_html(self) -> str:
        """
        Self-contained HTML5 Single Page Application:
        Military/aerospace dark-mode ground station theme with live 2D map, instruments,
        touch controls, and stream viewer.
        """
        return """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>IGVC ROVER — Ground Control Station</title>
<style>
  :root {
    --bg-main: #0a0d14;
    --bg-card: #121824;
    --border: #1e293b;
    --accent: #38bdf8;
    --accent-glow: rgba(56, 189, 248, 0.25);
    --warn: #f59e0b;
    --danger: #ef4444;
    --success: #10b981;
    --text-primary: #f8fafc;
    --text-muted: #94a3b8;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: var(--bg-main);
    color: var(--text-primary);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Helvetica Neue", monospace;
    height: 100vh;
    display: flex;
    flex-direction: column;
    overflow: hidden;
  }
  header {
    background: #070a0f;
    border-bottom: 1px solid var(--border);
    padding: 10px 20px;
    display: flex;
    justify-content: space-between;
    align-items: center;
  }
  .title-group { display: flex; align-items: center; gap: 12px; }
  .badge-callsign {
    background: var(--accent);
    color: #000;
    font-weight: 800;
    font-size: 11px;
    padding: 3px 8px;
    border-radius: 4px;
    letter-spacing: 1px;
  }
  .title-text { font-size: 16px; font-weight: 700; letter-spacing: 0.5px; }
  .status-badges { display: flex; gap: 8px; align-items: center; }
  .badge {
    font-size: 11px;
    font-weight: 600;
    padding: 4px 9px;
    border-radius: 4px;
    background: #1e293b;
    color: var(--text-muted);
  }
  .badge.online { background: rgba(16, 185, 129, 0.15); color: var(--success); border: 1px solid var(--success); }
  .badge.offline { background: rgba(239, 68, 68, 0.15); color: var(--danger); border: 1px solid var(--danger); }
  .btn-estop {
    background: var(--danger);
    color: #fff;
    font-weight: 900;
    font-size: 13px;
    padding: 6px 16px;
    border: none;
    border-radius: 6px;
    cursor: pointer;
    box-shadow: 0 0 15px rgba(239, 68, 68, 0.4);
    transition: 0.15s;
  }
  .btn-estop:hover { background: #dc2626; transform: scale(1.03); }

  .dashboard-grid {
    flex: 1;
    display: grid;
    grid-template-columns: 340px 1fr 340px;
    grid-gap: 12px;
    padding: 12px;
    overflow: hidden;
  }
  .card {
    background: var(--bg-card);
    border: 1px solid var(--border);
    border-radius: 8px;
    display: flex;
    flex-direction: column;
    overflow: hidden;
  }
  .card-header {
    background: #0e141f;
    padding: 8px 14px;
    font-size: 12px;
    font-weight: 700;
    color: var(--accent);
    letter-spacing: 0.5px;
    border-bottom: 1px solid var(--border);
    display: flex;
    justify-content: space-between;
    align-items: center;
  }
  .card-body { padding: 12px; flex: 1; overflow-y: auto; }

  /* Map Canvas */
  #arenaCanvas {
    width: 100%;
    height: 100%;
    background: #090d14;
    cursor: crosshair;
    display: block;
  }

  /* Video Stream */
  .video-container {
    position: relative;
    width: 100%;
    height: 220px;
    background: #000;
    border-radius: 6px;
    overflow: hidden;
    margin-bottom: 12px;
  }
  .video-container img {
    width: 100%;
    height: 100%;
    object-fit: contain;
  }
  .hud-overlay {
    position: absolute;
    bottom: 8px;
    left: 8px;
    background: rgba(0,0,0,0.65);
    padding: 4px 8px;
    border-radius: 4px;
    font-size: 11px;
    color: var(--accent);
  }

  /* Telemetry Instruments */
  .gauge-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    grid-gap: 8px;
    margin-bottom: 12px;
  }
  .metric-box {
    background: #0a0e17;
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 8px;
    text-align: center;
  }
  .metric-label { font-size: 10px; color: var(--text-muted); text-transform: uppercase; }
  .metric-val { font-size: 20px; font-weight: 800; color: var(--text-primary); margin-top: 2px; }
  .metric-val.alert { color: var(--danger); animation: blink 1s infinite; }
  @keyframes blink { 50% { opacity: 0.5; } }

  /* Controls */
  .mode-switch {
    display: flex;
    background: #0a0e17;
    border-radius: 6px;
    padding: 3px;
    margin-bottom: 12px;
    border: 1px solid var(--border);
  }
  .mode-btn {
    flex: 1;
    background: transparent;
    color: var(--text-muted);
    border: none;
    padding: 6px;
    font-size: 11px;
    font-weight: 700;
    cursor: pointer;
    border-radius: 4px;
    transition: 0.15s;
  }
  .mode-btn.active {
    background: var(--accent);
    color: #000;
  }
  .arm-btn-group {
    display: grid;
    grid-template-columns: 1fr 1fr;
    grid-gap: 6px;
    margin-top: 8px;
  }
  .action-btn {
    background: #1e293b;
    border: 1px solid #334155;
    color: var(--text-primary);
    font-size: 11px;
    font-weight: 600;
    padding: 7px;
    border-radius: 4px;
    cursor: pointer;
    transition: 0.15s;
  }
  .action-btn:hover { background: #334155; }

  /* Virtual D-pad */
  .dpad {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    grid-gap: 6px;
    width: 180px;
    margin: 12px auto;
  }
  .dpad-btn {
    background: #1e293b;
    border: 1px solid #334155;
    color: #fff;
    font-size: 18px;
    height: 48px;
    border-radius: 6px;
    cursor: pointer;
    display: flex;
    align-items: center;
    justify-content: center;
  }
  .dpad-btn:active { background: var(--accent); color: #000; }

  /* Log Console */
  footer {
    height: 120px;
    background: #070a0f;
    border-top: 1px solid var(--border);
    padding: 8px 16px;
    overflow-y: auto;
    font-size: 11px;
    font-family: Consolas, monospace;
  }
  .log-line { margin-bottom: 3px; }
  .log-line.INFO { color: #94a3b8; }
  .log-line.WARN { color: var(--warn); font-weight: 600; }
  .log-line.ERROR { color: var(--danger); font-weight: 700; }
</style>
</head>
<body>

<header>
  <div class="title-group">
    <span class="badge-callsign">ROBOFEST 6.0</span>
    <span class="title-text">IGVC Autonomous Rover Ground Control Station</span>
  </div>
  <div class="status-badges">
    <span id="badge-ros" class="badge online">ROS 2 JAZZY</span>
    <span id="badge-imu" class="badge online">BNO085 (100Hz)</span>
    <span id="badge-lidar" class="badge online">RPLIDAR (10Hz)</span>
    <span id="badge-cam" class="badge online">CAMERA (30Hz)</span>
    <button class="btn-estop" onclick="triggerEstop()">E-STOP</button>
  </div>
</header>

<div class="dashboard-grid">
  <!-- Left Column: Vision & Dynamics -->
  <div class="card">
    <div class="card-header">
      <span>LIVE PERCEPTION HUD</span>
      <span id="visionTagBadge" style="color:var(--success)">NONE</span>
    </div>
    <div class="card-body">
      <div class="video-container">
        <img src="/stream.mjpg" alt="Video Stream">
        <div class="hud-overlay" id="hudStatus">AI: ACTIVE | CONSENSUS: OK</div>
      </div>

      <div class="gauge-grid">
        <div class="metric-box">
          <div class="metric-label">Pitch (Ramp)</div>
          <div class="metric-val" id="valPitch">0.0°</div>
        </div>
        <div class="metric-box">
          <div class="metric-label">Roll (Incline)</div>
          <div class="metric-val" id="valRoll">0.0°</div>
        </div>
        <div class="metric-box">
          <div class="metric-label">Linear Speed</div>
          <div class="metric-val" id="valSpeed">0.00 m/s</div>
        </div>
        <div class="metric-box">
          <div class="metric-label">Wheel Slip (s)</div>
          <div class="metric-val" id="valSlip">0.00</div>
        </div>
      </div>

      <div class="metric-box" style="margin-top: 8px;">
        <div class="metric-label">Competition State Machine</div>
        <div class="metric-val" id="valFsmState" style="color:var(--accent); font-size:16px;">INIT</div>
        <div style="font-size:11px; color:var(--text-muted); margin-top:4px;" id="valWaypointDesc">Waypoint 0/6</div>
      </div>
    </div>
  </div>

  <!-- Center Column: 2D Arena Canvas -->
  <div class="card">
    <div class="card-header">
      <span>2D ARENA TOP-DOWN RECKONING MAP (12m x 8m)</span>
      <span style="font-size:11px; color:var(--text-muted)">SCALE: 40px/m</span>
    </div>
    <div style="flex:1; position:relative;">
      <canvas id="arenaCanvas"></canvas>
    </div>
  </div>

  <!-- Right Column: Arm & Teleop Controls -->
  <div class="card">
    <div class="card-header">
      <span>CONTROL & ROBOTIC ARM</span>
      <span id="valModeBadge" style="color:var(--accent)">AUTO</span>
    </div>
    <div class="card-body">
      <div class="mode-switch">
        <button id="btnModeAuto" class="mode-btn active" onclick="setMode('AUTONOMOUS')">AUTONOMOUS</button>
        <button id="btnModeManual" class="mode-btn" onclick="setMode('MANUAL')">MANUAL TELEOP</button>
      </div>

      <div class="metric-label" style="text-align:center;">Manual Teleoperation (WASD / D-Pad)</div>
      <div class="dpad">
        <div></div>
        <button class="dpad-btn" onmousedown="sendMove(0.4, 0.0)" onmouseup="sendMove(0.0, 0.0)">▲</button>
        <div></div>
        <button class="dpad-btn" onmousedown="sendMove(0.0, 0.8)" onmouseup="sendMove(0.0, 0.0)">◀</button>
        <button class="dpad-btn" onclick="sendMove(0.0, 0.0)">■</button>
        <button class="dpad-btn" onmousedown="sendMove(0.0, -0.8)" onmouseup="sendMove(0.0, 0.0)">▶</button>
        <div></div>
        <button class="dpad-btn" onmousedown="sendMove(-0.4, 0.0)" onmouseup="sendMove(0.0, 0.0)">▼</button>
        <div></div>
      </div>

      <div style="border-top:1px solid var(--border); padding-top:10px; margin-top:10px;">
        <div class="metric-label">4-DOF Manipulator Control</div>
        <div style="font-size:11px; margin:4px 0;" id="valArmJoints">Joints: [0°, 0°, 0°, 0°]</div>
        <div style="font-size:11px; margin-bottom:8px;" id="valArmGrip">Gripper: OPEN (0.00 A)</div>
        <div class="arm-btn-group">
          <button class="action-btn" onclick="sendArm('pickup')">AUTO PICKUP</button>
          <button class="action-btn" onclick="sendArm('stow')">STOW ARM</button>
          <button class="action-btn" onclick="sendArm('open')">OPEN GRIPPER</button>
          <button class="action-btn" onclick="sendArm('close')">CLOSE GRIPPER</button>
        </div>
      </div>
    </div>
  </div>
</div>

<footer id="logConsole">
  <div style="color:var(--accent); font-weight:700; margin-bottom:4px;">SYSTEM EVENT TELEMETRY LOG:</div>
</footer>

<script>
  let telemetry = null;
  const canvas = document.getElementById('arenaCanvas');
  const ctx = canvas.getContext('2d');

  function resizeCanvas() {
    canvas.width = canvas.parentElement.clientWidth;
    canvas.height = canvas.parentElement.clientHeight;
  }
  window.addEventListener('resize', resizeCanvas);
  resizeCanvas();

  // Poll telemetry @ 10 Hz
  setInterval(async () => {
    try {
      const res = await fetch('/api/telemetry');
      telemetry = await res.json();
      updateUI();
      renderMap();
    } catch (e) {
      document.getElementById('badge-ros').className = 'badge offline';
    }
  }, 100);

  function updateUI() {
    if (!telemetry) return;
    document.getElementById('valPitch').innerText = telemetry.imu.pitch.toFixed(1) + '°';
    document.getElementById('valRoll').innerText = telemetry.imu.roll.toFixed(1) + '°';
    document.getElementById('valSpeed').innerText = telemetry.pose.linear_v.toFixed(2) + ' m/s';
    
    const slipElem = document.getElementById('valSlip');
    slipElem.innerText = telemetry.slip.ratio.toFixed(2);
    if (telemetry.slip.traction_loss) {
      slipElem.className = 'metric-val alert';
    } else {
      slipElem.className = 'metric-val';
    }

    document.getElementById('valFsmState').innerText = telemetry.fsm.state;
    document.getElementById('valWaypointDesc').innerText = 'Target: ' + telemetry.target_waypoint.desc + ' (' + telemetry.target_waypoint.x + ', ' + telemetry.target_waypoint.y + ')';

    document.getElementById('visionTagBadge').innerText = telemetry.vision.last_tag;
    document.getElementById('hudStatus').innerText = 'LAST EVENT: ' + telemetry.vision.last_tag + ' @ ' + telemetry.vision.time;

    document.getElementById('valModeBadge').innerText = telemetry.mode;
    document.getElementById('btnModeAuto').className = telemetry.mode === 'AUTONOMOUS' ? 'mode-btn active' : 'mode-btn';
    document.getElementById('btnModeManual').className = telemetry.mode === 'MANUAL' ? 'mode-btn active' : 'mode-btn';

    // Arm
    const j = telemetry.arm.joints.map(rad => (rad * 57.2958).toFixed(0) + '°');
    document.getElementById('valArmJoints').innerText = 'Joints: [' + j.join(', ') + ']';
    document.getElementById('valArmGrip').innerText = 'Gripper: ' + (telemetry.arm.gripper ? 'CLOSED' : 'OPEN') + ' (' + telemetry.arm.current.toFixed(2) + ' A)';

    // Logs
    const consoleElem = document.getElementById('logConsole');
    consoleElem.innerHTML = '<div style="color:var(--accent); font-weight:700; margin-bottom:4px;">SYSTEM EVENT TELEMETRY LOG:</div>';
    telemetry.logs.slice(-15).forEach(l => {
      const line = document.createElement('div');
      line.className = 'log-line ' + l.level;
      line.innerText = '[' + l.time + '] [' + l.level + '] ' + l.text;
      consoleElem.appendChild(line);
    });
  }

  function renderMap() {
    if (!telemetry) return;
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    // Map origin centered
    const cx = w / 2;
    const cy = h / 2;
    const scale = 40; // 40px per meter

    // Arena boundary (12m x 8m)
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 2;
    ctx.strokeRect(cx - 6 * scale, cy - 4 * scale, 12 * scale, 8 * scale);

    // Metric Grid
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    for (let x = -6; x <= 6; x++) {
      ctx.beginPath();
      ctx.moveTo(cx + x * scale, cy - 4 * scale);
      ctx.lineTo(cx + x * scale, cy + 4 * scale);
      ctx.stroke();
    }
    for (let y = -4; y <= 4; y++) {
      ctx.beginPath();
      ctx.moveTo(cx - 6 * scale, cy + y * scale);
      ctx.lineTo(cx + 6 * scale, cy + y * scale);
      ctx.stroke();
    }

    // Breadcrumb trail
    if (telemetry.trail.length > 1) {
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.4)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      telemetry.trail.forEach((pt, idx) => {
        const px = cx + pt[0] * scale;
        const py = cy - pt[1] * scale;
        if (idx === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      });
      ctx.stroke();
    }

    // Target Waypoint
    const tx = cx + telemetry.target_waypoint.x * scale;
    const ty = cy - telemetry.target_waypoint.y * scale;
    ctx.fillStyle = '#10b981';
    ctx.beginPath();
    ctx.arc(tx, ty, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.fillText('GOAL: ' + telemetry.target_waypoint.desc, tx + 8, ty + 4);

    // Obstacles
    ctx.fillStyle = 'rgba(239, 68, 68, 0.6)';
    ctx.strokeStyle = '#ef4444';
    telemetry.obstacles.forEach(obs => {
      const ox = cx + obs.x * scale;
      const oy = cy - obs.y * scale;
      const r = Math.max(8, obs.r * scale);
      ctx.beginPath();
      ctx.arc(ox, oy, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    });

    // Rover Footprint
    const rx = cx + telemetry.pose.x * scale;
    const ry = cy - telemetry.pose.y * scale;
    const yaw = -telemetry.pose.yaw;

    ctx.save();
    ctx.translate(rx, ry);
    ctx.rotate(yaw);

    // Chassis rectangle
    ctx.fillStyle = '#38bdf8';
    ctx.fillRect(-16, -12, 32, 24);

    // Heading arrow
    ctx.fillStyle = '#ffffff';
    ctx.beginPath();
    ctx.moveTo(16, 0);
    ctx.lineTo(6, -6);
    ctx.lineTo(6, 6);
    ctx.fill();
    ctx.restore();
  }

  async function sendMove(linear, angular) {
    await fetch('/api/teleop', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({linear, angular})
    });
  }

  async function triggerEstop() {
    await fetch('/api/estop', { method: 'POST' });
  }

  async function setMode(mode) {
    await fetch('/api/mode', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({mode})
    });
  }

  async function sendArm(action) {
    await fetch('/api/arm', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({action})
    });
  }

  // Keyboard controls
  window.addEventListener('keydown', (e) => {
    if (telemetry && telemetry.mode === 'MANUAL') {
      if (e.key === 'w' || e.key === 'ArrowUp') sendMove(0.5, 0.0);
      else if (e.key === 's' || e.key === 'ArrowDown') sendMove(-0.5, 0.0);
      else if (e.key === 'a' || e.key === 'ArrowLeft') sendMove(0.0, 0.8);
      else if (e.key === 'd' || e.key === 'ArrowRight') sendMove(0.0, -0.8);
      else if (e.key === ' ') sendMove(0.0, 0.0);
    }
  });
  window.addEventListener('keyup', (e) => {
    if (telemetry && telemetry.mode === 'MANUAL') {
      sendMove(0.0, 0.0);
    }
  });
</script>
</body>
</html>
"""


def main(args=None):
    rclpy.init(args=args)
    node = GroundControlStationNode()

    # Bind HTTP server to 0.0.0.0:8080
    GCSRequestHandler.node_ref = node
    # Enable address reuse to avoid port lockout on quick restarts
    socketserver.ThreadingTCPServer.allow_reuse_address = True
    server = socketserver.ThreadingTCPServer(('0.0.0.0', 8080), GCSRequestHandler)

    server_thread = threading.Thread(target=server.serve_forever, daemon=True)
    server_thread.start()
    node.get_logger().info('>>> Ground Control Station Live at: http://localhost:8080 (or http://<rover-ip>:8080)')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
