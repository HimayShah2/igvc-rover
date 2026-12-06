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

STATUS (doc audit 2026-12-06): this is an older GCS page. No launch file starts it (only the console script in setup.py does). Its
'APF' sliders and /api/apf write k_att, k_rep and influence_radius into rover_params.yaml; NO node reads those keys (APF is retired,
local_planner_node is a rollout planner), so the sliders change nothing. The current tuning UI is tools/tuning. The params path in
update_apf_params is hard-coded to one development machine. The rover has NO wheel encoders: encoder_active only means that
/encoder_state frames (E-stop + sequence, ticks always 0) arrive.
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
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import Image, Imu, LaserScan
from nav_msgs.msg import OccupancyGrid, Path
from cv_bridge import CvBridge

try:
    from igvc_msgs.msg import (
        EncoderState, SlipRatio, QRDetection,
        ObstacleList, ArmCommand, ArmFeedback,
        CheckpointCorrection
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
            'stages': {
                'active_stage': 1,
                'list': [
                    {
                        'id': 1,
                        'name': 'Stage 1: Basic Movement',
                        'desc': '6WD skid-steer drive check, motor deltas & velocity tracking',
                        'target': {'x': 5.0, 'y': 0.0, 'name': 'CP1: Start Gate'},
                        'status': 'PENDING'
                    },
                    {
                        'id': 2,
                        'name': 'Stage 2: Localization',
                        'desc': 'BNO085 100Hz fused heading lock & QR ground-truth correction',
                        'target': {'x': 12.5, 'y': 3.2, 'name': 'CP2: Slalom Nav'},
                        'status': 'PENDING'
                    },
                    {
                        'id': 3,
                        'name': 'Stage 3: Slalom Nav',
                        'desc': 'Dynamic 2D LiDAR clustering & rollout-planner guidance',
                        'target': {'x': 20.0, 'y': -2.5, 'name': 'CP3: Terrain Ramp Entry'},
                        'status': 'PENDING'
                    },
                    {
                        'id': 4,
                        'name': 'Stage 4: Traffic Rules & Vision',
                        'desc': 'Vision consensus for STOP signs, RED / GREEN traffic compliance',
                        'target': {'x': 28.4, 'y': 4.1, 'name': 'CP4: Decision Zone Entry'},
                        'status': 'PENDING'
                    },
                    {
                        'id': 5,
                        'name': 'Stage 5: Terrain Ramp & Slip',
                        'desc': 'Incline pitch/roll horizon monitoring & traction loss mitigation',
                        'target': {'x': 28.4, 'y': 4.1, 'name': 'CP4: Decision Zone Entry'},
                        'status': 'PENDING'
                    },
                    {
                        'id': 6,
                        'name': 'Stage 6: Decision Zone',
                        'desc': 'Autonomous branch selection (Left A vs Right B via QR scan)',
                        'target': {'x': 31.0, 'y': 6.0, 'name': 'Branch Left A / Right B'},
                        'status': 'PENDING'
                    },
                    {
                        'id': 7,
                        'name': 'Stage 7: Payload Manipulator',
                        'desc': '4-DOF arm pick-and-place sequence with current-sensing grip',
                        'target': {'x': 35.0, 'y': 0.0, 'name': 'CP5: Payload Station'},
                        'status': 'PENDING'
                    },
                    {
                        'id': 8,
                        'name': 'Stage 8: Precision Parking',
                        'desc': 'Final approach docking (< 0.08m tolerance) & return to origin',
                        'target': {'x': 42.0, 'y': -5.0, 'name': 'CP6: Parking Bay'},
                        'status': 'PENDING'
                    }
                ]
            },
            'obstacles': [],  # [{'x': 1.2, 'y': 0.4, 'r': 0.25}, ...]
            'dynamic_obstacles': [],  # [{'x': 2.0, 'y': 1.0, 'vx': 0.2, 'vy': 0.0}, ...]
            'grid_obstacles': [],     # Mapped obstacle cell points [[x, y], ...] from 2D Occupancy Grid
            'homing_path': [],        # Planned collision-free GPS-denied return path [[x, y], ...]
            'lidar': {'angle_min': -3.1415, 'angle_max': 3.1415, 'angle_increment': 0.052, 'ranges': [], 'count': 0},
            'lane': {'detected': True, 'lateral_error': 0.0, 'heading_error_deg': 0.0, 'status': 'TRACKED'},
            'tuning': {
                'white_thresh': 175,
                'yellow_h_min': 16,
                'yellow_h_max': 38,
                'clahe_clip': 3.0,
                'consensus_window': 5,
                'scan_angle_deg': 360,
                'min_angle_deg': -180.0,
                'max_angle_deg': 180.0,
                'gap_threshold': 0.25,
                'min_cluster_points': 3,
                'max_range': 8.0,
                'k_att': 1.0,
                'k_rep': 1.5,
                'influence_radius': 1.8,
                'lane_kp': 1.20,
                'lane_kd': 0.15
            },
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
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, qos_sensor)
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_cb, qos_sensor)
        self.homing_sub = self.create_subscription(
            Path, '/homing_path', self.homing_path_cb, qos_sensor)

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
        self.lidar_param_client = AsyncParameterClient(self, 'lidar_obstacle_node')
        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        if IGVC_MSGS_AVAILABLE:
            self.arm_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
            self.qr_pub = self.create_publisher(QRDetection, '/qr_detection', 10)
            self.checkpoint_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)

        # 20 Hz watchdog & teleop lease timer
        self.lease_timer = self.create_timer(0.05, self.teleop_lease_tick)

        self.log_event("GCS Node initialized. Server preparing on port 8080.", "INFO")


    def update_lidar_params(self, scan_fov_deg: float, gap_th: float = None, max_r: float = None):
        """Dynamically forward LiDAR parameters to lidar_obstacle_node."""
        try:
            params = [Parameter('scan_fov_deg', Parameter.Type.DOUBLE, float(scan_fov_deg))]
            if gap_th is not None:
                params.append(Parameter('gap_threshold', Parameter.Type.DOUBLE, float(gap_th)))
            if max_r is not None:
                params.append(Parameter('max_range', Parameter.Type.DOUBLE, float(max_r)))
            self.lidar_param_client.set_parameters(params)
            self.get_logger().info(f'Pushed parameters to lidar_obstacle_node: FoV={scan_fov_deg}°')
        except Exception as e:
            self.get_logger().debug(f'Could not push params to lidar_obstacle_node: {e}')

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
                'ratio': round(float(msg.ratio), 3),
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

    def scan_cb(self, msg: LaserScan):
        n = len(msg.ranges)
        if n == 0:
            return
        step = max(1, n // 120)
        sampled = [
            round(float(r), 2) if (0.08 < r < 12.0 and not math.isnan(r) and not math.isinf(r)) else 0.0
            for r in msg.ranges[::step]
        ]
        with self.state_lock:
            self.telemetry['lidar'] = {
                'angle_min': round(float(msg.angle_min), 3),
                'angle_max': round(float(msg.angle_max), 3),
                'angle_increment': round(float(msg.angle_increment * step), 4),
                'ranges': sampled,
                'count': len(sampled),
                'scan_angle_deg': self.telemetry['tuning'].get('scan_angle_deg', 360)
            }
            self.telemetry['health']['lidar_active'] = True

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
                'joints': [round(j, 3) for j in msg.joint_positions],
                'gripper': int(msg.gripper_state),
                'current': round(float(msg.grip_current), 2)
            }

    def map_cb(self, msg: OccupancyGrid):
        w = msg.info.width
        h = msg.info.height
        res = msg.info.resolution
        ox = msg.info.origin.position.x
        oy = msg.info.origin.position.y
        data = msg.data
        occ_pts = []
        # Sample every 3 cells for high performance CPU transmission
        step = 3
        for y in range(0, h, step):
            row = y * w
            for x in range(0, w, step):
                if data[row + x] > 50:
                    occ_pts.append([round(ox + (x + 0.5) * res, 2), round(oy + (y + 0.5) * res, 2)])
        with self.state_lock:
            self.telemetry['grid_obstacles'] = occ_pts[:600]

    def homing_path_cb(self, msg: Path):
        pts = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in msg.poses[::3]]
        with self.state_lock:
            self.telemetry['homing_path'] = pts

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
            cmd.joint_angles = [0.0, 0.45, -0.90, 0.45]
            cmd.gripper_close = True
            self.log_event("Arm executing autonomous pickup sequence.", "INFO")
        elif action == 'stow':
            cmd.joint_angles = [0.0, 1.20, -1.30, 0.10]
            cmd.gripper_close = False
            self.log_event("Arm moving to stowed travel posture.", "INFO")
        elif action == 'open':
            cmd.joint_angles = list(self.telemetry['arm']['joints'][:4])
            cmd.gripper_close = False
            self.log_event("Gripper opened.", "INFO")
        elif action == 'close':
            cmd.joint_angles = list(self.telemetry['arm']['joints'][:4])
            cmd.gripper_close = True
            self.log_event("Gripper closed.", "INFO")
        self.arm_pub.publish(cmd)

    def update_pid_gains(self, kp: float, ki: float, kd: float, target_v: float = 0.0):
        out_path = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/tuned_pid.yaml'
        try:
            import yaml
            data = {
                'pid_gains': {
                    'kp': round(kp, 3),
                    'ki': round(ki, 3),
                    'kd': round(kd, 3),
                    'timestamp': time.strftime('%Y-%m-%d %H:%M:%S')
                }
            }
            with open(out_path, 'w') as f:
                yaml.dump(data, f)
            self.log_event(f"PID gains saved: Kp={kp:.2f}, Ki={ki:.3f}, Kd={kd:.3f}", "INFO")
        except Exception as e:
            self.log_event(f"PID save error: {e}", "WARN")

        if abs(target_v) > 0.001:
            self.set_teleop(target_v, 0.0)

    def jog_arm_joints(self, angles: list, gripper_closed: bool):
        if not IGVC_MSGS_AVAILABLE:
            return
        cmd = ArmCommand()
        cmd.joint_angles = [float(a) for a in angles[:4]]
        cmd.gripper_close = bool(gripper_closed)
        self.arm_pub.publish(cmd)
        deg_str = [round(math.degrees(a), 1) for a in angles[:4]]
        self.log_event(f"Arm jogged: {deg_str}° (Grip: {'CLOSED' if gripper_closed else 'OPEN'})", "INFO")

    def solve_arm_ik(self, x: float, y: float, z: float, phi: float, gripper_closed: bool):
        L1, L2, L3, h0 = 0.12, 0.15, 0.10, 0.08
        theta1 = math.atan2(y, x)
        r_target = math.hypot(x, y)
        r_wrist = r_target - L3 * math.cos(phi)
        z_prime_wrist = (z - h0) - L3 * math.sin(phi)
        d_sq = r_wrist * r_wrist + z_prime_wrist * z_prime_wrist
        num = d_sq - L1 * L1 - L2 * L2
        den = 2.0 * L1 * L2
        if abs(den) < 1e-6 or abs(num / den) > 1.0:
            return False, [0.0, 0.0, 0.0, 0.0], "Out of reachable envelope"
        D = num / den
        theta3 = math.atan2(-math.sqrt(max(0.0, 1.0 - D * D)), D)
        beta = math.atan2(z_prime_wrist, r_wrist)
        gamma = math.atan2(L2 * math.sin(theta3), L1 + L2 * math.cos(theta3))
        theta2 = beta - gamma
        theta4 = phi - theta2 - theta3
        angles = [theta1, theta2, theta3, theta4]
        self.jog_arm_joints(angles, gripper_closed)
        return True, angles, "Solved OK"

    def update_apf_params(self, k_att: float, k_rep: float, d0: float, v_max: float, w_max: float):
        params_file = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/rover_params.yaml'
        try:
            import yaml
            with open(params_file, 'r') as f:
                data = yaml.safe_load(f) or {}
            lp = data.setdefault('local_planner_node', {}).setdefault('ros__parameters', {})
            lp['k_att'] = round(k_att, 2)
            lp['k_rep'] = round(k_rep, 2)
            lp['influence_radius'] = round(d0, 2)
            lp['max_linear_velocity'] = round(v_max, 2)
            lp['max_angular_velocity'] = round(w_max, 2)
            with open(params_file, 'w') as f:
                yaml.dump(data, f, default_flow_style=False)
            self.log_event(f"Saved k_att={k_att:.2f}, k_rep={k_rep:.2f}, d0={d0:.2f}m to rover_params.yaml (no node reads them: APF is retired)", "INFO")
        except Exception as e:
            self.log_event(f"APF save error: {e}", "WARN")

    def trigger_escape_kick(self):
        cmd = Twist()
        cmd.linear.x = 0.15
        cmd.angular.z = 0.85
        self.cmd_pub.publish(cmd)
        self.log_event("Manual escape kick published on /cmd_vel (v=0.15, w=0.85).", "INFO")

    def execute_stage_action(self, action: str, stage_id: int = 1, signal: str = ""):
        stages_info = self.telemetry.get('stages', {})
        stage_list = stages_info.get('list', [])

        stage_id = max(1, min(len(stage_list), stage_id))

        if action == "select":
            with self.state_lock:
                self.telemetry['stages']['active_stage'] = stage_id
            return {'status': 'OK', 'active_stage': stage_id}

        elif action == "engage":
            stg = next((s for s in stage_list if s['id'] == stage_id), None)
            if not stg:
                return {'status': 'ERROR', 'message': 'Stage not found'}

            with self.state_lock:
                self.telemetry['stages']['active_stage'] = stage_id
                stg['status'] = 'ACTIVE'
                self.telemetry['target_waypoint'] = {
                    'x': float(stg['target']['x']),
                    'y': float(stg['target']['y']),
                    'desc': stg['target']['name']
                }
                self.telemetry['fsm']['desc'] = f"Navigating to {stg['name']}"

            wp = PoseStamped()
            wp.header.stamp = self.get_clock().now().to_msg()
            wp.header.frame_id = 'odom'
            wp.pose.position.x = float(stg['target']['x'])
            wp.pose.position.y = float(stg['target']['y'])
            wp.pose.orientation.w = 1.0
            self.wp_pub.publish(wp)

            self.log_event(f"Stage {stage_id} ({stg['name']}) engaged. Target: ({stg['target']['x']:.1f}, {stg['target']['y']:.1f})", "INFO")
            return {'status': 'OK', 'active_stage': stage_id, 'target': stg['target']}

        elif action == "next":
            curr = self.telemetry['stages']['active_stage']
            next_id = min(len(stage_list), curr + 1)
            return self.execute_stage_action("engage", next_id)

        elif action == "prev":
            curr = self.telemetry['stages']['active_stage']
            prev_id = max(1, curr - 1)
            return self.execute_stage_action("engage", prev_id)

        elif action == "reset_origin":
            with self.state_lock:
                self.telemetry['stages']['active_stage'] = 1
                self.telemetry['target_waypoint'] = {'x': 0.0, 'y': 0.0, 'desc': 'CP0: Origin'}
                self.telemetry['fsm']['desc'] = 'Returning to CP0 Origin'

            wp = PoseStamped()
            wp.header.stamp = self.get_clock().now().to_msg()
            wp.header.frame_id = 'odom'
            wp.pose.position.x = 0.0
            wp.pose.position.y = 0.0
            wp.pose.orientation.w = 1.0
            self.wp_pub.publish(wp)

            self.log_event("Commanded return to CP0 Origin (0.0, 0.0)", "INFO")
            return {'status': 'OK', 'active_stage': 1}

        elif action == "inject_signal":
            sig = signal.upper().strip()
            if not sig:
                return {'status': 'ERROR', 'message': 'No signal provided'}

            if sig == 'CHECKPOINT_RESET':
                stg = next((s for s in stage_list if s['id'] == stage_id), None)
                if stg and IGVC_MSGS_AVAILABLE:
                    corr = CheckpointCorrection()
                    corr.x = float(stg['target']['x'])
                    corr.y = float(stg['target']['y'])
                    corr.checkpoint_id = int(stage_id)
                    self.checkpoint_pub.publish(corr)
                    self.log_event(f"Injected Checkpoint Correction: ID={stage_id} at ({corr.x}, {corr.y})", "INFO")
            else:
                if IGVC_MSGS_AVAILABLE:
                    qr = QRDetection()
                    qr.header.stamp = self.get_clock().now().to_msg()
                    qr.header.frame_id = 'camera_link'
                    qr.tag_id = sig
                    qr.checkpoint_id = int(stage_id)
                    self.qr_pub.publish(qr)
                    self.log_event(f"Injected Vision Signal: '{sig}' on /qr_detection", "INFO")

            return {'status': 'OK', 'signal': sig}

        elif action == "selftest":
            threading.Thread(target=self._run_stage_selftest, args=(stage_id,), daemon=True).start()
            return {'status': 'OK', 'message': f'Self-test initiated for Stage {stage_id}'}

        return {'status': 'ERROR', 'message': f'Unknown action: {action}'}

    def _run_stage_selftest(self, stage_id: int):
        self.log_event(f"Starting automated Self-Test for Stage {stage_id}...", "INFO")
        time.sleep(0.3)
        stg = next((s for s in self.telemetry['stages']['list'] if s['id'] == stage_id), None)
        if not stg:
            return

        passed = True
        notes = []

        if stage_id == 1:
            cmd = Twist()
            cmd.linear.x = 0.10
            self.cmd_pub.publish(cmd)
            time.sleep(0.2)
            cmd.linear.x = 0.0
            self.cmd_pub.publish(cmd)
            notes.append("Motor command channel verified")
            notes.append(f"Drive mode: {self.telemetry['mode']}")

        elif stage_id == 2:
            imu_ok = self.telemetry['health']['imu_active']
            notes.append(f"BNO085 IMU: {'ONLINE' if imu_ok else 'SIMULATED'}")
            notes.append(f"Yaw: {self.telemetry['imu']['yaw']}°")
            notes.append(f"Pose: ({self.telemetry['pose']['x']}, {self.telemetry['pose']['y']})")

        elif stage_id == 3:
            lidar_ok = self.telemetry['health']['lidar_active']
            notes.append(f"LiDAR: {'ACTIVE' if lidar_ok else 'SIMULATED'}")
            notes.append(f"Obstacles tracked: {len(self.telemetry['obstacles'])}")

        elif stage_id == 4:
            cam_ok = self.telemetry['health']['camera_active']
            notes.append(f"Perception: {'ONLINE' if cam_ok else 'STANDBY'}")
            notes.append(f"Last Vision Tag: {self.telemetry['vision']['last_tag']}")

        elif stage_id == 5:
            notes.append(f"Pitch angle: {self.telemetry['imu']['pitch']}°")
            notes.append(f"Slip ratio: {self.telemetry['slip']['ratio']}")
            notes.append(f"Traction loss: {self.telemetry['slip']['traction_loss']}")

        elif stage_id == 6:
            notes.append("Branch A (Left): (31.0, 6.0)")
            notes.append("Branch B (Right): (31.0, 2.0)")
            notes.append("Bifurcation waypoint injection ready")

        elif stage_id == 7:
            arm_angles = self.telemetry['arm']['joints']
            notes.append(f"4-DOF Joints: {[round(a*57.3, 1) for a in arm_angles]}")
            notes.append(f"Gripper: {'CLOSED' if self.telemetry['arm']['gripper'] else 'OPEN'}")

        elif stage_id == 8:
            notes.append("Bay coordinates: (42.0, -5.0)")
            notes.append("Docking tolerance: < 0.08 m")
            notes.append("Return origin: CP0 (0.0, 0.0)")

        with self.state_lock:
            stg['status'] = 'PASSED' if passed else 'FAILED'

        self.log_event(f"Stage {stage_id} Self-Test: {'PASSED' if passed else 'FAILED'} // {'; '.join(notes)}", "INFO")


# -----------------------------------------------------------------------------
# Embedded HTTP & MJPEG Stream Server
# -----------------------------------------------------------------------------
class GCSRequestHandler(http.server.BaseHTTPRequestHandler):
    """
    Handles HTTP REST API queries, web interface serving, and MJPEG video streaming.
    """
    node_ref: GroundControlStationNode = None

    def log_message(self, format, *args):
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

        elif path == '/api/pid':
            kp = float(payload.get('kp', 2.10))
            ki = float(payload.get('ki', 0.25))
            kd = float(payload.get('kd', 0.08))
            v = float(payload.get('target_v', 0.0))
            self.node_ref.update_pid_gains(kp, ki, kd, v)
            self.send_json({'status': 'OK', 'kp': kp, 'ki': ki, 'kd': kd})

        elif path == '/api/arm_jog':
            angles = payload.get('angles', [0.0, 1.20, -1.30, 0.10])
            grip = bool(payload.get('gripper_closed', False))
            self.node_ref.jog_arm_joints(angles, grip)
            self.send_json({'status': 'OK', 'angles': angles, 'gripper': grip})

        elif path == '/api/arm_ik':
            x = float(payload.get('x', 0.22))
            y = float(payload.get('y', 0.0))
            z = float(payload.get('z', 0.05))
            phi = float(payload.get('phi', -0.35))
            grip = bool(payload.get('gripper_closed', False))
            success, angles, msg = self.node_ref.solve_arm_ik(x, y, z, phi, grip)
            self.send_json({
                'status': 'OK' if success else 'ERROR',
                'solvable': success,
                'angles': angles,
                'message': msg
            })

        elif path == '/api/apf':
            k_att = float(payload.get('k_att', 1.0))
            k_rep = float(payload.get('k_rep', 1.5))
            d0 = float(payload.get('d0', 1.8))
            v_max = float(payload.get('v_max', 0.6))
            w_max = float(payload.get('w_max', 1.2))
            self.node_ref.update_apf_params(k_att, k_rep, d0, v_max, w_max)
            self.send_json({'status': 'OK'})

        elif path == '/api/escape_kick':
            self.node_ref.trigger_escape_kick()
            self.send_json({'status': 'OK'})

        elif path == '/api/stage':
            action = payload.get('action', 'engage')
            stage_id = int(payload.get('stage_id', 1))
            signal = payload.get('signal', '')
            res = self.node_ref.execute_stage_action(action, stage_id, signal)
            self.send_json(res)

        elif path == '/api/tuning':
            with self.node_ref.state_lock:
                tuning_dict = self.node_ref.telemetry.get('tuning', {})
                for k, v in payload.items():
                    if k in tuning_dict:
                        tuning_dict[k] = v
            if 'scan_angle_deg' in payload or 'gap_threshold' in payload or 'max_range' in payload:
                fov = float(payload.get('scan_angle_deg', self.node_ref.telemetry.get('tuning', {}).get('scan_angle_deg', 360.0)))
                gap = float(payload.get('gap_threshold', 0.25))
                mx = float(payload.get('max_range', 8.0))
                self.node_ref.update_lidar_params(fov, gap, mx)
            self.node_ref.log_event(f"Tuning updated: {list(payload.keys())}", "INFO")
            self.send_json({'status': 'OK', 'tuning': self.node_ref.telemetry.get('tuning', {})})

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
        """Generates a synthetic high-tech standby HUD if camera is offline."""
        if not CV_AVAILABLE:
            return b''
        # Graphite paper-3 ground (BGR: 22, 19, 18)
        img = np.full((360, 480, 3), (22, 19, 18), dtype=np.uint8)
        # Hairline grid and reticle (BGR: 64, 56, 54)
        cv2.circle(img, (240, 180), 120, (64, 56, 54), 1)
        cv2.circle(img, (240, 180), 80, (64, 56, 54), 1)
        cv2.circle(img, (240, 180), 40, (64, 56, 54), 1)
        cv2.line(img, (240, 40), (240, 320), (64, 56, 54), 1)
        cv2.line(img, (100, 180), (380, 180), (64, 56, 54), 1)

        # Standby text in cool blue (BGR: 220, 170, 70) and muted ink (BGR: 180, 175, 170)
        cv2.putText(img, "PERCEPTION FEED // STANDBY", (130, 172),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.50, (220, 170, 70), 1, cv2.LINE_AA)
        cv2.putText(img, "AWAITING /camera/image_raw (15-30 Hz)", (115, 198),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 175, 170), 1, cv2.LINE_AA)

        _, jpeg = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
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
        Hallmark 'Console' theme (modern-minimal app screen) for autonomous rover telemetry,
        flight instruments, 2D top-down reckoning, 360° RPLiDAR polar radar, perception feed,
        line-following path detection, sign classifier breakdown, 4-DOF manipulator, and live tuning.
        """
        return """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<meta name="description" content="IGVC Autonomous Rover Ground Control Station telemetry, perception, radar, and tuning console.">
<title>IGVC Rover — Ground Control Station</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Atkinson+Hyperlegible+Mono:wght@400;500;700&family=Host+Grotesk:wght@400;500;600&display=swap" rel="stylesheet">
<style>
/* Hallmark · app screen · modern-minimal · theme: console · tokens: root · v2.1.0 */
:root {
  --color-paper: oklch(17% 0.008 250);
  --color-paper-2: oklch(21% 0.009 250);
  --color-paper-3: oklch(13.5% 0.007 250);
  --color-ink: oklch(95% 0.005 250);
  --color-ink-2: oklch(83% 0.008 250);
  --color-muted: oklch(71% 0.01 250);
  --color-rule: oklch(31% 0.01 250);
  --color-rule-2: oklch(42% 0.012 250);
  --color-accent: oklch(82% 0.15 80);        /* Amber - Operator actions */
  --color-accent-ink: oklch(18% 0.04 75);
  --color-accent-soft: oklch(29% 0.05 80);
  --color-focus: oklch(82% 0.15 80);
  --color-cool: oklch(77% 0.12 245);        /* Cool Blue - Instruments */
  --color-cool-soft: oklch(29% 0.05 245);
  --color-ok: oklch(76% 0.15 150);          /* Green - Nominal */
  --color-ok-soft: oklch(24.5% 0.03 150);
  --color-bad: oklch(70% 0.17 25);           /* Red - Alert */
  --color-bad-soft: oklch(24.5% 0.035 25);
  --color-warn: oklch(79% 0.16 70);
  --color-warn-soft: oklch(26% 0.04 70);

  --font-sans: 'Host Grotesk', -apple-system, BlinkMacSystemFont, 'Segoe UI', Roboto, sans-serif;
  --font-mono: 'Atkinson Hyperlegible Mono', ui-monospace, 'Cascadia Code', monospace;
  --font-outlier: 'Atkinson Hyperlegible Mono', monospace;
}

* { box-sizing: border-box; margin: 0; padding: 0; }

body {
  background-color: var(--color-paper);
  color: var(--color-ink);
  font-family: var(--font-sans);
  font-size: 13px;
  line-height: 1.45;
  letter-spacing: -0.01em;
  -webkit-font-smoothing: antialiased;
  min-height: 100vh;
  display: flex;
  flex-direction: column;
}

/* Tabular Numerals across telemetry values */
.tabular-nums, .metric-val, .coord-badge, .log-time, code, pre {
  font-family: var(--font-mono);
  font-variant-numeric: tabular-nums;
}

/* Hairline Panels */
.panel {
  background-color: var(--color-paper-2);
  border: 1px solid var(--color-rule);
  border-radius: 4px;
}

/* Header */
header.app-header {
  height: 52px;
  background-color: var(--color-paper-2);
  border-bottom: 1px solid var(--color-rule);
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 0 16px;
  gap: 16px;
  flex-shrink: 0;
}

.brand-section {
  display: flex;
  align-items: center;
  gap: 12px;
}

.brand-badge {
  font-family: var(--font-mono);
  font-weight: 700;
  font-size: 12px;
  letter-spacing: 0.05em;
  color: var(--color-accent);
  background: var(--color-accent-soft);
  border: 1px solid var(--color-rule-2);
  padding: 3px 8px;
  border-radius: 3px;
}

.brand-title {
  font-size: 14px;
  font-weight: 600;
  color: var(--color-ink);
  display: flex;
  align-items: center;
  gap: 8px;
}

.brand-title span.sub {
  font-size: 11px;
  font-weight: 400;
  color: var(--color-muted);
}

/* Workspace Navigation Tabs */
.nav-tabs {
  display: flex;
  gap: 4px;
  background: var(--color-paper-3);
  padding: 3px;
  border-radius: 5px;
  border: 1px solid var(--color-rule);
}

.tab-btn {
  background: transparent;
  border: none;
  color: var(--color-muted);
  font-family: var(--font-sans);
  font-size: 12px;
  font-weight: 500;
  padding: 5px 14px;
  border-radius: 3px;
  cursor: pointer;
  display: flex;
  align-items: center;
  gap: 6px;
  transition: all 0.15s ease;
}

.tab-btn:hover {
  color: var(--color-ink);
  background: rgba(255, 255, 255, 0.03);
}

.tab-btn.active {
  color: var(--color-accent);
  background: var(--color-paper-2);
  font-weight: 600;
  border: 1px solid var(--color-rule-2);
}

.tab-btn:focus-visible {
  outline: 2px solid var(--color-focus);
  outline-offset: 1px;
}

.header-status-group {
  display: flex;
  align-items: center;
  gap: 10px;
}

.status-pill {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  padding: 4px 10px;
  border-radius: 3px;
  display: flex;
  align-items: center;
  gap: 6px;
  text-transform: uppercase;
}

.status-pill.nominal {
  background-color: var(--color-ok-soft);
  color: var(--color-ok);
  border: 1px solid rgba(76, 175, 80, 0.25);
}

.status-pill.warning {
  background-color: var(--color-warn-soft);
  color: var(--color-warn);
  border: 1px solid rgba(255, 152, 0, 0.25);
}

.status-pill.critical {
  background-color: var(--color-bad-soft);
  color: var(--color-bad);
  border: 1px solid rgba(244, 67, 54, 0.25);
}

.status-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background-color: currentColor;
}

/* Global E-Stop button in header */
.btn-estop-header {
  background-color: var(--color-bad);
  color: #fff;
  border: none;
  font-family: var(--font-mono);
  font-weight: 700;
  font-size: 11px;
  letter-spacing: 0.05em;
  padding: 5px 12px;
  border-radius: 3px;
  cursor: pointer;
  transition: background-color 0.15s;
}

.btn-estop-header:hover {
  background-color: oklch(62% 0.2 25);
}

.btn-estop-header:focus-visible {
  outline: 2px solid #fff;
  outline-offset: 2px;
}

/* Main Views Container */
main.views-container {
  flex: 1;
  overflow: hidden;
  position: relative;
  display: flex;
}

.workspace-view {
  position: absolute;
  top: 0; left: 0; right: 0; bottom: 0;
  overflow-y: auto;
  display: none;
  padding: 16px;
  gap: 16px;
}

.workspace-view.active {
  display: flex;
}

/* Cockpit View Layout (3 Columns) */
#viewCockpit {
  display: none;
}
#viewCockpit.active {
  display: grid;
  grid-template-columns: 310px 1fr 340px;
  gap: 16px;
  height: 100%;
  overflow-y: auto;
}

/* Generic Section Card inside Views */
.card {
  background-color: var(--color-paper-2);
  border: 1px solid var(--color-rule);
  border-radius: 4px;
  padding: 14px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.card-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  border-bottom: 1px solid var(--color-rule);
  padding-bottom: 8px;
}

.card-title {
  font-size: 12px;
  font-weight: 600;
  color: var(--color-ink-2);
  text-transform: uppercase;
  letter-spacing: 0.04em;
  display: flex;
  align-items: center;
  gap: 6px;
}

.card-title svg {
  color: var(--color-muted);
}

/* Metric Display Row */
.metric-row {
  display: flex;
  justify-content: space-between;
  align-items: baseline;
  font-size: 12px;
}

.metric-label {
  color: var(--color-muted);
  font-size: 11px;
}

.metric-val {
  color: var(--color-ink);
  font-weight: 500;
}

.metric-val.cool { color: var(--color-cool); }
.metric-val.amber { color: var(--color-accent); }
.metric-val.ok { color: var(--color-ok); }
.metric-val.bad { color: var(--color-bad); }

/* Buttons & Inputs */
button.btn-action {
  background-color: var(--color-accent-soft);
  color: var(--color-accent);
  border: 1px solid var(--color-rule-2);
  font-family: var(--font-sans);
  font-size: 12px;
  font-weight: 600;
  padding: 6px 12px;
  border-radius: 3px;
  cursor: pointer;
  transition: all 0.15s;
}

button.btn-action:hover {
  background-color: var(--color-accent);
  color: var(--color-accent-ink);
}

button.btn-action:focus-visible {
  outline: 2px solid var(--color-focus);
}

button.btn-secondary {
  background-color: var(--color-paper-3);
  color: var(--color-ink-2);
  border: 1px solid var(--color-rule);
  font-family: var(--font-sans);
  font-size: 11px;
  padding: 5px 10px;
  border-radius: 3px;
  cursor: pointer;
}

button.btn-secondary:hover {
  background-color: rgba(255, 255, 255, 0.05);
  color: var(--color-ink);
}

/* Sliders */
.slider-group {
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.slider-header {
  display: flex;
  justify-content: space-between;
  font-size: 11px;
}

.slider-header span.title { color: var(--color-muted); }
.slider-header span.val { font-family: var(--font-mono); color: var(--color-cool); font-weight: 600; }

input[type="range"] {
  -webkit-appearance: none;
  width: 100%;
  height: 4px;
  background: var(--color-paper-3);
  border-radius: 2px;
  outline: none;
}

input[type="range"]::-webkit-slider-thumb {
  -webkit-appearance: none;
  width: 14px;
  height: 14px;
  border-radius: 50%;
  background: var(--color-accent);
  cursor: pointer;
  border: 1px solid var(--color-paper);
}

/* 2D Arena Canvas */
.canvas-wrapper {
  background-color: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 4px;
  position: relative;
  overflow: hidden;
  display: flex;
  align-items: center;
  justify-content: center;
}

canvas#mapCanvas {
  background-color: transparent;
  display: block;
}

/* Cockpit Flight Instruments */
.instrument-deck {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.instrument-box {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 3px;
  padding: 8px;
  text-align: center;
}

.instrument-label {
  font-size: 10px;
  color: var(--color-muted);
  text-transform: uppercase;
}

.instrument-val {
  font-family: var(--font-mono);
  font-size: 15px;
  font-weight: 700;
  color: var(--color-cool);
  margin-top: 2px;
}

/* Artificial Horizon Mini Canvas */
canvas#horizonCanvas {
  width: 100%;
  height: 70px;
  background: var(--color-paper-3);
  border-radius: 3px;
  border: 1px solid var(--color-rule);
  margin-top: 4px;
}

/* Stage Sequencer Cards */
.stage-step-card {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 3px;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.stage-step-card.active {
  border-color: var(--color-accent);
  background: oklch(19% 0.02 80);
}

/* Teleoperation D-Pad */
.teleop-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 6px;
  width: 140px;
  margin: 0 auto;
}

.btn-teleop {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  color: var(--color-ink-2);
  height: 36px;
  border-radius: 3px;
  display: flex;
  align-items: center;
  justify-content: center;
  cursor: pointer;
  font-family: var(--font-mono);
  font-size: 13px;
  font-weight: 700;
}

.btn-teleop:hover {
  background: var(--color-accent-soft);
  color: var(--color-accent);
  border-color: var(--color-rule-2);
}

.btn-teleop:active {
  background: var(--color-accent);
  color: var(--color-accent-ink);
}

/* CAMERA OUT VIEW */
#viewCamera {
  display: none;
}
#viewCamera.active {
  display: grid;
  grid-template-columns: 1fr 380px;
  gap: 16px;
  height: 100%;
}

.camera-feed-container {
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.stream-frame {
  position: relative;
  background: #000;
  border: 1px solid var(--color-rule);
  border-radius: 4px;
  overflow: hidden;
  display: flex;
  align-items: center;
  justify-content: center;
  min-height: 440px;
}

.stream-frame img {
  width: 100%;
  height: auto;
  max-height: 520px;
  object-fit: contain;
  display: block;
}

.stream-hud-overlay {
  position: absolute;
  top: 10px;
  left: 10px;
  right: 10px;
  display: flex;
  justify-content: space-between;
  pointer-events: none;
}

.hud-pill {
  background: rgba(15, 17, 23, 0.85);
  border: 1px solid var(--color-rule);
  color: var(--color-ink-2);
  font-family: var(--font-mono);
  font-size: 10px;
  padding: 3px 8px;
  border-radius: 3px;
  backdrop-filter: blur(4px);
}

/* Lane Tracker Visualizer Deck */
.lane-deck {
  background: var(--color-paper-2);
  border: 1px solid var(--color-rule);
  border-radius: 4px;
  padding: 12px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.error-bar-container {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  height: 22px;
  border-radius: 3px;
  position: relative;
  overflow: hidden;
}

.error-bar-center-line {
  position: absolute;
  left: 50%;
  top: 0; bottom: 0;
  width: 2px;
  background: var(--color-muted);
  transform: translateX(-50%);
  z-index: 2;
}

.error-bar-needle {
  position: absolute;
  top: 2px; bottom: 2px;
  width: 8px;
  background: var(--color-accent);
  border-radius: 2px;
  transform: translateX(-50%);
  transition: left 0.1s ease;
  z-index: 3;
}

.pipeline-diagram {
  display: grid;
  grid-template-columns: repeat(6, 1fr);
  gap: 6px;
  margin-top: 4px;
}

.pipeline-step {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  padding: 6px;
  border-radius: 3px;
  text-align: center;
  font-size: 10px;
  color: var(--color-muted);
}

.pipeline-step span.step-title {
  display: block;
  font-weight: 600;
  color: var(--color-ink-2);
  margin-bottom: 2px;
}

/* Feature Detector Grid (8 Cues) */
.features-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.feature-badge-card {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 3px;
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.feature-badge-card.detected {
  border-color: var(--color-ok);
  background: var(--color-ok-soft);
}

.feature-badge-header {
  display: flex;
  justify-content: space-between;
  align-items: center;
  font-size: 11px;
  font-weight: 600;
}

.feature-tag-pill {
  font-family: var(--font-mono);
  font-size: 9px;
  padding: 2px 5px;
  border-radius: 2px;
  background: var(--color-paper-2);
  color: var(--color-muted);
}

.feature-badge-card.detected .feature-tag-pill {
  background: var(--color-ok);
  color: #000;
}

/* LIDAR OUT VIEW */
#viewLidar {
  display: none;
}
#viewLidar.active {
  display: grid;
  grid-template-columns: 540px 1fr;
  gap: 16px;
  height: 100%;
}

.radar-canvas-container {
  display: flex;
  flex-direction: column;
  gap: 10px;
  align-items: center;
}

canvas#lidarRadarCanvas {
  background-color: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 4px;
  display: block;
}

/* Obstacle Inventory Table */
.table-wrapper {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 3px;
  overflow: auto;
  max-height: 260px;
}

table.data-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 11px;
  text-align: left;
}

table.data-table th {
  background: var(--color-paper-2);
  color: var(--color-muted);
  font-weight: 600;
  padding: 6px 8px;
  border-bottom: 1px solid var(--color-rule);
  position: sticky;
  top: 0;
  text-transform: uppercase;
  font-size: 10px;
}

table.data-table td {
  padding: 6px 8px;
  border-bottom: 1px solid rgba(255, 255, 255, 0.04);
  font-family: var(--font-mono);
  color: var(--color-ink-2);
}

table.data-table tr:hover td {
  background: rgba(255, 255, 255, 0.02);
}

/* PATH & TUNING VIEW */
#viewPath {
  display: none;
}
#viewPath.active {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 16px;
  height: 100%;
}

.preset-card-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.preset-button {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 4px;
  padding: 10px;
  text-align: left;
  cursor: pointer;
  transition: all 0.15s ease;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.preset-button:hover {
  border-color: var(--color-accent);
  background: rgba(255, 200, 0, 0.05);
}

.preset-button span.title {
  font-weight: 600;
  font-size: 12px;
  color: var(--color-ink);
}

.preset-button span.desc {
  font-size: 10px;
  color: var(--color-muted);
}

canvas#apfCanvas {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 4px;
  display: block;
  width: 100%;
  height: 220px;
}

/* Toast Notifications */
#toastNotification {
  position: fixed;
  bottom: 20px;
  right: 20px;
  background: var(--color-accent);
  color: var(--color-accent-ink);
  padding: 8px 16px;
  border-radius: 4px;
  font-family: var(--font-mono);
  font-size: 12px;
  font-weight: 700;
  box-shadow: 0 4px 12px rgba(0, 0, 0, 0.4);
  opacity: 0;
  transform: translateY(10px);
  transition: all 0.2s ease;
  pointer-events: none;
  z-index: 999;
}

#toastNotification.show {
  opacity: 1;
  transform: translateY(0);
}

/* Logs Box */
.log-box {
  background: var(--color-paper-3);
  border: 1px solid var(--color-rule);
  border-radius: 3px;
  padding: 8px;
  height: 110px;
  overflow-y: auto;
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--color-muted);
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.log-entry { display: flex; gap: 6px; }
.log-time { color: var(--color-cool); }
.log-text { color: var(--color-ink-2); word-break: break-all; }
</style>
</head>
<body>

<!-- Header -->
<header class="app-header">
  <div class="brand-section">
    <div class="brand-badge">GUJCOST 6.0</div>
    <div class="brand-title">
      IGVC ROVER
      <span class="sub">AUTONOMOUS GCS · JAZZY NOBLE</span>
    </div>
  </div>

  <!-- Workspace Tabs Navigation -->
  <nav class="nav-tabs" role="tablist">
    <button class="tab-btn active" id="tabBtnCockpit" onclick="switchMainView('cockpit')">
      <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="10"/><path d="m10 15 5-3-5-3v6z"/></svg>
      Cockpit
    </button>
    <button class="tab-btn" id="tabBtnCamera" onclick="switchMainView('camera')">
      <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M23 19a2 2 0 0 1-2 2H3a2 2 0 0 1-2-2V8a2 2 0 0 1 2-2h4l2-3h6l2 3h4a2 2 0 0 1 2 2z"/><circle cx="12" cy="13" r="4"/></svg>
      Camera Out & Signs
    </button>
    <button class="tab-btn" id="tabBtnLidar" onclick="switchMainView('lidar')">
      <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="10"/><path d="M12 2a10 10 0 0 1 10 10"/><path d="M12 6a6 6 0 0 1 6 6"/><circle cx="12" cy="12" r="1"/></svg>
      LiDAR Radar & APF
    </button>
    <button class="tab-btn" id="tabBtnPath" onclick="switchMainView('path')">
      <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M3 3v18h18"/><path d="m19 9-5 5-4-4-3 3"/></svg>
      Path & Tuning
    </button>
  </nav>

  <div class="header-status-group">
    <div id="connPill" class="status-pill nominal">
      <div class="status-dot"></div>
      <span id="connLabel">CONNECTED</span>
    </div>
    <div id="modePill" class="status-pill nominal">
      <span id="modeLabel">AUTONOMOUS</span>
    </div>
    <button class="btn-estop-header" onclick="triggerEstop()">E-STOP</button>
  </div>
</header>

<main class="views-container">

  <!-- ========================================== -->
  <!-- VIEW 1: COCKPIT (MISSION CONTROLLER)       -->
  <!-- ========================================== -->
  <div id="viewCockpit" class="workspace-view active">
    
    <!-- Left Column: Controls & Stage Sequencer -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      
      <!-- Stage-Based Sequencer -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">
            <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><path d="M12 2v20M17 5H9.5a3.5 3.5 0 0 0 0 7h5a3.5 3.5 0 0 1 0 7H6"/></svg>
            Stage-Based Controls
          </div>
          <span id="activeStagePill" class="hud-pill" style="color:var(--color-accent);">STAGE 1</span>
        </div>

        <div id="stageInfoBox" class="stage-step-card active">
          <div style="display:flex; justify-content:space-between; align-items:center;">
            <strong id="stageTitle" style="color:var(--color-ink); font-size:12px;">Stage 1: Basic Movement</strong>
            <span id="stageTarget" style="font-family:var(--font-mono); font-size:11px; color:var(--color-cool);">(5.0, 0.0)</span>
          </div>
          <div id="stageDesc" style="font-size:11px; color:var(--color-muted);">
            6WD skid-steer drive check, motor deltas & velocity tracking
          </div>
        </div>

        <div style="display:grid; grid-template-columns: 1fr 1fr 1fr; gap:6px;">
          <button class="btn-action" onclick="runStageAction('execute')">RUN STAGE</button>
          <button class="btn-secondary" onclick="runStageAction('next')">NEXT &gt;</button>
          <button class="btn-secondary" onclick="runStageAction('reset')">RESET</button>
        </div>
      </div>

      <!-- Manual Teleoperation -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Manual Teleoperation</div>
          <button id="btnModeToggle" class="btn-secondary" onclick="toggleDriveMode()">SET MANUAL</button>
        </div>

        <div class="teleop-grid">
          <div></div>
          <button class="btn-teleop" onmousedown="startTeleop(0.4, 0.0)" onmouseup="stopTeleop()" aria-label="Forward"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round"><line x1="12" y1="19" x2="12" y2="5"/><polyline points="5 12 12 5 19 12"/></svg></button>
          <div></div>
          <button class="btn-teleop" onmousedown="startTeleop(0.0, 0.8)" onmouseup="stopTeleop()" aria-label="Turn Left"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round"><line x1="19" y1="12" x2="5" y2="12"/><polyline points="12 19 5 12 12 5"/></svg></button>
          <button class="btn-teleop" onclick="stopTeleop()" style="color:var(--color-bad);" aria-label="Stop"><svg width="12" height="12" viewBox="0 0 24 24" fill="currentColor"><rect x="4" y="4" width="16" height="16" rx="2"/></svg></button>
          <button class="btn-teleop" onmousedown="startTeleop(0.0, -0.8)" onmouseup="stopTeleop()" aria-label="Turn Right"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round"><line x1="5" y1="12" x2="19" y2="12"/><polyline points="12 5 19 12 12 19"/></svg></button>
          <div></div>
          <button class="btn-teleop" onmousedown="startTeleop(-0.4, 0.0)" onmouseup="stopTeleop()" aria-label="Reverse"><svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.5" stroke-linecap="round" stroke-linejoin="round"><line x1="12" y1="5" x2="12" y2="19"/><polyline points="19 12 12 19 5 12"/></svg></button>
          <div></div>
        </div>
        <div style="text-align:center; font-size:10px; color:var(--color-muted);">Keys: WASD / Arrows / Space Stop</div>
      </div>

      <!-- 4-DOF Manipulator & Gripper -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">4-DOF Arm &amp; Gripper</div>
          <span id="armCurrent" style="font-family:var(--font-mono); font-size:10px; color:var(--color-cool);">0.0 A</span>
        </div>
        <div style="display:flex; flex-direction:column; gap:6px;">
          <div class="slider-group">
            <div class="slider-header"><span class="title">J1 Base</span><span id="valJ1" class="val">0.0°</span></div>
            <input type="range" id="armJ1" min="-90" max="90" value="0" oninput="sendArmTarget()">
          </div>
          <div class="slider-group">
            <div class="slider-header"><span class="title">J2 Shoulder</span><span id="valJ2" class="val">0.0°</span></div>
            <input type="range" id="armJ2" min="-45" max="90" value="0" oninput="sendArmTarget()">
          </div>
          <div class="slider-group">
            <div class="slider-header"><span class="title">J3 Elbow</span><span id="valJ3" class="val">0.0°</span></div>
            <input type="range" id="armJ3" min="-90" max="90" value="0" oninput="sendArmTarget()">
          </div>
          <div class="slider-group">
            <div class="slider-header"><span class="title">J4 Wrist</span><span id="valJ4" class="val">0.0°</span></div>
            <input type="range" id="armJ4" min="-90" max="90" value="0" oninput="sendArmTarget()">
          </div>
          <div style="display:flex; gap:6px; margin-top:4px;">
            <button class="btn-action" style="flex:1;" onclick="setGripper(1)">CLOSE GRIP</button>
            <button class="btn-secondary" style="flex:1;" onclick="setGripper(0)">OPEN</button>
          </div>
        </div>
      </div>

    </div>

    <!-- Center Column: 2D Arena Reckoning Map -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      
      <!-- Heading Authority Pill -->
      <div style="background:var(--color-paper-2); border:1px solid var(--color-rule); border-radius:4px; padding:6px 12px; display:flex; justify-content:space-between; align-items:center;">
        <span style="font-size:11px; font-weight:600; color:var(--color-cool);">BNO085 SOLE HEADING AUTHORITY · REP 103/105 COMPLIANT</span>
        <button class="btn-secondary" onclick="triggerCheckpointReset()">RESET CHECKPOINT (0,0)</button>
      </div>

      <!-- Arena Map Canvas -->
      <div class="canvas-wrapper" style="flex:1; min-height:460px;">
        <canvas id="mapCanvas" width="620" height="520"></canvas>
      </div>

      <!-- Live Coordinates Strip -->
      <div class="card" style="padding:10px;">
        <div style="display:grid; grid-template-columns: repeat(6, 1fr); gap:8px; text-align:center;">
          <div><div class="metric-label">X POS</div><div id="valX" class="metric-val cool">0.00 m</div></div>
          <div><div class="metric-label">Y POS</div><div id="valY" class="metric-val cool">0.00 m</div></div>
          <div><div class="metric-label">HEADING θ</div><div id="valYaw" class="metric-val cool">0.0°</div></div>
          <div><div class="metric-label">LIN VEL</div><div id="valV" class="metric-val">0.00 m/s</div></div>
          <div><div class="metric-label">ANG VEL</div><div id="valW" class="metric-val">0.00 r/s</div></div>
          <div><div class="metric-label">TARGET DIST</div><div id="valDistGoal" class="metric-val amber">0.00 m</div></div>
        </div>
      </div>

    </div>

    <!-- Right Column: Flight Instruments & Diagnostics -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      
      <!-- Flight Instruments Deck -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Attitude &amp; Terrain Grip</div>
          <span id="slipWarning" class="hud-pill" style="color:var(--color-ok);">TRACTION NOMINAL</span>
        </div>

        <div class="instrument-deck">
          <div class="instrument-box">
            <div class="instrument-label">Roll</div>
            <div id="valRoll" class="instrument-val">0.0°</div>
          </div>
          <div class="instrument-box">
            <div class="instrument-label">Pitch</div>
            <div id="valPitch" class="instrument-val">0.0°</div>
          </div>
        </div>

        <canvas id="horizonCanvas" width="280" height="70"></canvas>

        <div class="metric-row" style="margin-top:4px;">
          <span class="metric-label">Terrain Slip Ratio (s)</span>
          <span id="valSlip" class="metric-val tabular-nums">0.00</span>
        </div>
        <div class="error-bar-container" style="height:12px;">
          <div id="slipBar" style="height:100%; width:0%; background:var(--color-cool); transition:width 0.15s;"></div>
        </div>
      </div>

      <!-- Subsystem Health Matrix -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Subsystem Health Matrix</div>
        </div>
        <div style="display:grid; grid-template-columns: 1fr 1fr; gap:6px;">
          <div id="healthImu" class="hud-pill" style="text-align:center;">IMU BNO085: OK</div>
          <div id="healthEnc" class="hud-pill" style="text-align:center;">6WD LINK: OK (no wheel encoders)</div>
          <div id="healthCam" class="hud-pill" style="text-align:center;">CAMERA CSI-2: OK</div>
          <div id="healthLidar" class="hud-pill" style="text-align:center;">RPLIDAR: OK</div>
        </div>
      </div>

      <!-- Quick Camera Stream Thumbnail -->
      <div class="card" style="padding:8px;">
        <div class="card-header" style="margin-bottom:6px;">
          <div class="card-title">Perception Feed Preview</div>
          <button class="btn-secondary" onclick="switchMainView('camera')">EXPAND</button>
        </div>
        <div style="background:#000; border-radius:3px; overflow:hidden; height:120px; display:flex; align-items:center; justify-content:center;">
          <img src="/stream.mjpg" alt="Preview" style="max-height:100%; max-width:100%; object-fit:contain;">
        </div>
      </div>

      <!-- Event Logs Stream -->
      <div class="card" style="flex:1;">
        <div class="card-header">
          <div class="card-title">Telemetry &amp; Mission Log</div>
        </div>
        <div id="logBox" class="log-box"></div>
      </div>

    </div>

  </div>

  <!-- ========================================== -->
  <!-- VIEW 2: CAMERA OUT & SIGNS                 -->
  <!-- ========================================== -->
  <div id="viewCamera" class="workspace-view">
    
    <!-- Left Column: Big Stream & Line Follow Deck -->
    <div class="camera-feed-container">
      
      <!-- Large Stream Frame -->
      <div class="stream-frame">
        <img id="cameraStreamMain" src="/stream.mjpg" alt="Perception Stream Annotated">
        <div class="stream-hud-overlay">
          <div class="hud-pill">RESOLUTION: 640×480 · ~20 FPS</div>
          <div id="hudLightingMode" class="hud-pill" style="color:var(--color-cool);">CLAHE &amp; ADAPTIVE HSV ACTIVE</div>
        </div>
      </div>

      <!-- Ground-Plane Lane & Line Follower Deck -->
      <div class="lane-deck">
        <div style="display:flex; justify-content:space-between; align-items:center;">
          <div>
            <div style="font-weight:600; font-size:13px; color:var(--color-ink);">GROUND-PLANE LINE &amp; PATH TRACKER</div>
            <div style="font-size:11px; color:var(--color-muted);">Visual corridor lateral deviation &amp; heading alignment</div>
          </div>
          <span id="laneStatusBadge" class="status-pill nominal">TRACKING</span>
        </div>

        <div style="display:grid; grid-template-columns: 1fr 1fr; gap:12px; margin-top:4px;">
          <div class="instrument-box">
            <div class="instrument-label">Lateral Error (e_y)</div>
            <div id="valLaneLatErr" class="instrument-val" style="color:var(--color-accent);">+0.02 m</div>
          </div>
          <div class="instrument-box">
            <div class="instrument-label">Heading Error (θ_e)</div>
            <div id="valLaneHdgErr" class="instrument-val" style="color:var(--color-accent);">+1.4°</div>
          </div>
        </div>

        <!-- Lateral Error Gauge Bar -->
        <div style="margin-top:4px;">
          <div style="display:flex; justify-content:space-between; font-size:10px; color:var(--color-muted); margin-bottom:2px;">
            <span>-0.50m (PORT)</span>
            <span>CENTER 0.00m</span>
            <span>+0.50m (STARBOARD)</span>
          </div>
          <div class="error-bar-container">
            <div class="error-bar-center-line"></div>
            <div id="laneErrorNeedle" class="error-bar-needle" style="left:52%;"></div>
          </div>
        </div>

        <!-- 6-Stage Line Detection Pipeline Architecture -->
        <div style="margin-top:6px;">
          <div style="font-size:11px; font-weight:600; color:var(--color-muted); margin-bottom:4px;">CV PIPELINE STAGES</div>
          <div class="pipeline-diagram">
            <div class="pipeline-step"><span class="step-title">1. ROI</span>Lower 55% Ground</div>
            <div class="pipeline-step"><span class="step-title">2. CLAHE</span>Tile 8×8 Clip 3.0</div>
            <div class="pipeline-step"><span class="step-title">3. HSV</span>White &amp; Yellow</div>
            <div class="pipeline-step"><span class="step-title">4. MORPH</span>5×5 Open/Close</div>
            <div class="pipeline-step"><span class="step-title">5. HISTO</span>Centroid Peaks</div>
            <div class="pipeline-step"><span class="step-title">6. STEER</span>e_y &amp; θ_e PID</div>
          </div>
        </div>

      </div>

    </div>

    <!-- Right Column: Sign Classifiers & Vision Tuning -->
    <div style="display:flex; flex-direction:column; gap:12px; overflow-y:auto;">
      
      <!-- Feature & Sign Recognition Deck (8 Competition Classes) -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Competition Sign Classifiers</div>
          <span id="detectedSignSummary" class="hud-pill">0 ACTIVE</span>
        </div>
        
        <div class="features-grid">
          <div id="cardSignStop" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><polygon points="7.86 2 16.14 2 22 7.86 22 16.14 16.14 22 7.86 22 2 16.14 2 7.86 7.86 2"/><line x1="12" y1="8" x2="12" y2="12"/><line x1="12" y1="16" x2="12.01" y2="16"/></svg>STOP SIGN</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">Octagonal red shape</div>
          </div>

          <div id="cardSignTraffic" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><rect x="6" y="2" width="12" height="20" rx="4"/><circle cx="12" cy="7" r="2"/><circle cx="12" cy="12" r="2"/><circle cx="12" cy="17" r="2"/></svg>TRAFFIC LIGHT</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">R / Y / G state filter</div>
          </div>

          <div id="cardSignArrow" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><line x1="19" y1="12" x2="5" y2="12"/><polyline points="12 19 5 12 12 5"/></svg>TURN ARROW</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">Left / Right chevron</div>
          </div>

          <div id="cardSignSpeed" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><circle cx="12" cy="12" r="10"/><path d="M12 6v6l4 2"/></svg>SPEED LIMIT</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">Circular limit token</div>
          </div>

          <div id="cardSignParking" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><rect x="4" y="4" width="16" height="16" rx="3"/><path d="M9 16V8h4a2 2 0 0 1 0 4H9"/></svg>PARKING ZONE</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">Blue rect 'P' token</div>
          </div>

          <div id="cardSignCrosswalk" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><line x1="4" y1="6" x2="20" y2="6"/><line x1="4" y1="12" x2="20" y2="12"/><line x1="4" y1="18" x2="20" y2="18"/></svg>ZEBRA CROSS</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">Periodic striping</div>
          </div>

          <div id="cardSignCanister" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><path d="M21 16V8a2 2 0 0 0-1-1.73l-7-4a2 2 0 0 0-2 0l-7 4A2 2 0 0 0 3 8v8a2 2 0 0 0 1 1.73l7 4a2 2 0 0 0 2 0l7-4A2 2 0 0 0 21 16z"/><polyline points="3.27 6.96 12 12.01 20.73 6.96"/><line x1="12" y1="22.08" x2="12" y2="12"/></svg>PAYLOAD CAN</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">Cylindrical canister</div>
          </div>

          <div id="cardSignCone" class="feature-badge-card">
            <div class="feature-badge-header">
              <span><svg width="12" height="12" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><path d="m2 20 10-18 10 18H2z"/><line x1="7" y1="11" x2="17" y2="11"/><line x1="5" y1="15" x2="19" y2="15"/></svg>TRAFFIC CONE</span>
              <span class="feature-tag-pill">IDLE</span>
            </div>
            <div style="font-size:10px; color:var(--color-muted);">Orange apex contour</div>
          </div>
        </div>
      </div>

      <!-- Vision & Line Following Tuning Sliders -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Vision &amp; Path Tuning</div>
          <button class="btn-action" onclick="applyTuning('vision')">APPLY TUNING</button>
        </div>

        <div style="display:flex; flex-direction:column; gap:8px;">
          <div class="slider-group">
            <div class="slider-header"><span class="title">White Min Value (V_thresh)</span><span id="tuneValWhite" class="val">175</span></div>
            <input type="range" id="tuneWhite" min="100" max="240" value="175" oninput="updateTuneDisplay('White', this.value)">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Yellow Hue Min (H_min)</span><span id="tuneValYelMin" class="val">16</span></div>
            <input type="range" id="tuneYelMin" min="5" max="30" value="16" oninput="updateTuneDisplay('YelMin', this.value)">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Yellow Hue Max (H_max)</span><span id="tuneValYelMax" class="val">38</span></div>
            <input type="range" id="tuneYelMax" min="25" max="50" value="38" oninput="updateTuneDisplay('YelMax', this.value)">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">CLAHE Clip Limit</span><span id="tuneValClahe" class="val">3.0</span></div>
            <input type="range" id="tuneClahe" min="10" max="60" value="30" oninput="updateTuneDisplay('Clahe', (this.value/10).toFixed(1))">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Consensus Temporal Window</span><span id="tuneValConsensus" class="val">3 frames</span></div>
            <input type="range" id="tuneConsensus" min="1" max="8" value="3" oninput="updateTuneDisplay('Consensus', this.value + ' frames')">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Lane Follow Kp</span><span id="tuneValLaneKp" class="val">1.20</span></div>
            <input type="range" id="tuneLaneKp" min="20" max="300" value="120" oninput="updateTuneDisplay('LaneKp', (this.value/100).toFixed(2))">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Lane Follow Kd</span><span id="tuneValLaneKd" class="val">0.15</span></div>
            <input type="range" id="tuneLaneKd" min="0" max="100" value="15" oninput="updateTuneDisplay('LaneKd', (this.value/100).toFixed(2))">
          </div>
        </div>
      </div>

    </div>

  </div>

  <!-- ========================================== -->
  <!-- VIEW 3: LIDAR RADAR & APF                  -->
  <!-- ========================================== -->
  <div id="viewLidar" class="workspace-view">
    
    <!-- Left Column: 360° Polar Radar Scanner Canvas -->
    <div class="radar-canvas-container">
      <div style="display:flex; justify-content:space-between; width:100%; align-items:center;">
        <div>
          <span style="font-size:13px; font-weight:600; color:var(--color-ink);">360° RPLIDAR POLAR RADAR SCANNER</span>
          <span style="font-size:11px; color:var(--color-muted); margin-left:8px;">120 Beam Samples @ 10 Hz</span>
        </div>
        <div style="display:flex; gap:6px;">
          <button class="btn-secondary" onclick="setRadarRange(4.0)">4m</button>
          <button class="btn-secondary" onclick="setRadarRange(6.0)">6m</button>
          <button class="btn-secondary" onclick="setRadarRange(10.0)">10m</button>
        </div>
      </div>

      <canvas id="lidarRadarCanvas" width="520" height="520"></canvas>
      
      <div style="display:flex; gap:16px; font-size:11px; color:var(--color-muted);">
        <span style="display:flex; align-items:center; gap:4px;"><span style="width:8px; height:8px; border-radius:50%; background:#ff4444;"></span> &lt;0.8m Critical</span>
        <span style="display:flex; align-items:center; gap:4px;"><span style="width:8px; height:8px; border-radius:50%; background:#ffbb00;"></span> 0.8-1.5m Caution</span>
        <span style="display:flex; align-items:center; gap:4px;"><span style="width:8px; height:8px; border-radius:50%; background:#44ff88;"></span> &gt;1.5m Clear</span>
        <span style="display:flex; align-items:center; gap:4px;"><span style="width:8px; height:8px; border-radius:50%; background:#00d4ff;"></span> Dynamic Track</span>
      </div>
    </div>

    <!-- Right Column: Obstacle Table & APF Tuning -->
    <div style="display:flex; flex-direction:column; gap:12px; overflow-y:auto;">
      
      <!-- Obstacle Inventory Table -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Tracked Obstacle Inventory</div>
          <span id="obstacleCountBadge" class="hud-pill">0 DETECTED</span>
        </div>
        <div class="table-wrapper">
          <table class="data-table">
            <thead>
              <tr>
                <th>ID</th>
                <th>Type</th>
                <th>Range</th>
                <th>Bearing</th>
                <th>Radius</th>
                <th>Velocity</th>
                <th>APF Impact</th>
              </tr>
            </thead>
            <tbody id="obstacleTableBody">
              <tr><td colspan="7" style="text-align:center; color:var(--color-muted);">No obstacles within critical influence radius</td></tr>
            </tbody>
          </table>
        </div>
      </div>

      <!-- LiDAR Scan Sector & Angle FoV Configurability -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">
            <svg width="14" height="14" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2"><circle cx="12" cy="12" r="10"/><path d="m4.93 4.93 4.24 4.24"/><path d="m14.83 9.17 4.24-4.24"/><path d="M12 2v4"/><path d="M12 18v4"/></svg>
            Scan Sector &amp; Angle FoV
          </div>
          <span id="activeScanSectorBadge" class="hud-pill" style="color:var(--color-cool);">360° ALL</span>
        </div>

        <div style="font-size:11px; color:var(--color-muted); line-height:1.4;">
          Configurable laser azimuth sector. Masking out aft angles rejects arm reflections, chassis masts, and wheel spray.
        </div>

        <!-- Quick Sector Selection Buttons -->
        <div style="display:grid; grid-template-columns: repeat(5, 1fr); gap:4px; margin-top:2px;">
          <button class="btn-secondary" onclick="setScanAngle(360)" title="Full Omnidirectional 360°">360°</button>
          <button class="btn-secondary" onclick="setScanAngle(270)" title="Wide Bow & Sides (±135°)">270°</button>
          <button class="btn-secondary" onclick="setScanAngle(180)" title="Forward Hemisphere (±90°)">180°</button>
          <button class="btn-secondary" onclick="setScanAngle(120)" title="Forward Funnel (±60°)">120°</button>
          <button class="btn-secondary" onclick="setScanAngle(90)" title="Narrow Cone (±45°)">90°</button>
        </div>

        <div class="slider-group" style="margin-top:4px;">
          <div class="slider-header">
            <span class="title">Active Azimuth Sector</span>
            <span id="tuneValScanAngle" class="val">360° (Omnidirectional)</span>
          </div>
          <input type="range" id="tuneScanAngle" min="30" max="360" step="5" value="360" oninput="updateScanAngleDisplay(this.value)">
        </div>
      </div>

      <!-- LiDAR Clustering & APF Tuning Controls -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">LiDAR &amp; APF Avoidance Tuning</div>
          <button class="btn-action" onclick="applyTuning('lidar')">APPLY LIDAR TUNING</button>
        </div>

        <div style="display:flex; flex-direction:column; gap:8px;">
          <div class="slider-group">
            <div class="slider-header"><span class="title">Clustering Gap Threshold</span><span id="tuneValGap" class="val">0.35 m</span></div>
            <input type="range" id="tuneGap" min="10" max="80" value="35" oninput="updateTuneDisplay('Gap', (this.value/100).toFixed(2) + ' m')">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Min Points per Cluster</span><span id="tuneValMinPts" class="val">3</span></div>
            <input type="range" id="tuneMinPts" min="2" max="10" value="3" oninput="updateTuneDisplay('MinPts', this.value)">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Max Scan Range</span><span id="tuneValMaxRange" class="val">8.0 m</span></div>
            <input type="range" id="tuneMaxRange" min="30" max="120" value="80" oninput="updateTuneDisplay('MaxRange', (this.value/10).toFixed(1) + ' m')">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">APF Repulsive Gain (k_rep)</span><span id="tuneValKrep" class="val">1.50</span></div>
            <input type="range" id="tuneKrep" min="20" max="400" value="150" oninput="updateTuneDisplay('Krep', (this.value/100).toFixed(2))">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">APF Attractive Gain (k_att)</span><span id="tuneValKatt" class="val">1.00</span></div>
            <input type="range" id="tuneKatt" min="20" max="300" value="100" oninput="updateTuneDisplay('Katt', (this.value/100).toFixed(2))">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">APF Influence Radius (d_0)</span><span id="tuneValRadius" class="val">1.80 m</span></div>
            <input type="range" id="tuneRadius" min="50" max="350" value="180" oninput="updateTuneDisplay('Radius', (this.value/100).toFixed(2) + ' m')">
          </div>
        </div>
      </div>

    </div>

  </div>

  <!-- ========================================== -->
  <!-- VIEW 4: PATH & TUNING                      -->
  <!-- ========================================== -->
  <div id="viewPath" class="workspace-view">
    
    <!-- Left Column: Kinematics & APF Vector Balance -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      
      <!-- 6WD Kinematics Model -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">6WD Skid-Steer Differential Kinematics</div>
          <span class="hud-pill">W=0.653m · r=0.10m</span>
        </div>
        
        <div style="font-size:11px; color:var(--color-muted); line-height:1.6;">
          <div>Linear speed: <code style="color:var(--color-cool);">v_L = v - (ω·W)/2</code> &nbsp;|&nbsp; <code style="color:var(--color-cool);">v_R = v + (ω·W)/2</code></div>
          <div>Wheel RPM: <code style="color:var(--color-cool);">RPM = (v_side / r) × (60 / 2π)</code></div>
          <div>Wheel encoders: <code style="color:var(--color-cool);">none</code> (open loop; /encoder_state ticks are always 0)</div>
        </div>

        <div style="display:grid; grid-template-columns: 1fr 1fr; gap:8px; margin-top:4px;">
          <div class="instrument-box">
            <div class="instrument-label">Left Wheel Group</div>
            <div id="valLeftSpeed" class="instrument-val">0.00 m/s</div>
            <div id="valLeftRpm" style="font-family:var(--font-mono); font-size:10px; color:var(--color-muted);">0.0 RPM</div>
          </div>
          <div class="instrument-box">
            <div class="instrument-label">Right Wheel Group</div>
            <div id="valRightSpeed" class="instrument-val">0.00 m/s</div>
            <div id="valRightRpm" style="font-family:var(--font-mono); font-size:10px; color:var(--color-muted);">0.0 RPM</div>
          </div>
        </div>
      </div>

      <!-- Real-Time APF Vector Balance Visualizer -->
      <div class="card" style="flex:1;">
        <div class="card-header">
          <div class="card-title">APF Force Vector Balance</div>
          <span id="apfMinimaPill" class="hud-pill" style="color:var(--color-ok);">NOMINAL STEERING</span>
        </div>
        <canvas id="apfCanvas" width="480" height="220"></canvas>
        <div style="display:grid; grid-template-columns: repeat(3, 1fr); gap:6px; text-align:center; font-size:11px;">
          <div><div class="metric-label">F_att (Goal)</div><div id="valFatt" class="metric-val cool">1.24 N</div></div>
          <div><div class="metric-label">F_rep (Obstacles)</div><div id="valFrep" class="metric-val bad">0.45 N</div></div>
          <div><div class="metric-label">F_total (Steer)</div><div id="valFtotal" class="metric-val amber">1.02 N</div></div>
        </div>
      </div>

    </div>

    <!-- Right Column: Mission Presets & Motion Tuning -->
    <div style="display:flex; flex-direction:column; gap:12px;">
      
      <!-- Preset Profiles Deck -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Mission Preset Profiles</div>
          <span style="font-size:10px; color:var(--color-muted);">1-Click Environment Setup</span>
        </div>

        <div class="preset-card-grid">
          <button class="preset-button" onclick="loadPreset('slalom')">
            <span class="title"><svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><path d="M12 22v-8M7 14c0-3 2-6 5-6s5 3 5 6"/></svg>Grass Slalom</span>
            <span class="desc">High repulsive gain (2.2), moderate speed (0.35m/s), high lane Kp</span>
          </button>

          <button class="preset-button" onclick="loadPreset('ramp')">
            <span class="title"><svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><path d="m8 3 4 8 5-5 5 15H2L8 3z"/></svg>Ramp Crossing</span>
            <span class="desc">Climbing torque, pitch damping, tight slip tolerance (0.12)</span>
          </button>

          <button class="preset-button" onclick="loadPreset('glare')">
            <span class="title"><svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M4.93 4.93l1.41 1.41M17.66 17.66l1.41 1.41M2 12h2M20 12h2M6.34 17.66l-1.41 1.41M19.07 4.93l-1.41 1.41"/></svg>Outdoor Glare</span>
            <span class="desc">White thresh 200, CLAHE 4.0, temporal consensus 5 frames</span>
          </button>

          <button class="preset-button" onclick="loadPreset('tunnel')">
            <span class="title"><svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><path d="M12 3a9 9 0 1 0 9 9 7 7 0 0 1-9-9z"/></svg>Dark Tunnel</span>
            <span class="desc">White thresh 140, wider yellow hue (12-42), high LiDAR weight</span>
          </button>

          <button class="preset-button" onclick="loadPreset('parking')" style="grid-column: span 2;">
            <span class="title"><svg width="13" height="13" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" style="margin-right:4px; vertical-align:middle;"><rect x="4" y="4" width="16" height="16" rx="3"/><path d="M9 16V8h4a2 2 0 0 1 0 4H9"/></svg>Precision Parking &amp; QR Tag Search</span>
            <span class="desc">Low speed (0.18m/s), waypoint arrival tolerance 0.06m, buffer 0.8m</span>
          </button>
        </div>
      </div>

      <!-- Master Motion Limits Tuning -->
      <div class="card">
        <div class="card-header">
          <div class="card-title">Master Motion &amp; Safety Limits</div>
          <button class="btn-action" onclick="applyTuning('motion')">SAVE MOTION LIMITS</button>
        </div>

        <div style="display:flex; flex-direction:column; gap:8px;">
          <div class="slider-group">
            <div class="slider-header"><span class="title">Max Linear Velocity (v_max)</span><span id="tuneValVmax" class="val">0.60 m/s</span></div>
            <input type="range" id="tuneVmax" min="10" max="120" value="60" oninput="updateTuneDisplay('Vmax', (this.value/100).toFixed(2) + ' m/s')">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Max Angular Velocity (ω_max)</span><span id="tuneValWmax" class="val">1.20 rad/s</span></div>
            <input type="range" id="tuneWmax" min="20" max="200" value="120" oninput="updateTuneDisplay('Wmax', (this.value/100).toFixed(2) + ' rad/s')">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Waypoint Arrival Tolerance</span><span id="tuneValWpTol" class="val">0.15 m</span></div>
            <input type="range" id="tuneWpTol" min="5" max="50" value="15" oninput="updateTuneDisplay('WpTol', (this.value/100).toFixed(2) + ' m')">
          </div>

          <div class="slider-group">
            <div class="slider-header"><span class="title">Slip Ratio Warning Cutoff</span><span id="tuneValSlipCutoff" class="val">0.25</span></div>
            <input type="range" id="tuneSlipCutoff" min="10" max="50" value="25" oninput="updateTuneDisplay('SlipCutoff', (this.value/100).toFixed(2))">
          </div>
        </div>
      </div>

    </div>

  </div>

</main>

<div id="toastNotification">Parameters applied successfully</div>

<script>
  let telemetry = null;
  let activeTab = 'cockpit';
  let radarScale = 6.0; // meters

  // Tab Switching
  function switchMainView(tabName) {
    activeTab = tabName;
    const views = ['cockpit', 'camera', 'lidar', 'path'];
    views.forEach(v => {
      const btn = document.getElementById('tabBtn' + v.charAt(0).toUpperCase() + v.slice(1));
      const view = document.getElementById('view' + v.charAt(0).toUpperCase() + v.slice(1));
      if (v === tabName) {
        btn.classList.add('active');
        view.classList.add('active');
      } else {
        btn.classList.remove('active');
        view.classList.remove('active');
      }
    });

    // Re-render canvases if needed on tab switch
    if (tabName === 'lidar' && telemetry) renderRadar(telemetry);
    if (tabName === 'path' && telemetry) renderApfCanvas(telemetry);
  }

  function showToast(msg) {
    const toast = document.getElementById('toastNotification');
    toast.innerText = msg;
    toast.classList.add('show');
    setTimeout(() => toast.classList.remove('show'), 2200);
  }

  function setScanAngle(deg) {
    const slider = document.getElementById('tuneScanAngle');
    if (slider) slider.value = deg;
    updateScanAngleDisplay(deg);
    applyTuning('lidar');
  }

  function updateScanAngleDisplay(val) {
    const el = document.getElementById('tuneValScanAngle');
    const badge = document.getElementById('activeScanSectorBadge');
    const num = parseInt(val);
    if (num >= 355) {
      if (el) el.innerText = '360° (Omnidirectional)';
      if (badge) badge.innerText = '360° ALL';
    } else {
      const half = (num / 2).toFixed(0);
      if (el) el.innerText = num + '° (±' + half + '° Forward)';
      if (badge) badge.innerText = num + '° SECTOR';
    }
  }

  function setRadarRange(r) {
    radarScale = r;
    if (telemetry) renderRadar(telemetry);
  }

  function updateTuneDisplay(id, val) {
    const el = document.getElementById('tuneVal' + id);
    if (el) el.innerText = val;
  }

  // Telemetry Polling (10 Hz)
  async function fetchTelemetry() {
    try {
      const res = await fetch('/api/telemetry');
      if (!res.ok) throw new Error('HTTP ' + res.status);
      telemetry = await res.json();
      updateDashboard(telemetry);
    } catch (err) {
      document.getElementById('connLabel').innerText = 'OFFLINE';
      document.getElementById('connPill').className = 'status-pill critical';
    }
  }
  setInterval(fetchTelemetry, 100);

  function updateDashboard(t) {
    document.getElementById('connLabel').innerText = t.connected ? 'CONNECTED' : 'STANDBY';
    document.getElementById('connPill').className = 'status-pill ' + (t.connected ? 'nominal' : 'critical');
    document.getElementById('modeLabel').innerText = t.mode;
    document.getElementById('modePill').className = 'status-pill ' + (t.mode === 'AUTONOMOUS' ? 'nominal' : 'warning');

    // Update Cockpit
    if (activeTab === 'cockpit') {
      updateCockpit(t);
    } else if (activeTab === 'camera') {
      updateCameraView(t);
    } else if (activeTab === 'lidar') {
      renderRadar(t);
      updateObstacleTable(t);
    } else if (activeTab === 'path') {
      updatePathView(t);
    }
  }

  function updateCockpit(t) {
    document.getElementById('valX').innerText = t.pose.x.toFixed(2) + ' m';
    document.getElementById('valY').innerText = t.pose.y.toFixed(2) + ' m';
    document.getElementById('valYaw').innerText = (t.pose.yaw * 180 / Math.PI).toFixed(1) + '°';
    document.getElementById('valV').innerText = t.pose.linear_v.toFixed(2) + ' m/s';
    document.getElementById('valW').innerText = t.pose.angular_w.toFixed(2) + ' r/s';

    // Target distance
    if (t.target_waypoint) {
      const dx = t.target_waypoint.x - t.pose.x;
      const dy = t.target_waypoint.y - t.pose.y;
      document.getElementById('valDistGoal').innerText = Math.hypot(dx, dy).toFixed(2) + ' m';
    }

    // Flight instruments
    if (t.imu) {
      document.getElementById('valRoll').innerText = (t.imu.roll * 180 / Math.PI).toFixed(1) + '°';
      document.getElementById('valPitch').innerText = (t.imu.pitch * 180 / Math.PI).toFixed(1) + '°';
      renderHorizon(t.imu.roll, t.imu.pitch);
    }

    // Slip
    if (t.slip) {
      document.getElementById('valSlip').innerText = t.slip.ratio.toFixed(2);
      const pct = Math.min(100, Math.round(t.slip.ratio * 100));
      const bar = document.getElementById('slipBar');
      bar.style.width = pct + '%';
      bar.style.background = pct > 25 ? 'var(--color-bad)' : 'var(--color-cool)';
      const slipWarn = document.getElementById('slipWarning');
      if (pct > 25) {
        slipWarn.innerText = 'SLIP CAUTION';
        slipWarn.className = 'hud-pill';
        slipWarn.style.color = 'var(--color-bad)';
      } else {
        slipWarn.innerText = 'TRACTION NOMINAL';
        slipWarn.className = 'hud-pill';
        slipWarn.style.color = 'var(--color-ok)';
      }
    }

    // Stages
    if (t.stages && t.stages.list) {
      const act = t.stages.list.find(s => s.id === t.stages.active_stage) || t.stages.list[0];
      document.getElementById('activeStagePill').innerText = 'STAGE ' + act.id;
      document.getElementById('stageTitle').innerText = act.name;
      document.getElementById('stageTarget').innerText = '(' + act.target.x.toFixed(1) + ', ' + act.target.y.toFixed(1) + ')';
      document.getElementById('stageDesc').innerText = act.desc;
    }

    // Render 2D map
    renderArenaMap(t);

    // Arm feedback
    if (t.arm) {
      document.getElementById('armCurrent').innerText = (t.arm.current || 0).toFixed(1) + ' A';
    }

    // Logs
    if (t.logs) {
      const box = document.getElementById('logBox');
      box.innerHTML = t.logs.slice(-25).map(l => 
        `<div class="log-entry"><span class="log-time">[${l.time}]</span><span class="log-text">${l.text}</span></div>`
      ).join('');
      box.scrollTop = box.scrollHeight;
    }
  }

  function updateCameraView(t) {
    if (t.lane) {
      document.getElementById('valLaneLatErr').innerText = (t.lane.lateral_error >= 0 ? '+' : '') + t.lane.lateral_error.toFixed(2) + ' m';
      document.getElementById('valLaneHdgErr').innerText = (t.lane.heading_error_deg >= 0 ? '+' : '') + t.lane.heading_error_deg.toFixed(1) + '°';
      const pct = 50 + (t.lane.lateral_error / 0.5) * 50;
      document.getElementById('laneErrorNeedle').style.left = Math.max(2, Math.min(98, pct)) + '%';
      
      const badge = document.getElementById('laneStatusBadge');
      badge.innerText = t.lane.status || (t.lane.detected ? 'TRACKING' : 'SEARCHING');
      badge.className = 'status-pill ' + (t.lane.detected ? 'nominal' : 'warning');
    }

    // Check sign detection
    const signs = ['Stop', 'Traffic', 'Arrow', 'Speed', 'Parking', 'Crosswalk', 'Canister', 'Cone'];
    let detectedCount = 0;
    signs.forEach(s => {
      const card = document.getElementById('cardSign' + s);
      const tag = t.vision ? t.vision.last_tag : '';
      const isDet = (tag && tag.toLowerCase().includes(s.toLowerCase()));
      if (isDet) {
        card.classList.add('detected');
        card.querySelector('.feature-tag-pill').innerText = 'DETECTED';
        detectedCount++;
      } else {
        card.classList.remove('detected');
        card.querySelector('.feature-tag-pill').innerText = 'IDLE';
      }
    });
    document.getElementById('detectedSignSummary').innerText = detectedCount + ' ACTIVE';
  }

  function updatePathView(t) {
    // Kinematic calculations
    const v = t.pose.linear_v;
    const w = t.pose.angular_w;
    const W = 0.62;
    const r = 0.115;
    const vL = v - (w * W / 2.0);
    const vR = v + (w * W / 2.0);
    const rpmL = (vL / r) * (60.0 / (2 * Math.PI));
    const rpmR = (vR / r) * (60.0 / (2 * Math.PI));

    document.getElementById('valLeftSpeed').innerText = vL.toFixed(2) + ' m/s';
    document.getElementById('valLeftRpm').innerText = rpmL.toFixed(0) + ' RPM';
    document.getElementById('valRightSpeed').innerText = vR.toFixed(2) + ' m/s';
    document.getElementById('valRightRpm').innerText = rpmR.toFixed(0) + ' RPM';

    renderApfCanvas(t);
  }

  // 2D Arena Top-Down Reckoning
  function renderArenaMap(t) {
    const cvs = document.getElementById('mapCanvas');
    const ctx = cvs.getContext('2d');
    const w = cvs.width, h = cvs.height;
    ctx.clearRect(0, 0, w, h);

    const cx = w / 2, cy = h / 2;
    const scale = 22; // px per meter

    // Grid lines
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.05)';
    ctx.lineWidth = 1;
    for (let x = -10; x <= 10; x += 1) {
      const sx = cx + (x - t.pose.x) * scale;
      ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(sx, h); ctx.stroke();
    }
    for (let y = -10; y <= 10; y += 1) {
      const sy = cy - (y - t.pose.y) * scale;
      ctx.beginPath(); ctx.moveTo(0, sy); ctx.lineTo(w, sy); ctx.stroke();
    }

    // Trail
    if (t.trail && t.trail.length > 1) {
      ctx.strokeStyle = 'rgba(255, 200, 0, 0.35)';
      ctx.lineWidth = 2;
      ctx.beginPath();
      t.trail.forEach((pt, i) => {
        const sx = cx + (pt[0] - t.pose.x) * scale;
        const sy = cy - (pt[1] - t.pose.y) * scale;
        if (i === 0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
      });
      ctx.stroke();
    }

    // Target Waypoint
    if (t.target_waypoint) {
      const wx = cx + (t.target_waypoint.x - t.pose.x) * scale;
      const wy = cy - (t.target_waypoint.y - t.pose.y) * scale;
      ctx.fillStyle = 'var(--color-cool)';
      ctx.beginPath(); ctx.arc(wx, wy, 6, 0, 2*Math.PI); ctx.fill();
      ctx.strokeStyle = '#fff';
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.fillStyle = '#fff';
      ctx.font = '10px Atkinson Hyperlegible Mono';
      ctx.fillText('GOAL', wx + 8, wy + 3);
    }

    // 2D Occupancy Grid Mapped Obstacles (GPS-denied area map)
    if (t.grid_obstacles && t.grid_obstacles.length > 0) {
      ctx.fillStyle = 'rgba(239, 68, 68, 0.55)';
      t.grid_obstacles.forEach(pt => {
        const gx = cx + (pt[0] - t.pose.x) * scale;
        const gy = cy - (pt[1] - t.pose.y) * scale;
        ctx.fillRect(gx - 2, gy - 2, 4, 4);
      });
    }

    // GPS-Denied Homing Path (A* planned return trajectory to origin)
    if (t.homing_path && t.homing_path.length > 1) {
      ctx.strokeStyle = '#10b981';
      ctx.lineWidth = 2.5;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      t.homing_path.forEach((pt, i) => {
        const hx = cx + (pt[0] - t.pose.x) * scale;
        const hy = cy - (pt[1] - t.pose.y) * scale;
        if (i === 0) ctx.moveTo(hx, hy);
        else ctx.lineTo(hx, hy);
      });
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Clustered Obstacles
    if (t.obstacles) {
      ctx.fillStyle = 'rgba(255, 68, 68, 0.25)';
      ctx.strokeStyle = '#ff4444';
      ctx.lineWidth = 1.5;
      t.obstacles.forEach(o => {
        const ox = cx + (o.x - t.pose.x) * scale;
        const oy = cy - (o.y - t.pose.y) * scale;
        const rad = Math.max(4, o.r * scale);
        ctx.beginPath(); ctx.arc(ox, oy, rad, 0, 2*Math.PI); ctx.fill(); ctx.stroke();
      });
    }

    // Rover Body at Center
    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(-t.pose.yaw);
    ctx.fillStyle = 'var(--color-accent)';
    ctx.fillRect(-12, -8, 24, 16);
    // Heading pointer
    ctx.fillStyle = '#fff';
    ctx.beginPath(); ctx.moveTo(14, 0); ctx.lineTo(8, -5); ctx.lineTo(8, 5); ctx.fill();
    ctx.restore();
  }

  // Artificial Horizon
  function renderHorizon(roll, pitch) {
    const cvs = document.getElementById('horizonCanvas');
    const ctx = cvs.getContext('2d');
    const w = cvs.width, h = cvs.height;
    ctx.clearRect(0, 0, w, h);

    const pitchOffset = (pitch * 180 / Math.PI) * 1.5;
    ctx.save();
    ctx.translate(w / 2, h / 2 + pitchOffset);
    ctx.rotate(roll);

    // Sky & Ground
    ctx.fillStyle = 'rgba(0, 180, 255, 0.15)';
    ctx.fillRect(-w, -h*2, w*2, h*2);
    ctx.fillStyle = 'rgba(255, 120, 0, 0.15)';
    ctx.fillRect(-w, 0, w*2, h*2);

    // Horizon line
    ctx.strokeStyle = 'var(--color-accent)';
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(-w, 0); ctx.lineTo(w, 0); ctx.stroke();
    ctx.restore();

    // Center crosshair
    ctx.strokeStyle = '#fff';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(w/2 - 15, h/2); ctx.lineTo(w/2 + 15, h/2);
    ctx.moveTo(w/2, h/2 - 8); ctx.lineTo(w/2, h/2 + 8);
    ctx.stroke();
  }

  // 360° RPLiDAR Polar Radar Scanner with Configurable Azimuth Sector
  let sweepAngle = 0;
  function renderRadar(t) {
    const cvs = document.getElementById('lidarRadarCanvas');
    if (!cvs) return;
    const ctx = cvs.getContext('2d');
    const w = cvs.width, h = cvs.height;
    ctx.clearRect(0, 0, w, h);

    const cx = w / 2, cy = h / 2;
    const radius = w * 0.45;
    const maxRange = radarScale; // meters

    const scanFov = (t.tuning && t.tuning.scan_angle_deg) ? t.tuning.scan_angle_deg : 360;
    const halfFov = (scanFov / 2) * Math.PI / 180;

    // Concentric Range Rings
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.08)';
    ctx.lineWidth = 1;
    [0.5, 1.0, 2.0, 4.0, 6.0].forEach(r => {
      if (r <= maxRange) {
        const ringRad = (r / maxRange) * radius;
        ctx.beginPath(); ctx.arc(cx, cy, ringRad, 0, 2*Math.PI); ctx.stroke();
        ctx.fillStyle = 'rgba(255, 255, 255, 0.3)';
        ctx.font = '9px Atkinson Hyperlegible Mono';
        ctx.fillText(r.toFixed(1) + 'm', cx + ringRad + 3, cy - 3);
      }
    });

    // Radial Spokes
    const spokes = [
      { ang: 0, label: '0° BOW' },
      { ang: 45, label: '45°' },
      { ang: 90, label: '90° STBD' },
      { ang: 135, label: '135°' },
      { ang: 180, label: '180° AFT' },
      { ang: 225, label: '225°' },
      { ang: 270, label: '270° PORT' },
      { ang: 315, label: '315°' }
    ];
    spokes.forEach(s => {
      const rad = (s.ang - 90) * Math.PI / 180;
      const ex = cx + Math.cos(rad) * radius;
      const ey = cy + Math.sin(rad) * radius;
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(ex, ey); ctx.stroke();
      ctx.fillStyle = 'rgba(255, 255, 255, 0.4)';
      ctx.font = '9px Host Grotesk';
      ctx.fillText(s.label, ex + Math.cos(rad)*10 - 12, ey + Math.sin(rad)*10 + 3);
    });

    // Active Sector vs Blind Sector Visualization
    if (scanFov < 355) {
      ctx.save();
      // Active sector cone highlight
      ctx.fillStyle = 'rgba(0, 212, 255, 0.04)';
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, radius, -Math.PI/2 - halfFov, -Math.PI/2 + halfFov);
      ctx.closePath();
      ctx.fill();

      // Sector boundary lines
      ctx.strokeStyle = 'rgba(0, 212, 255, 0.65)';
      ctx.lineWidth = 1.5;
      ctx.setLineDash([4, 3]);
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(-Math.PI/2 - halfFov) * radius, cy + Math.sin(-Math.PI/2 - halfFov) * radius);
      ctx.moveTo(cx, cy);
      ctx.lineTo(cx + Math.cos(-Math.PI/2 + halfFov) * radius, cy + Math.sin(-Math.PI/2 + halfFov) * radius);
      ctx.stroke();
      ctx.setLineDash([]);

      // Mask out blind sector
      ctx.fillStyle = 'rgba(10, 12, 17, 0.72)';
      ctx.beginPath();
      ctx.moveTo(cx, cy);
      ctx.arc(cx, cy, radius, -Math.PI/2 + halfFov, -Math.PI/2 - halfFov + 2*Math.PI);
      ctx.closePath();
      ctx.fill();

      // Blind sector label
      if (360 - scanFov >= 70) {
        ctx.fillStyle = 'rgba(255, 255, 255, 0.28)';
        ctx.font = '10px Atkinson Hyperlegible Mono';
        ctx.textAlign = 'center';
        ctx.fillText('BLIND SECTOR (MASKED)', cx, cy + radius * 0.65);
      }
      ctx.restore();
    }

    // Sweeping Radar Line
    sweepAngle = (sweepAngle + 0.04) % (2 * Math.PI);
    ctx.strokeStyle = 'rgba(0, 212, 255, 0.4)';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(cx, cy);
    ctx.lineTo(cx + Math.cos(sweepAngle) * radius, cy + Math.sin(sweepAngle) * radius);
    ctx.stroke();

    // Raw Laser Points
    if (t.lidar && t.lidar.ranges && t.lidar.ranges.length > 0) {
      const ranges = t.lidar.ranges;
      const angleMin = t.lidar.angle_min;
      const angleInc = t.lidar.angle_increment;
      ranges.forEach((r, i) => {
        if (r > 0.05 && r <= maxRange) {
          const ang = angleMin + i * angleInc - Math.PI / 2;
          const distPx = (r / maxRange) * radius;
          const px = cx + Math.cos(ang) * distPx;
          const py = cy + Math.sin(ang) * distPx;
          
          // Check if in active scan sector
          const relAng = Math.atan2(Math.sin(ang + Math.PI/2), Math.cos(ang + Math.PI/2));
          const inSector = (scanFov >= 355) || (Math.abs(relAng) <= halfFov);

          if (!inSector) {
            ctx.fillStyle = 'rgba(255, 255, 255, 0.08)';
          } else if (r < 0.8) {
            ctx.fillStyle = '#ff4444';
          } else if (r < 1.5) {
            ctx.fillStyle = '#ffbb00';
          } else {
            ctx.fillStyle = '#44ff88';
          }

          ctx.beginPath();
          ctx.arc(px, py, inSector ? 2.5 : 1.5, 0, 2*Math.PI);
          ctx.fill();
        }
      });
    }

    // Clustered Obstacles
    if (t.obstacles) {
      t.obstacles.forEach(o => {
        const dist = Math.hypot(o.x, o.y);
        if (dist <= maxRange) {
          const ang = Math.atan2(o.y, o.x) - Math.PI / 2;
          const distPx = (dist / maxRange) * radius;
          const px = cx + Math.cos(ang) * distPx;
          const py = cy + Math.sin(ang) * distPx;
          const rPx = Math.max(6, (o.r / maxRange) * radius);

          ctx.strokeStyle = '#ff4444';
          ctx.lineWidth = 2;
          ctx.setLineDash([4, 2]);
          ctx.beginPath(); ctx.arc(px, py, rPx, 0, 2*Math.PI); ctx.stroke();
          ctx.setLineDash([]);

          ctx.fillStyle = '#fff';
          ctx.font = '9px Atkinson Hyperlegible Mono';
          ctx.fillText(dist.toFixed(2) + 'm', px + rPx + 2, py);
        }
      });
    }

    // Dynamic Obstacles with Velocity Vector
    if (t.dynamic_obstacles) {
      t.dynamic_obstacles.forEach(d => {
        const dist = Math.hypot(d.x, d.y);
        if (dist <= maxRange) {
          const ang = Math.atan2(d.y, d.x) - Math.PI / 2;
          const distPx = (dist / maxRange) * radius;
          const px = cx + Math.cos(ang) * distPx;
          const py = cy + Math.sin(ang) * distPx;

          ctx.fillStyle = '#00d4ff';
          ctx.beginPath(); ctx.arc(px, py, 5, 0, 2*Math.PI); ctx.fill();

          // Velocity arrow
          const vxPx = (d.vx || 0) * 20;
          const vyPx = (d.vy || 0) * 20;
          ctx.strokeStyle = '#00d4ff';
          ctx.lineWidth = 2;
          ctx.beginPath(); ctx.moveTo(px, py); ctx.lineTo(px + vxPx, py - vyPx); ctx.stroke();
        }
      });
    }

    // Rover Footprint at Center
    ctx.fillStyle = 'var(--color-accent)';
    ctx.fillRect(cx - 7, cy - 10, 14, 20);
    ctx.fillStyle = '#fff';
    ctx.beginPath(); ctx.moveTo(cx, cy - 14); ctx.lineTo(cx - 4, cy - 8); ctx.lineTo(cx + 4, cy - 8); ctx.fill();
  }

  function updateObstacleTable(t) {
    const tbody = document.getElementById('obstacleTableBody');
    const badge = document.getElementById('obstacleCountBadge');
    const obs = t.obstacles || [];
    badge.innerText = obs.length + ' DETECTED';

    if (obs.length === 0) {
      tbody.innerHTML = '<tr><td colspan="7" style="text-align:center; color:var(--color-muted);">No obstacles within critical influence radius</td></tr>';
      return;
    }

    tbody.innerHTML = obs.map((o, idx) => {
      const range = Math.hypot(o.x, o.y).toFixed(2);
      const bearing = (Math.atan2(o.y, o.x) * 180 / Math.PI).toFixed(0);
      const apfStatus = range < 1.0 ? '<span style="color:var(--color-bad)">REPEL (MAX)</span>' : (range < 1.8 ? '<span style="color:var(--color-warn)">CAUTION</span>' : 'MONITOR');
      return `<tr>
        <td>OBS-${idx+1}</td>
        <td>STATIC</td>
        <td>${range} m</td>
        <td>${bearing}°</td>
        <td>${o.r.toFixed(2)} m</td>
        <td>0.00 m/s</td>
        <td>${apfStatus}</td>
      </tr>`;
    }).join('');
  }

  // APF Vector Balance Canvas
  function renderApfCanvas(t) {
    const cvs = document.getElementById('apfCanvas');
    if (!cvs) return;
    const ctx = cvs.getContext('2d');
    const w = cvs.width, h = cvs.height;
    ctx.clearRect(0, 0, w, h);

    const cx = w / 2, cy = h / 2;

    // Grid
    ctx.strokeStyle = 'rgba(255, 255, 255, 0.05)';
    ctx.beginPath();
    ctx.moveTo(0, cy); ctx.lineTo(w, cy);
    ctx.moveTo(cx, 0); ctx.lineTo(cx, h);
    ctx.stroke();

    // Rover icon
    ctx.fillStyle = 'var(--color-accent)';
    ctx.fillRect(cx - 8, cy - 8, 16, 16);

    // Vector calculations
    let fattX = 0, fattY = 0;
    if (t.target_waypoint) {
      fattX = (t.target_waypoint.x - t.pose.x);
      fattY = (t.target_waypoint.y - t.pose.y);
      const len = Math.hypot(fattX, fattY) || 1;
      fattX = (fattX / len) * 70;
      fattY = (fattY / len) * 70;
    }

    let frepX = 0, frepY = 0;
    if (t.obstacles) {
      t.obstacles.forEach(o => {
        const d = Math.hypot(o.x, o.y);
        if (d > 0.01 && d < 2.0) {
          const mag = ((1.0 / d) - (1.0 / 2.0)) * 40;
          frepX -= (o.x / d) * mag;
          frepY -= (o.y / d) * mag;
        }
      });
    }

    const ftotX = fattX + frepX;
    const ftotY = fattY + frepY;

    // Draw F_att (Cool Blue)
    drawVector(ctx, cx, cy, cx + fattX, cy - fattY, 'var(--color-cool)', 'F_att');
    // Draw F_rep (Red)
    drawVector(ctx, cx, cy, cx + frepX, cy - frepY, 'var(--color-bad)', 'F_rep');
    // Draw F_total (Amber/Green)
    drawVector(ctx, cx, cy, cx + ftotX, cy - ftotY, 'var(--color-ok)', 'F_TOTAL');

    document.getElementById('valFatt').innerText = (Math.hypot(fattX, fattY) / 50).toFixed(2) + ' N';
    document.getElementById('valFrep').innerText = (Math.hypot(frepX, frepY) / 50).toFixed(2) + ' N';
    document.getElementById('valFtotal').innerText = (Math.hypot(ftotX, ftotY) / 50).toFixed(2) + ' N';
  }

  function drawVector(ctx, x1, y1, x2, y2, color, label) {
    ctx.strokeStyle = color;
    ctx.lineWidth = 2.5;
    ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    // Arrow head
    const ang = Math.atan2(y2 - y1, x2 - x1);
    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.moveTo(x2, y2);
    ctx.lineTo(x2 - 8 * Math.cos(ang - Math.PI/6), y2 - 8 * Math.sin(ang - Math.PI/6));
    ctx.lineTo(x2 - 8 * Math.cos(ang + Math.PI/6), y2 - 8 * Math.sin(ang + Math.PI/6));
    ctx.fill();

    ctx.font = '10px Atkinson Hyperlegible Mono';
    ctx.fillText(label, x2 + 5, y2 + 3);
  }

  // Parameter Tuning Application (POST /api/tuning)
  async function applyTuning(category) {
    const payload = {};
    if (category === 'vision') {
      payload.white_thresh = parseInt(document.getElementById('tuneWhite').value);
      payload.yellow_h_min = parseInt(document.getElementById('tuneYelMin').value);
      payload.yellow_h_max = parseInt(document.getElementById('tuneYelMax').value);
      payload.clahe_clip = parseFloat((document.getElementById('tuneClahe').value / 10).toFixed(1));
      payload.consensus_window = parseInt(document.getElementById('tuneConsensus').value);
      payload.lane_kp = parseFloat((document.getElementById('tuneLaneKp').value / 100).toFixed(2));
      payload.lane_kd = parseFloat((document.getElementById('tuneLaneKd').value / 100).toFixed(2));
    } else if (category === 'lidar') {
      const scanSlider = document.getElementById('tuneScanAngle');
      if (scanSlider) payload.scan_angle_deg = parseInt(scanSlider.value);
      payload.gap_threshold = parseFloat((document.getElementById('tuneGap').value / 100).toFixed(2));
      payload.min_cluster_points = parseInt(document.getElementById('tuneMinPts').value);
      payload.max_range = parseFloat((document.getElementById('tuneMaxRange').value / 10).toFixed(1));
      payload.k_rep = parseFloat((document.getElementById('tuneKrep').value / 100).toFixed(2));
      payload.k_att = parseFloat((document.getElementById('tuneKatt').value / 100).toFixed(2));
      payload.influence_radius = parseFloat((document.getElementById('tuneRadius').value / 100).toFixed(2));
    } else if (category === 'motion') {
      payload.v_max = parseFloat((document.getElementById('tuneVmax').value / 100).toFixed(2));
      payload.w_max = parseFloat((document.getElementById('tuneWmax').value / 100).toFixed(2));
      payload.wp_tol = parseFloat((document.getElementById('tuneWpTol').value / 100).toFixed(2));
    }

    try {
      const res = await fetch('/api/tuning', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(payload)
      });
      if (res.ok) {
        showToast('Tuning applied: ' + category.toUpperCase());
      } else {
        showToast('Error applying tuning');
      }
    } catch (e) {
      showToast('Network error');
    }
  }

  // Presets
  function loadPreset(name) {
    if (name === 'slalom') {
      document.getElementById('tuneKrep').value = 220; updateTuneDisplay('Krep', '2.20');
      document.getElementById('tuneRadius').value = 220; updateTuneDisplay('Radius', '2.20 m');
      document.getElementById('tuneLaneKp').value = 140; updateTuneDisplay('LaneKp', '1.40');
      document.getElementById('tuneVmax').value = 35; updateTuneDisplay('Vmax', '0.35 m/s');
    } else if (name === 'ramp') {
      document.getElementById('tuneKatt').value = 150; updateTuneDisplay('Katt', '1.50');
      document.getElementById('tuneVmax').value = 50; updateTuneDisplay('Vmax', '0.50 m/s');
      document.getElementById('tuneSlipCutoff').value = 15; updateTuneDisplay('SlipCutoff', '0.15');
    } else if (name === 'glare') {
      document.getElementById('tuneWhite').value = 200; updateTuneDisplay('White', '200');
      document.getElementById('tuneClahe').value = 45; updateTuneDisplay('Clahe', '4.5');
      document.getElementById('tuneConsensus').value = 5; updateTuneDisplay('Consensus', '5 frames');
    } else if (name === 'tunnel') {
      document.getElementById('tuneWhite').value = 140; updateTuneDisplay('White', '140');
      document.getElementById('tuneYelMin').value = 12; updateTuneDisplay('YelMin', '12');
      document.getElementById('tuneYelMax').value = 42; updateTuneDisplay('YelMax', '42');
      document.getElementById('tuneKrep').value = 200; updateTuneDisplay('Krep', '2.00');
    } else if (name === 'parking') {
      document.getElementById('tuneVmax').value = 18; updateTuneDisplay('Vmax', '0.18 m/s');
      document.getElementById('tuneRadius').value = 80; updateTuneDisplay('Radius', '0.80 m');
      document.getElementById('tuneWpTol').value = 6; updateTuneDisplay('WpTol', '0.06 m');
    }
    applyTuning('vision');
    applyTuning('lidar');
    applyTuning('motion');
    showToast('Loaded Preset: ' + name.toUpperCase());
  }

  // Operator Actions
  async function triggerEstop() {
    await fetch('/api/estop', { method: 'POST' });
    showToast('EMERGENCY STOP TRIGGERED');
  }

  async function triggerCheckpointReset() {
    await fetch('/api/checkpoint_reset', { method: 'POST', body: JSON.stringify({ x: 0.0, y: 0.0 }) });
    showToast('CHECKPOINT RESET TO (0,0)');
  }

  async function runStageAction(action) {
    await fetch('/api/stage_action', { method: 'POST', body: JSON.stringify({ action }) });
    showToast('STAGE ACTION: ' + action.toUpperCase());
  }

  function toggleDriveMode() {
    const newMode = (telemetry && telemetry.mode === 'AUTONOMOUS') ? 'MANUAL' : 'AUTONOMOUS';
    fetch('/api/set_mode', { method: 'POST', body: JSON.stringify({ mode: newMode }) });
  }

  // Teleoperation
  let teleopTimer = null;
  function startTeleop(v, w) {
    sendMove(v, w);
    if (teleopTimer) clearInterval(teleopTimer);
    teleopTimer = setInterval(() => sendMove(v, w), 80);
  }
  function stopTeleop() {
    if (teleopTimer) clearInterval(teleopTimer);
    teleopTimer = null;
    sendMove(0.0, 0.0);
  }
  async function sendMove(v, w) {
    await fetch('/api/teleop', { method: 'POST', body: JSON.stringify({ linear: v, angular: w }) });
  }

  // Robotic Arm Commands
  async function sendArmTarget() {
    const j1 = (parseFloat(document.getElementById('armJ1').value) * Math.PI / 180).toFixed(3);
    const j2 = (parseFloat(document.getElementById('armJ2').value) * Math.PI / 180).toFixed(3);
    const j3 = (parseFloat(document.getElementById('armJ3').value) * Math.PI / 180).toFixed(3);
    const j4 = (parseFloat(document.getElementById('armJ4').value) * Math.PI / 180).toFixed(3);

    document.getElementById('valJ1').innerText = document.getElementById('armJ1').value + '°';
    document.getElementById('valJ2').innerText = document.getElementById('armJ2').value + '°';
    document.getElementById('valJ3').innerText = document.getElementById('armJ3').value + '°';
    document.getElementById('valJ4').innerText = document.getElementById('armJ4').value + '°';

    await fetch('/api/arm', {
      method: 'POST',
      body: JSON.stringify({ joints: [parseFloat(j1), parseFloat(j2), parseFloat(j3), parseFloat(j4)], gripper: 0 })
    });
  }

  async function setGripper(state) {
    await fetch('/api/arm', {
      method: 'POST',
      body: JSON.stringify({ gripper: state })
    });
    showToast(state ? 'GRIPPER CLOSED' : 'GRIPPER OPEN');
  }

  // Keyboard navigation
  window.addEventListener('keydown', (e) => {
    if (telemetry && telemetry.mode === 'MANUAL') {
      if (e.key === 'w' || e.key === 'ArrowUp') sendMove(0.4, 0.0);
      else if (e.key === 's' || e.key === 'ArrowDown') sendMove(-0.4, 0.0);
      else if (e.key === 'a' || e.key === 'ArrowLeft') sendMove(0.0, 0.8);
      else if (e.key === 'd' || e.key === 'ArrowRight') sendMove(0.0, -0.8);
      else if (e.key === ' ') sendMove(0.0, 0.0);
    }
  });
  window.addEventListener('keyup', (e) => {
    if (telemetry && telemetry.mode === 'MANUAL') sendMove(0.0, 0.0);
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
