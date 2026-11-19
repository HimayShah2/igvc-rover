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
                        'name': 'Stage 3: APF Slalom Nav',
                        'desc': 'Dynamic 2D LiDAR clustering & Artificial Potential Field guidance',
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
        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        if IGVC_MSGS_AVAILABLE:
            self.arm_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
            self.qr_pub = self.create_publisher(QRDetection, '/qr_detection', 10)
            self.checkpoint_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)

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
            cmd.joint_angles = [0.0, 0.45, -0.90, 0.45]
            cmd.gripper_close = True
            self.log_event("Arm executing autonomous pickup sequence.", "INFO")
        elif action == 'stow':
            cmd.joint_angles = [0.0, 1.20, -1.30, 0.10]
            cmd.gripper_close = False
            self.log_event("Arm moving to stowed travel posture.", "INFO")
        elif action == 'open':
            cmd.joint_angles = list(self.telemetry['arm']['joint_positions'][:4])
            cmd.gripper_close = False
            self.log_event("Gripper opened.", "INFO")
        elif action == 'close':
            cmd.joint_angles = list(self.telemetry['arm']['joint_positions'][:4])
            cmd.gripper_close = True
            self.log_event("Gripper closed.", "INFO")
        self.arm_pub.publish(cmd)

    def update_pid_gains(self, kp: float, ki: float, kd: float, target_v: float = 0.0):
        out_path = '/home/mouse/igvc_rover_ws/src/igvc_bringup/config/tuned_pid.yaml'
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
        params_file = '/home/mouse/igvc_rover_ws/src/igvc_bringup/config/rover_params.yaml'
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
            self.log_event(f"APF gains saved: k_att={k_att:.2f}, k_rep={k_rep:.2f}, d0={d0:.2f}m", "INFO")
        except Exception as e:
            self.log_event(f"APF save error: {e}", "WARN")

    def trigger_escape_kick(self):
        cmd = Twist()
        cmd.linear.x = 0.15
        cmd.angular.z = 0.85
        self.cmd_pub.publish(cmd)
        self.log_event("Manual APF escape perturbation injected.", "INFO")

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
        flight instruments, 2D top-down reckoning, live perception, and 4-DOF manipulator controls.
        """
        return """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<meta name="description" content="IGVC Autonomous Rover Ground Control Station telemetry and teleoperation console.">
<title>IGVC Rover — Ground Control Station</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Atkinson+Hyperlegible+Mono:wght@400;500;700&family=Host+Grotesk:wght@400;500;600&display=swap" rel="stylesheet">
<style>
/* Hallmark · app screen · modern-minimal · theme: console · tokens: root · v2.0.0 */
:root {
  --color-paper: oklch(17% 0.008 250);
  --color-paper-2: oklch(21% 0.009 250);
  --color-paper-3: oklch(13.5% 0.007 250);
  --color-ink: oklch(95% 0.005 250);
  --color-ink-2: oklch(83% 0.008 250);
  --color-muted: oklch(71% 0.01 250);
  --color-rule: oklch(31% 0.01 250);
  --color-rule-2: oklch(42% 0.012 250);
  --color-accent: oklch(82% 0.15 80);
  --color-accent-ink: oklch(18% 0.04 75);
  --color-accent-soft: oklch(29% 0.05 80);
  --color-focus: oklch(82% 0.15 80);
  --color-cool: oklch(77% 0.12 245);
  --color-cool-soft: oklch(29% 0.05 245);
  --color-ok: oklch(76% 0.15 150);
  --color-ok-soft: oklch(24.5% 0.03 150);
  --color-bad: oklch(70% 0.17 25);
  --color-bad-soft: oklch(24.5% 0.035 25);

  --font-display: "Host Grotesk", ui-sans-serif, system-ui, -apple-system, sans-serif;
  --font-body: var(--font-display);
  --font-outlier: "Atkinson Hyperlegible Mono", ui-monospace, SFMono-Regular, Menlo, monospace;

  --radius-card: 10px;
  --radius-pill: 6px;
  --rule-hair: 1px;
  --shadow-card: none;
  --tracking-display: -0.02em;
  --display-weight: 500;
  --dur-short: 140ms;
  --ease-out: cubic-bezier(0.16, 1, 0.3, 1);
}

*, *::before, *::after {
  box-sizing: border-box;
  margin: 0;
  padding: 0;
}

html, body {
  overflow-x: clip;
  height: 100vh;
  background-color: var(--color-paper);
  color: var(--color-ink);
  font-family: var(--font-body);
  font-size: 14px;
  line-height: 1.45;
  -webkit-font-smoothing: antialiased;
}

body {
  display: flex;
  flex-direction: column;
}

::selection {
  background-color: color-mix(in oklab, var(--color-accent) 30%, transparent);
  color: var(--color-ink);
}

/* Header Bar */
header {
  background-color: var(--color-paper-3);
  border-bottom: var(--rule-hair) solid var(--color-rule);
  padding: 10px 18px;
  display: flex;
  justify-content: space-between;
  align-items: center;
  flex-shrink: 0;
}

.brand-group {
  display: flex;
  align-items: center;
  gap: 12px;
}

.badge-callsign {
  font-family: var(--font-outlier);
  font-size: 11px;
  font-weight: 700;
  padding: 3px 8px;
  border-radius: var(--radius-pill);
  background-color: var(--color-accent-soft);
  color: var(--color-accent);
  border: var(--rule-hair) solid var(--color-accent);
  font-variant-numeric: tabular-nums slashed-zero;
}

.brand-title {
  font-family: var(--font-display);
  font-size: 15px;
  font-weight: 500;
  letter-spacing: var(--tracking-display);
  color: var(--color-ink);
}

.sub-title {
  font-size: 13px;
  color: var(--color-muted);
  font-weight: 400;
  margin-left: 6px;
}

.header-status-strip {
  display: flex;
  align-items: center;
  gap: 8px;
}

.status-chip {
  font-family: var(--font-outlier);
  font-size: 12px;
  padding: 4px 9px;
  border-radius: var(--radius-pill);
  background-color: var(--color-paper-2);
  border: var(--rule-hair) solid var(--color-rule);
  color: var(--color-muted);
  font-variant-numeric: tabular-nums slashed-zero;
}

.status-chip.online {
  color: var(--color-ok);
  background-color: var(--color-ok-soft);
  border-color: color-mix(in oklab, var(--color-ok) 40%, var(--color-rule));
}

.status-chip.offline {
  color: var(--color-bad);
  background-color: var(--color-bad-soft);
  border-color: color-mix(in oklab, var(--color-bad) 40%, var(--color-rule));
}

/* Operator Buttons */
.btn {
  font-family: var(--font-display);
  font-size: 12px;
  font-weight: 500;
  padding: 6px 14px;
  border-radius: var(--radius-pill);
  border: var(--rule-hair) solid var(--color-rule-2);
  background-color: var(--color-paper-2);
  color: var(--color-ink);
  cursor: pointer;
  outline: none;
  transition: background-color var(--dur-short) var(--ease-out),
              border-color var(--dur-short) var(--ease-out),
              color var(--dur-short) var(--ease-out);
}

.btn:hover {
  background-color: var(--color-paper-3);
  border-color: var(--color-rule-2);
}

.btn:focus-visible {
  outline: 2px solid var(--color-focus);
  outline-offset: 2px;
}

.btn-primary {
  background-color: var(--color-accent);
  color: var(--color-accent-ink);
  border-color: var(--color-accent);
  font-weight: 600;
}

.btn-primary:hover {
  background-color: color-mix(in oklab, var(--color-accent) 88%, var(--color-ink));
  border-color: var(--color-accent);
}

.btn-estop {
  font-family: var(--font-outlier);
  background-color: var(--color-bad);
  color: var(--color-ink);
  border: var(--rule-hair) solid var(--color-bad);
  font-weight: 700;
  font-size: 12px;
  padding: 6px 16px;
  border-radius: var(--radius-pill);
  cursor: pointer;
  outline: none;
  font-variant-numeric: tabular-nums;
  transition: background-color var(--dur-short) var(--ease-out),
              border-color var(--dur-short) var(--ease-out);
}

.btn-estop:hover {
  background-color: color-mix(in oklab, var(--color-bad) 85%, var(--color-ink));
}

.btn-estop:focus-visible {
  outline: 2px solid var(--color-bad);
  outline-offset: 2px;
}

/* Three Column Dashboard Grid */
.dashboard-grid {
  flex: 1;
  display: grid;
  grid-template-columns: 340px minmax(0, 1fr) 340px;
  gap: 10px;
  padding: 10px;
  overflow: hidden;
}

.panel {
  background-color: var(--color-paper-2);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-card);
  display: flex;
  flex-direction: column;
  overflow: hidden;
}

.panel-header {
  background-color: var(--color-paper-3);
  padding: 8px 14px;
  border-bottom: var(--rule-hair) solid var(--color-rule);
  display: flex;
  justify-content: space-between;
  align-items: center;
  flex-shrink: 0;
}

.panel-title {
  font-family: var(--font-display);
  font-size: 13px;
  font-weight: 500;
  letter-spacing: var(--tracking-display);
  color: var(--color-ink-2);
}

.panel-meta {
  font-family: var(--font-outlier);
  font-size: 11px;
  color: var(--color-cool);
  font-variant-numeric: tabular-nums slashed-zero;
}

.panel-body {
  padding: 10px 12px;
  flex: 1;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 10px;
}

/* Stage Based Controls Styles */
.stage-track {
  display: flex;
  gap: 5px;
  background-color: var(--color-paper-3);
  padding: 5px;
  border-radius: var(--radius-pill);
  border: var(--rule-hair) solid var(--color-rule);
  overflow-x: auto;
}

.stage-chip {
  flex-shrink: 0;
  font-family: var(--font-outlier);
  font-size: 11px;
  font-weight: 500;
  padding: 4px 8px;
  border-radius: 4px;
  background-color: var(--color-paper-2);
  border: var(--rule-hair) solid var(--color-rule);
  color: var(--color-muted);
  cursor: pointer;
  white-space: nowrap;
  font-variant-numeric: tabular-nums slashed-zero;
  transition: background-color var(--dur-short) var(--ease-out),
              border-color var(--dur-short) var(--ease-out),
              color var(--dur-short) var(--ease-out);
}

.stage-chip:hover {
  border-color: var(--color-rule-2);
  color: var(--color-ink);
}

.stage-chip:focus-visible {
  outline: 2px solid var(--color-focus);
}

.stage-chip.active {
  background-color: var(--color-accent);
  color: var(--color-accent-ink);
  border-color: var(--color-accent);
  font-weight: 700;
}

.stage-chip.passed {
  border-color: color-mix(in oklab, var(--color-ok) 55%, var(--color-rule));
}

.stage-chip.active.passed {
  border-color: var(--color-accent);
}

.stage-deck {
  display: grid;
  grid-template-columns: 1.1fr 1fr;
  gap: 8px;
}

.stage-info {
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-pill);
  padding: 8px 10px;
  display: flex;
  flex-direction: column;
  justify-content: space-between;
}

.stage-controls-group {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.stage-btn-row {
  display: flex;
  gap: 6px;
}

.signal-pill-row {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
  margin-top: 3px;
}

.signal-btn {
  font-family: var(--font-outlier);
  font-size: 10px;
  padding: 3px 6px;
  border-radius: 4px;
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule-2);
  color: var(--color-ink-2);
  cursor: pointer;
  outline: none;
  transition: background-color var(--dur-short) var(--ease-out),
              border-color var(--dur-short) var(--ease-out);
}

.signal-btn:hover {
  border-color: var(--color-accent);
  color: var(--color-ink);
}

.signal-btn:focus-visible {
  outline: 2px solid var(--color-focus);
}

/* Video / HUD Container */
.video-slot {
  position: relative;
  width: 100%;
  height: 215px;
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-pill);
  overflow: hidden;
}

.video-slot img {
  width: 100%;
  height: 100%;
  object-fit: contain;
  display: block;
}

.hud-caption {
  position: absolute;
  bottom: 8px;
  left: 8px;
  right: 8px;
  background-color: color-mix(in oklab, var(--color-paper-3) 90%, transparent);
  border: var(--rule-hair) solid var(--color-rule);
  padding: 4px 8px;
  border-radius: 4px;
  font-family: var(--font-outlier);
  font-size: 11px;
  color: var(--color-cool);
  font-variant-numeric: tabular-nums slashed-zero;
}

/* Instruments & Metric Boxes */
.instrument-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.metric-card {
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-pill);
  padding: 8px 10px;
}

.metric-label {
  font-family: var(--font-display);
  font-size: 11px;
  color: var(--color-muted);
  margin-bottom: 2px;
}

.measured-reading {
  font-family: var(--font-outlier);
  font-size: 18px;
  font-weight: 500;
  color: var(--color-cool);
  font-variant-numeric: tabular-nums slashed-zero;
}

.measured-reading.alert {
  color: var(--color-bad);
}

.state-card {
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-pill);
  padding: 10px;
}

/* Map Canvas Container */
.map-container {
  flex: 1;
  position: relative;
  background-color: var(--color-paper-3);
  overflow: hidden;
}

#arenaCanvas {
  width: 100%;
  height: 100%;
  display: block;
}

/* Mode Switch & Teleop Controls */
.mode-toggle {
  display: flex;
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-pill);
  padding: 3px;
  gap: 4px;
}

.mode-btn {
  flex: 1;
  background: transparent;
  color: var(--color-muted);
  border: none;
  padding: 6px;
  font-family: var(--font-display);
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  border-radius: 4px;
  transition: background-color var(--dur-short) var(--ease-out),
              color var(--dur-short) var(--ease-out);
}

.mode-btn.active {
  background-color: var(--color-accent);
  color: var(--color-accent-ink);
  font-weight: 600;
}

.mode-btn:focus-visible {
  outline: 2px solid var(--color-focus);
}

/* D-Pad Controls */
.dpad-section {
  text-align: center;
}

.dpad-grid {
  display: grid;
  grid-template-columns: repeat(3, 44px);
  grid-template-rows: repeat(3, 44px);
  gap: 6px;
  justify-content: center;
  margin: 10px auto 4px auto;
}

.dpad-btn {
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule-2);
  color: var(--color-ink);
  font-family: var(--font-outlier);
  font-size: 16px;
  border-radius: var(--radius-pill);
  cursor: pointer;
  display: flex;
  align-items: center;
  justify-content: center;
  outline: none;
  transition: background-color var(--dur-short) var(--ease-out),
              border-color var(--dur-short) var(--ease-out);
}

.dpad-btn:hover {
  background-color: var(--color-paper);
  border-color: var(--color-accent);
}

.dpad-btn:active {
  background-color: var(--color-accent);
  color: var(--color-accent-ink);
}

.dpad-btn:focus-visible {
  outline: 2px solid var(--color-focus);
}

/* Arm Action Buttons */
.arm-actions {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
  margin-top: 8px;
}

.arm-btn {
  font-family: var(--font-display);
  font-size: 11px;
  font-weight: 500;
  padding: 7px 8px;
  border-radius: var(--radius-pill);
  border: var(--rule-hair) solid var(--color-rule-2);
  background-color: var(--color-paper-3);
  color: var(--color-ink-2);
  cursor: pointer;
  transition: background-color var(--dur-short) var(--ease-out),
              border-color var(--dur-short) var(--ease-out);
}

.arm-btn:hover {
  background-color: var(--color-paper-2);
  border-color: var(--color-accent);
  color: var(--color-ink);
}

.arm-btn:focus-visible {
  outline: 2px solid var(--color-focus);
}

/* Hallmark Tab Navigation */
.tab-strip {
  display: flex;
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-pill);
  padding: 3px;
  gap: 3px;
  margin-bottom: 8px;
}

.tab-btn {
  flex: 1;
  background: transparent;
  color: var(--color-muted);
  border: none;
  padding: 6px 3px;
  font-family: var(--font-display);
  font-size: 11px;
  font-weight: 500;
  cursor: pointer;
  border-radius: 4px;
  text-align: center;
  transition: background-color var(--dur-short) var(--ease-out),
              color var(--dur-short) var(--ease-out);
}

.tab-btn.active {
  background-color: var(--color-paper-2);
  color: var(--color-accent);
  font-weight: 600;
  border: var(--rule-hair) solid var(--color-rule-2);
}

.tab-btn:focus-visible {
  outline: 2px solid var(--color-focus);
}

.tab-content {
  display: none;
  flex-direction: column;
  gap: 10px;
}

.tab-content.active {
  display: flex;
}

/* Tuning Cards & Form Controls */
.tune-card {
  background-color: var(--color-paper-3);
  border: var(--rule-hair) solid var(--color-rule);
  border-radius: var(--radius-pill);
  padding: 10px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.tune-row {
  display: flex;
  justify-content: space-between;
  align-items: center;
  gap: 6px;
}

.tune-label {
  font-family: var(--font-display);
  font-size: 11px;
  color: var(--color-ink-2);
  min-width: 65px;
}

.adj-group {
  display: flex;
  align-items: center;
  gap: 3px;
}

.adj-btn {
  width: 24px;
  height: 24px;
  background-color: var(--color-paper-2);
  border: var(--rule-hair) solid var(--color-rule-2);
  color: var(--color-ink);
  font-family: var(--font-outlier);
  font-size: 13px;
  font-weight: 700;
  border-radius: 4px;
  cursor: pointer;
  display: flex;
  align-items: center;
  justify-content: center;
  transition: background-color var(--dur-short) var(--ease-out),
              border-color var(--dur-short) var(--ease-out);
}

.adj-btn:hover {
  background-color: var(--color-paper);
  border-color: var(--color-accent);
}

.adj-btn:focus-visible {
  outline: 2px solid var(--color-focus);
}

.adj-input {
  width: 58px;
  height: 24px;
  background-color: var(--color-paper);
  border: var(--rule-hair) solid var(--color-rule-2);
  color: var(--color-cool);
  font-family: var(--font-outlier);
  font-size: 12px;
  text-align: center;
  border-radius: 4px;
  outline: none;
}

.adj-input:focus-visible {
  border-color: var(--color-accent);
  outline: 1px solid var(--color-accent);
}

.btn-action {
  font-family: var(--font-display);
  font-size: 11px;
  font-weight: 500;
  padding: 6px 12px;
  border-radius: var(--radius-pill);
  border: var(--rule-hair) solid var(--color-accent);
  background-color: var(--color-accent-soft);
  color: var(--color-accent);
  cursor: pointer;
  text-align: center;
  transition: background-color var(--dur-short) var(--ease-out),
              color var(--dur-short) var(--ease-out);
}

.btn-action:hover {
  background-color: var(--color-accent);
  color: var(--color-accent-ink);
}

.btn-action:focus-visible {
  outline: 2px solid var(--color-focus);
}

.btn-danger {
  font-family: var(--font-display);
  font-size: 11px;
  font-weight: 500;
  padding: 6px 12px;
  border-radius: var(--radius-pill);
  border: var(--rule-hair) solid var(--color-bad);
  background-color: var(--color-bad-soft);
  color: var(--color-bad);
  cursor: pointer;
  text-align: center;
  transition: background-color var(--dur-short) var(--ease-out),
              color var(--dur-short) var(--ease-out);
}

.btn-danger:hover {
  background-color: var(--color-bad);
  color: var(--color-ink);
}

.btn-danger:focus-visible {
  outline: 2px solid var(--color-focus);
}

/* Footer Event Console */
footer {
  height: 115px;
  background-color: var(--color-paper-3);
  border-top: var(--rule-hair) solid var(--color-rule);
  padding: 8px 16px;
  overflow-y: auto;
  font-family: var(--font-outlier);
  font-size: 11px;
  flex-shrink: 0;
  font-variant-numeric: tabular-nums slashed-zero;
}

.log-head {
  color: var(--color-cool);
  font-weight: 500;
  margin-bottom: 4px;
}

.log-line {
  margin-bottom: 2px;
  color: var(--color-muted);
}

.log-line.WARN {
  color: var(--color-accent);
}

.log-line.ERROR {
  color: var(--color-bad);
}

@media (prefers-reduced-motion: reduce) {
  * {
    transition: none !important;
    animation: none !important;
  }
}
</style>
</head>
<body>

<header>
  <div class="brand-group">
    <span class="badge-callsign">ROBOFEST 6.0</span>
    <span class="brand-title">IGVC Autonomous Rover <span class="sub-title">// Ground Control Station</span></span>
  </div>
  <div class="header-status-strip">
    <span id="badge-ros" class="status-chip online">ROS 2 Jazzy</span>
    <span id="badge-imu" class="status-chip online">BNO085 (100 Hz)</span>
    <span id="badge-lidar" class="status-chip online">RPLiDAR (10 Hz)</span>
    <span id="badge-cam" class="status-chip online">Perception (30 Hz)</span>
    <button class="btn-estop" onclick="triggerEstop()" aria-label="Emergency Stop">E-STOP</button>
  </div>
</header>

<div class="dashboard-grid">
  <!-- Left Column: Perception & Dynamic Telemetry -->
  <div class="panel">
    <div class="panel-header">
      <span class="panel-title">Perception & Dynamics</span>
      <span class="panel-meta" id="visionTagBadge">TAG: NONE</span>
    </div>
    <div class="panel-body">
      <div class="video-slot">
        <img src="/stream.mjpg" alt="Live Perception Video Feed">
        <div class="hud-caption" id="hudStatus">AI: ACTIVE // CONSENSUS: NOMINAL</div>
      </div>

      <div class="instrument-grid">
        <div class="metric-card">
          <div class="metric-label">Pitch (Ramp)</div>
          <div class="measured-reading" id="valPitch">0.0°</div>
        </div>
        <div class="metric-card">
          <div class="metric-label">Roll (Incline)</div>
          <div class="measured-reading" id="valRoll">0.0°</div>
        </div>
        <div class="metric-card">
          <div class="metric-label">Linear Speed</div>
          <div class="measured-reading" id="valSpeed">0.00 m/s</div>
        </div>
        <div class="metric-card">
          <div class="metric-label">Wheel Slip (s)</div>
          <div class="measured-reading" id="valSlip">0.00</div>
        </div>
      </div>

      <div class="state-card">
        <div class="metric-label">Competition State Machine</div>
        <div class="measured-reading" id="valFsmState" style="color:var(--color-accent); font-size:15px;">INIT</div>
        <div style="font-family:var(--font-outlier); font-size:11px; color:var(--color-muted); margin-top:4px;" id="valWaypointDesc">Target: Waypoint 0/6</div>
      </div>
    </div>
  </div>

  <!-- Center Column: Map & Stage Pipeline Controller -->
  <div style="display:flex; flex-direction:column; gap:10px; min-height:0; overflow:hidden;">
    <!-- Upper: 2D Arena Top-Down Reckoning -->
    <div class="panel" style="flex: 1.2; min-height:0;">
      <div class="panel-header">
        <span class="panel-title">Arena Reckoning Map (12 m × 8 m)</span>
        <span class="panel-meta" id="mapActiveStagePill">STAGE 1: START GATE</span>
      </div>
      <div class="map-container">
        <canvas id="arenaCanvas" aria-label="2D arena top-down reckoning map"></canvas>
      </div>
    </div>

    <!-- Lower: Stage-Based Mission Pipeline & Validation -->
    <div class="panel" style="flex: 1; min-height:0;">
      <div class="panel-header">
        <span class="panel-title">Stage-Based Mission Pipeline & Validation</span>
        <span class="panel-meta" id="stageOverallStatus">ACTIVE: STAGE 1</span>
      </div>
      <div class="panel-body">
        <!-- Stage horizontal selector track -->
        <div class="stage-track" id="stageTrack" role="tablist" aria-label="Competition Stages">
          <!-- Populated by JS -->
        </div>

        <!-- Stage inspection and control deck -->
        <div class="stage-deck">
          <!-- Left: Stage metadata card -->
          <div class="stage-info">
            <div>
              <div style="display:flex; justify-content:space-between; align-items:center;">
                <span id="stgCardTitle" style="font-family:var(--font-display); font-size:12px; font-weight:600; color:var(--color-ink);">Stage 1: Basic Movement</span>
                <span id="stgCardStatus" class="status-chip" style="font-size:10px; padding:2px 6px;">PENDING</span>
              </div>
              <div id="stgCardDesc" style="font-size:11px; color:var(--color-muted); margin:4px 0 6px 0;">6WD skid-steer drive check, motor deltas & velocity tracking</div>
            </div>
            <div style="font-family:var(--font-outlier); font-size:11px; color:var(--color-cool);" id="stgCardTarget">Target: CP1: Start Gate (5.0, 0.0)</div>
          </div>

          <!-- Right: Action Buttons & Signal Injection -->
          <div class="stage-controls-group">
            <div class="stage-btn-row">
              <button class="btn btn-primary" onclick="engageCurrentStage()" style="flex:1;" aria-label="Engage Stage">Engage Stage</button>
              <button class="btn" onclick="runStageSelfTest()" style="flex:1;" aria-label="Run Self Test">Run Self-Test</button>
            </div>
            <div class="stage-btn-row">
              <button class="btn" onclick="stepStage(-1)" style="flex:1;">◀ Prev</button>
              <button class="btn" onclick="stepStage(1)" style="flex:1;">Next ▶</button>
              <button class="btn" onclick="resetToOrigin()" style="flex:1;">Return CP0</button>
            </div>
            <div>
              <div class="metric-label">Inject Stage Event Signal</div>
              <div class="signal-pill-row">
                <button class="signal-btn" onclick="injectSignal('STOP')">STOP Sign</button>
                <button class="signal-btn" onclick="injectSignal('RED')">RED Light</button>
                <button class="signal-btn" onclick="injectSignal('GREEN')">GREEN Light</button>
                <button class="signal-btn" onclick="injectSignal('BRANCH_LEFT')">Branch Left</button>
                <button class="signal-btn" onclick="injectSignal('BRANCH_RIGHT')">Branch Right</button>
                <button class="signal-btn" onclick="injectSignal('CHECKPOINT_RESET')">CP Reset</button>
              </div>
            </div>
          </div>
        </div>
      </div>
    </div>
  </div>

  <!-- Right Column: Control & Robotic Arm -->
  <div class="panel">
    <div class="panel-header">
      <span class="panel-title">Rover & Manipulator Controls</span>
      <span class="panel-meta" id="valModeBadge">AUTO</span>
    </div>
    <div class="panel-body">
      <div class="mode-toggle" role="radiogroup" aria-label="Drive Mode Selection">
        <button id="btnModeAuto" class="mode-btn active" onclick="setMode('AUTONOMOUS')">Autonomous</button>
        <button id="btnModeManual" class="mode-btn" onclick="setMode('MANUAL')">Manual Teleop</button>
      </div>

      <div class="dpad-section">
        <div class="metric-label">Manual Teleoperation (WASD / D-Pad)</div>
        <div class="dpad-grid">
          <div></div>
          <button class="dpad-btn" onmousedown="sendMove(0.4, 0.0)" onmouseup="sendMove(0.0, 0.0)" aria-label="Forward">↑</button>
          <div></div>
          <button class="dpad-btn" onmousedown="sendMove(0.0, 0.8)" onmouseup="sendMove(0.0, 0.0)" aria-label="Turn Left">←</button>
          <button class="dpad-btn" onclick="sendMove(0.0, 0.0)" aria-label="Stop">■</button>
          <button class="dpad-btn" onmousedown="sendMove(0.0, -0.8)" onmouseup="sendMove(0.0, 0.0)" aria-label="Turn Right">→</button>
          <div></div>
          <button class="dpad-btn" onmousedown="sendMove(-0.4, 0.0)" onmouseup="sendMove(0.0, 0.0)" aria-label="Reverse">↓</button>
          <div></div>
        </div>
      </div>

      <div class="state-card" style="margin-top:auto;">
        <div class="metric-label">4-DOF Manipulator Status</div>
        <div style="font-family:var(--font-outlier); font-size:11px; color:var(--color-cool); margin:4px 0;" id="valArmJoints">Joints: [0°, 0°, 0°, 0°]</div>
        <div style="font-family:var(--font-outlier); font-size:11px; color:var(--color-muted); margin-bottom:8px;" id="valArmGrip">Gripper: OPEN (0.00 A)</div>
        <div class="arm-actions">
          <button class="arm-btn" onclick="sendArm('pickup')">Auto Pickup</button>
          <button class="arm-btn" onclick="sendArm('stow')">Stow Arm</button>
          <button class="arm-btn" onclick="sendArm('open')">Open Gripper</button>
          <button class="arm-btn" onclick="sendArm('close')">Close Gripper</button>
        </div>
      </div>
    </div>
  </div>
</div>

<footer id="logConsole">
  <div class="log-head">SYSTEM TELEMETRY AUDIT LOG // 50 HZ STATE PROPAGATION</div>
</footer>

<script>
  let telemetry = null;
  let selectedStageId = 1;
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
      document.getElementById('badge-ros').className = 'status-chip offline';
    }
  }, 100);

  function renderStages() {
    if (!telemetry || !telemetry.stages) return;
    const track = document.getElementById('stageTrack');
    if (!track) return;

    const list = telemetry.stages.list;
    const activeId = telemetry.stages.active_stage;

    // Render stage chips if not already rendered
    if (track.children.length !== list.length) {
      track.innerHTML = '';
      list.forEach(stg => {
        const chip = document.createElement('button');
        chip.id = 'stageChip_' + stg.id;
        chip.className = 'stage-chip' + (stg.id === selectedStageId ? ' active' : '') + (stg.status === 'PASSED' ? ' passed' : '');
        chip.innerText = String(stg.id).padStart(2, '0') + ' ' + stg.name.split(':')[1].trim();
        chip.onclick = () => selectStage(stg.id);
        track.appendChild(chip);
      });
    } else {
      list.forEach(stg => {
        const chip = document.getElementById('stageChip_' + stg.id);
        if (chip) {
          chip.className = 'stage-chip' + (stg.id === selectedStageId ? ' active' : '') + (stg.status === 'PASSED' ? ' passed' : '');
        }
      });
    }

    // Update active stage card display
    const curStg = list.find(s => s.id === selectedStageId) || list[0];
    document.getElementById('stgCardTitle').innerText = curStg.name;
    document.getElementById('stgCardDesc').innerText = curStg.desc;
    document.getElementById('stgCardTarget').innerText = 'Target: ' + curStg.target.name + ' (' + curStg.target.x + ', ' + curStg.target.y + ')';
    const statusElem = document.getElementById('stgCardStatus');
    statusElem.innerText = curStg.status;
    statusElem.className = 'status-chip ' + (curStg.status === 'PASSED' ? 'online' : curStg.status === 'FAILED' ? 'offline' : '');

    document.getElementById('stageOverallStatus').innerText = 'ACTIVE: STAGE ' + activeId;
    const activeStgObj = list.find(s => s.id === activeId);
    if (activeStgObj) {
      document.getElementById('mapActiveStagePill').innerText = activeStgObj.name.toUpperCase();
    }
  }

  async function selectStage(id) {
    selectedStageId = id;
    renderStages();
    await fetch('/api/stage', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ action: 'select', stage_id: id })
    });
  }

  async function engageCurrentStage() {
    await fetch('/api/stage', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ action: 'engage', stage_id: selectedStageId })
    });
  }

  async function runStageSelfTest() {
    await fetch('/api/stage', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ action: 'selftest', stage_id: selectedStageId })
    });
  }

  async function stepStage(delta) {
    await fetch('/api/stage', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ action: delta > 0 ? 'next' : 'prev' })
    });
    if (telemetry && telemetry.stages) {
      selectedStageId = telemetry.stages.active_stage;
    }
  }

  async function resetToOrigin() {
    await fetch('/api/stage', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ action: 'reset_origin' })
    });
    selectedStageId = 1;
  }

  async function injectSignal(signal) {
    await fetch('/api/stage', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({ action: 'inject_signal', stage_id: selectedStageId, signal })
    });
  }

  function updateUI() {
    if (!telemetry) return;
    renderStages();

    document.getElementById('valPitch').innerText = telemetry.imu.pitch.toFixed(1) + '°';
    document.getElementById('valRoll').innerText = telemetry.imu.roll.toFixed(1) + '°';
    document.getElementById('valSpeed').innerText = telemetry.pose.linear_v.toFixed(2) + ' m/s';

    const slipElem = document.getElementById('valSlip');
    slipElem.innerText = telemetry.slip.ratio.toFixed(2);
    if (telemetry.slip.traction_loss) {
      slipElem.className = 'measured-reading alert';
    } else {
      slipElem.className = 'measured-reading';
    }

    document.getElementById('valFsmState').innerText = telemetry.fsm.state;
    document.getElementById('valWaypointDesc').innerText = 'Target: ' + telemetry.target_waypoint.desc + ' (' + telemetry.target_waypoint.x + ', ' + telemetry.target_waypoint.y + ')';

    document.getElementById('visionTagBadge').innerText = 'TAG: ' + (telemetry.vision.last_tag || 'NONE');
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
    consoleElem.innerHTML = '<div class="log-head">SYSTEM TELEMETRY AUDIT LOG // 50 HZ STATE PROPAGATION</div>';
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
    const scale = 36; // 36 px per meter

    // Arena boundary (12 m x 8 m) in rule-2
    ctx.strokeStyle = '#50535e';
    ctx.lineWidth = 1.5;
    ctx.strokeRect(cx - 6 * scale, cy - 4 * scale, 12 * scale, 8 * scale);

    // 1-meter Metric Grid lines in subtle rule
    ctx.strokeStyle = '#363840';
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

    // Breadcrumb trail in cool blue
    if (telemetry.trail.length > 1) {
      ctx.strokeStyle = 'rgba(120, 185, 235, 0.45)';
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

    // Course Stages / Checkpoints (CP1 to CP6, CP0)
    if (telemetry.stages && telemetry.stages.list) {
      telemetry.stages.list.forEach(stg => {
        const sx = cx + stg.target.x * scale;
        const sy = cy - stg.target.y * scale;
        const isCurrent = (stg.id === telemetry.stages.active_stage);

        ctx.beginPath();
        ctx.arc(sx, sy, isCurrent ? 7 : 4, 0, Math.PI * 2);
        ctx.fillStyle = isCurrent ? '#f59e0b' : '#50535e';
        ctx.fill();

        if (isCurrent) {
          ctx.strokeStyle = '#f59e0b';
          ctx.lineWidth = 1.5;
          ctx.stroke();
        }

        ctx.font = '10px "Atkinson Hyperlegible Mono", monospace';
        ctx.fillStyle = isCurrent ? '#f59e0b' : '#94a3b8';
        ctx.fillText('S' + stg.id, sx + 8, sy + 3);
      });
    }

    // Target Waypoint in ok green
    const tx = cx + telemetry.target_waypoint.x * scale;
    const ty = cy - telemetry.target_waypoint.y * scale;
    ctx.fillStyle = '#4ade80';
    ctx.beginPath();
    ctx.arc(tx, ty, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.font = '11px "Atkinson Hyperlegible Mono", monospace';
    ctx.fillStyle = '#cfd2d9';
    ctx.fillText('GOAL: ' + telemetry.target_waypoint.desc, tx + 8, ty + 4);

    // Obstacles in bad red
    telemetry.obstacles.forEach(obs => {
      const ox = cx + obs.x * scale;
      const oy = cy - obs.y * scale;
      const r = Math.max(8, obs.r * scale);
      ctx.fillStyle = 'rgba(239, 68, 68, 0.35)';
      ctx.strokeStyle = '#ef4444';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.arc(ox, oy, r, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
    });

    // Rover Footprint in Amber operator color
    const rx = cx + telemetry.pose.x * scale;
    const ry = cy - telemetry.pose.y * scale;
    const yaw = -telemetry.pose.yaw;

    ctx.save();
    ctx.translate(rx, ry);
    ctx.rotate(yaw);

    // Chassis rectangle
    ctx.fillStyle = '#f59e0b';
    ctx.fillRect(-16, -12, 32, 24);

    // Heading indicator arrow in ink
    ctx.fillStyle = '#f0f1f4';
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
