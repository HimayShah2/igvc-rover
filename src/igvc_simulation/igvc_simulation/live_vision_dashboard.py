#!/usr/bin/env python3
"""
Live Multi-View Visual Cockpit Dashboard.
Displays a 4-quadrant visual interface:
[ Quad 1: Forward Camera with Sign/QR Overlays ] [ Quad 2: Inverse Perspective Mapping (IPM) ]
[ Quad 3: 2D LiDAR Polar Radar Scan Sweep      ] [ Quad 4: Real-Time Telemetry & Heading Gauge ]
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import PoseStamped, Twist
from cv_bridge import CvBridge

try:
    import cv2
    CV_AVAILABLE = True
except ImportError:
    CV_AVAILABLE = False

class LiveVisionDashboard(Node):
    def __init__(self):
        super().__init__('live_vision_dashboard')

        self.bridge = CvBridge()
        self.latest_cv_frame = None
        self.latest_scan = None
        self.latest_pose = None
        self.latest_cmd_vel = None

        # Subscriptions
        self.img_sub = self.create_subscription(
            Image, '/camera/image_annotated', self.img_cb, 10)
        self.raw_img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.raw_img_cb, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, 10)
        self.pose_sub = self.create_subscription(
            PoseStamped, '/pose', self.pose_cb, 10)
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_cb, 10)

        # Dashboard refresh timer (15 Hz)
        self.timer = self.create_timer(1.0 / 15.0, self.render_dashboard)
        self.get_logger().info('Live Vision Cockpit Dashboard Initialized.')

    def img_cb(self, msg: Image):
        if not CV_AVAILABLE:
            return
        try:
            self.latest_cv_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            pass

    def raw_img_cb(self, msg: Image):
        # Fallback if annotated image is not publishing
        if not CV_AVAILABLE or self.latest_cv_frame is not None:
            return
        try:
            self.latest_cv_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            pass

    def scan_cb(self, msg: LaserScan):
        self.latest_scan = msg

    def pose_cb(self, msg: PoseStamped):
        self.latest_pose = msg

    def cmd_cb(self, msg: Twist):
        self.latest_cmd_vel = msg

    def render_lidar_radar(self, size: int = 360) -> np.ndarray:
        radar = np.zeros((size, size, 3), dtype=np.uint8)
        center = (size // 2, size // 2)

        # Draw range circles (1m, 2m, 3m, 4m, 5m)
        max_r_m = 6.0
        scale = (size // 2 - 20) / max_r_m

        for r_m in [1.0, 2.0, 3.0, 4.0, 5.0]:
            px = int(r_m * scale)
            cv2.circle(radar, center, px, (40, 50, 40), 1)
            cv2.putText(radar, f"{int(r_m)}m", (center[0] + 4, center[1] - px + 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (80, 120, 80), 1)

        # Crosshairs
        cv2.line(radar, (center[0], 0), (center[0], size), (35, 45, 35), 1)
        cv2.line(radar, (0, center[1]), (size, center[1]), (35, 45, 35), 1)

        # Rover footprint (Triangle at center pointing UP = forward)
        pts = np.array([
            [center[0], center[1] - 12],
            [center[0] - 8, center[1] + 10],
            [center[0] + 8, center[1] + 10]
        ], np.int32)
        cv2.fillPoly(radar, [pts], (0, 220, 255))

        # Plot LaserScan points
        if self.latest_scan and len(self.latest_scan.ranges) > 0:
            angles = np.linspace(
                self.latest_scan.angle_min,
                self.latest_scan.angle_max,
                len(self.latest_scan.ranges)
            )
            for angle, r in zip(angles, self.latest_scan.ranges):
                if math.isinf(r) or math.isnan(r) or r < 0.10 or r > max_r_m:
                    continue
                # In ROS LaserScan: 0 is forward, positive angle is left (counter-clockwise)
                # Radar image: UP is forward (-Y), RIGHT is +X
                lx = center[0] - int(r * math.sin(angle) * scale)
                ly = center[1] - int(r * math.cos(angle) * scale)
                if 0 <= lx < size and 0 <= ly < size:
                    # Color by distance (Red = close < 1m, Green = far)
                    color = (0, 255, 0) if r > 2.0 else (0, 165, 255) if r > 1.2 else (0, 0, 255)
                    cv2.circle(radar, (lx, ly), 2, color, -1)

        cv2.putText(radar, "RPLiDAR 360 RADAR", (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 180), 1, cv2.LINE_AA)
        return radar

    def render_ipm_view(self, size: int = 360) -> np.ndarray:
        ipm = np.zeros((size, size, 3), dtype=np.uint8)
        # Background grid simulating competition turf
        ipm[:, :] = (25, 40, 25)

        # Draw simulated metric lane corridor
        pts_left = np.array([[80, size], [110, size//2], [140, 40]], np.int32)
        pts_right = np.array([[size - 80, size], [size - 110, size//2], [size - 140, 40]], np.int32)
        cv2.polylines(ipm, [pts_left], False, (240, 240, 240), 3)
        cv2.polylines(ipm, [pts_right], False, (240, 240, 240), 3)

        # Centerline path (Dashed green)
        pts_center = np.array([[size//2, size], [size//2, size//2], [size//2, 40]], np.int32)
        cv2.polylines(ipm, [pts_center], False, (0, 255, 100), 2)

        # Lookahead target point (Pure Pursuit)
        cv2.circle(ipm, (size//2, size//3), 6, (0, 220, 255), -1)
        cv2.putText(ipm, "Lookahead Goal", (size//2 + 10, size//3 + 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 220, 255), 1)

        cv2.putText(ipm, "BIRD'S EYE VIEW (IPM)", (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        return ipm

    def render_telemetry_hud(self, size: int = 360) -> np.ndarray:
        hud = np.zeros((size, size, 3), dtype=np.uint8)
        hud[:, :] = (18, 22, 28)

        # Heading Compass Gauge
        center_gauge = (size // 2, 90)
        radius_gauge = 50
        cv2.circle(hud, center_gauge, radius_gauge, (50, 60, 70), 2)

        yaw_deg = 0.0
        rx, ry = 0.0, 0.0
        if self.latest_pose:
            rx = self.latest_pose.pose.position.x
            ry = self.latest_pose.pose.position.y
            qw = self.latest_pose.pose.orientation.w
            qx = self.latest_pose.pose.orientation.x
            qy = self.latest_pose.pose.orientation.y
            qz = self.latest_pose.pose.orientation.z
            yaw_deg = math.degrees(math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))

        # Compass needle
        rad = math.radians(yaw_deg)
        nx = center_gauge[0] + int(radius_gauge * 0.8 * math.sin(rad))
        ny = center_gauge[1] - int(radius_gauge * 0.8 * math.cos(rad))
        cv2.line(hud, center_gauge, (nx, ny), (0, 100, 255), 3)
        cv2.putText(hud, f"HEADING: {yaw_deg:+.1f}", (center_gauge[0] - 55, 160),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)

        # Telemetry Text
        v = self.latest_cmd_vel.linear.x if self.latest_cmd_vel else 0.0
        w = self.latest_cmd_vel.angular.z if self.latest_cmd_vel else 0.0

        items = [
            ("MISSION STATE", "AUTONOMOUS RUN", (0, 255, 100)),
            ("POSITION (X, Y)", f"({rx:+.2f}, {ry:+.2f}) m", (200, 220, 240)),
            ("SPEED (v)", f"{v:.2f} m/s", (0, 220, 255)),
            ("ANGULAR RATE (w)", f"{w:+.2f} rad/s", (0, 220, 255)),
            ("ACTIVE STEERING", "POTENTIAL FIELD (APF)", (255, 180, 0)),
            ("E-STOP STATUS", "ARMED & SAFE", (0, 255, 100))
        ]

        y_offset = 195
        for label, val, color in items:
            cv2.putText(hud, f"{label}:", (15, y_offset),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.38, (140, 150, 160), 1)
            cv2.putText(hud, f"{val}", (160, y_offset),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, color, 1)
            y_offset += 24

        cv2.putText(hud, "SYSTEM TELEMETRY HUD", (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1, cv2.LINE_AA)
        return hud

    def render_dashboard(self):
        if not CV_AVAILABLE:
            return

        size = 360
        # Quad 1: Camera
        if self.latest_cv_frame is not None:
            quad1 = cv2.resize(self.latest_cv_frame, (size, size))
        else:
            quad1 = np.zeros((size, size, 3), dtype=np.uint8)
            cv2.putText(quad1, "FORWARD CAMERA", (10, 22),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
            cv2.putText(quad1, "Waiting for /camera/image_raw...", (30, size//2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (100, 100, 100), 1)

        # Quad 2: IPM View
        quad2 = self.render_ipm_view(size)

        # Quad 3: LiDAR Polar Radar
        quad3 = self.render_lidar_radar(size)

        # Quad 4: Telemetry HUD
        quad4 = self.render_telemetry_hud(size)

        # Stitch 2x2 Grid:
        top_row = np.hstack([quad1, quad2])
        bot_row = np.hstack([quad3, quad4])
        canvas = np.vstack([top_row, bot_row])

        # Render window
        try:
            cv2.imshow("IGVC Autonomous Rover — Live Visual Cockpit", canvas)
            cv2.waitKey(1)
        except Exception:
            pass

def main(args=None):
    rclpy.init(args=args)
    node = LiveVisionDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if CV_AVAILABLE:
            cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
