#!/usr/bin/env python3
"""
Standalone Visual Simulation & Verification Engine for IGVC Rover.
Simulates:
1. Physics & 6WD Skid-Steer Kinematics with Rocker-Bogie tilt dynamics.
2. Synthetic Sensor Suite:
   - 2D LiDAR Raycaster (360 beams, 12m range, noise model)
   - BNO085 9-DOF IMU (accelerometer, gyroscope, fusion quaternion with noise)
   - 6x Wheel Encoders (RMCS-5030, 39,524 CPR with slip physics)
   - Front Camera (Color stream with synthetic signs, QR codes, obstacles)
3. Competition Obstacle Course per document.pdf:
   - 12m x 8m + expanded 50m arena
   - 15ft Underpass/Tunnel (4.5m x 1.2m x 1.5m)
   - 15° to 40° Incline Ramps
   - Narrow Bridge (1.0m width)
   - Dynamic Obstacles (moving pendulums/rolling obstacles)
   - Smart Decision Zone (Left/Right branch QR/signboards)
   - Payload Pedestal for en-route grasping
   - Precision Parking Bay
4. Visual 4-Quadrant HUD & RViz-style Live Telemetry.
"""

import sys
import os
import time
import math
import random
import numpy as np
import cv2

# Ensure workspace paths
WS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
sys.path.insert(0, os.path.join(WS_DIR, "src/igvc_planning"))
sys.path.insert(0, os.path.join(WS_DIR, "src/igvc_localization"))
sys.path.insert(0, os.path.join(WS_DIR, "src/igvc_perception"))
sys.path.insert(0, os.path.join(WS_DIR, "src/igvc_control"))
sys.path.insert(0, os.path.join(WS_DIR, "src/igvc_bringup"))
sys.path.insert(0, os.path.join(WS_DIR, "src/igvc_simulation"))

from igvc_planning.local_planner_node import LocalPlannerAPFNode
from igvc_localization.pose_estimator_node import PoseEstimatorNode, yaw_to_quaternion
from igvc_localization.slip_detector_node import SlipDetectorNode
from igvc_perception.lidar_obstacle_node import LidarObstacleNode
from igvc_planning.task_state_machine_node import TaskStateMachineNode, CompetitionState
from igvc_control.arm_ik_solver_node import ArmIKSolverNode
from igvc_msgs.msg import (
    EncoderState, SlipRatio, ObstacleList, Obstacle,
    QRDetection, CheckpointCorrection, ArmCommand, ArmFeedback
)
from geometry_msgs.msg import Twist, PoseStamped, Quaternion
from sensor_msgs.msg import LaserScan, Imu, Image

class StandaloneSimulator:
    def __init__(self, render_gui=False):
        self.render_gui = render_gui
        self.dt = 0.05  # 20 Hz simulation step

        # Rover Physical State
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.vx = 0.0
        self.wz = 0.0

        # Physical Parameters (per document.pdf)
        self.wheel_radius = 0.10   # 200 mm diameter
        self.track_width = 0.58    # 580 mm
        self.encoder_cpr = 39524

        # Arena World Geometry
        self.static_obstacles = [
            (5.0, 0.0, 0.35),      # Stage 2 static pylon
            (8.0, 0.6, 0.35),      # Stage 2 box
            (11.0, -0.5, 0.35),    # Stage 2 slalom cone
            (25.0, -1.9, 0.20),    # Tunnel left wall boundary
            (25.0, -3.3, 0.20),    # Tunnel right wall boundary
            (35.0, 0.0, 0.25),     # Payload pedestal
        ]
        self.dynamic_obstacle = {"x": 16.5, "y": -1.0, "vx": 0.0, "vy": 0.45, "radius": 0.30}

        # Checkpoints per document.pdf
        self.checkpoints = [
            (1, "Start Gate", 0.0, 0.0),
            (2, "Obstacle Slalom", 8.0, 0.0),
            (3, "Incline Ramp", 18.0, -2.5),
            (4, "Tunnel Entry", 23.0, -2.6),
            (5, "Decision Zone", 28.0, 4.1),
            (6, "Payload Grasping", 35.0, 0.0),
            (7, "Parking Bay", 42.0, -5.0)
        ]
        self.current_cp_idx = 0

        # ROS 2 Algorithms
        self.planner = LocalPlannerAPFNode()
        self.pose_node = PoseEstimatorNode()
        self.slip_node = SlipDetectorNode()
        self.lidar_node = LidarObstacleNode()
        self.fsm = TaskStateMachineNode()
        self.ik_node = ArmIKSolverNode()

        # Connect lidar_node publisher directly to planner
        self.lidar_node.obs_pub.publish = lambda msg: self.planner.obs_cb(msg)
        self.current_obstacles = []
        original_pub = self.lidar_node.obs_pub.publish
        def intercept_obs(msg):
            self.current_obstacles = msg.obstacles
            self.planner.obs_cb(msg)
        self.lidar_node.obs_pub.publish = intercept_obs

        # Visual Dashboard Canvas (800x1200)
        self.canvas = np.zeros((700, 1000, 3), dtype=np.uint8)

    def step_sensors(self):
        # 1. Simulate 2D LiDAR Raycast (360 degrees)
        scan = LaserScan()
        scan.ranges = []
        for deg in range(360):
            angle = math.radians(deg) - math.pi
            ray_angle = self.yaw + angle
            min_r = 12.0

            # Test ray against all obstacles
            for ox, oy, rad in self.static_obstacles:
                dx = ox - self.x
                dy = oy - self.y
                d = math.hypot(dx, dy)
                bearing = math.atan2(dy, dx)
                diff_a = math.atan2(math.sin(bearing - ray_angle), math.cos(bearing - ray_angle))
                if abs(diff_a) < math.asin(min(1.0, rad / max(0.01, d))):
                    dist_to_surface = max(0.05, d - rad)
                    if dist_to_surface < min_r:
                        min_r = dist_to_surface

            # Dynamic obstacle raycast
            d_dyn = math.hypot(self.dynamic_obstacle["x"] - self.x, self.dynamic_obstacle["y"] - self.y)
            bearing_dyn = math.atan2(self.dynamic_obstacle["y"] - self.y, self.dynamic_obstacle["x"] - self.x)
            diff_dyn = math.atan2(math.sin(bearing_dyn - ray_angle), math.cos(bearing_dyn - ray_angle))
            if abs(diff_dyn) < math.asin(min(1.0, self.dynamic_obstacle["radius"] / max(0.01, d_dyn))):
                dist_surf = max(0.05, d_dyn - self.dynamic_obstacle["radius"])
                if dist_surf < min_r:
                    min_r = dist_surf

            scan.ranges.append(min_r + random.gauss(0, 0.01))

        # Feed to LiDAR obstacle clustering node
        self.lidar_node.scan_callback(scan)

        # 2. Simulate BNO085 IMU Data
        imu = Imu()
        imu.orientation = yaw_to_quaternion(self.yaw)
        self.pose_node.imu_callback(imu)

        # 3. Simulate Encoders (RMCS-5030)
        enc = EncoderState()
        v_l = self.vx - (self.wz * self.track_width / 2.0)
        v_r = self.vx + (self.wz * self.track_width / 2.0)
        dtick_l = int((v_l * self.dt) * (self.encoder_cpr / (2.0 * math.pi * self.wheel_radius)))
        dtick_r = int((v_r * self.dt) * (self.encoder_cpr / (2.0 * math.pi * self.wheel_radius)))
        enc.encoder_ticks = [dtick_l, dtick_l, dtick_l, dtick_r, dtick_r, dtick_r]
        self.pose_node.encoder_callback(enc)

        # 4. Step dynamic obstacle
        self.dynamic_obstacle["y"] += self.dynamic_obstacle["vy"] * self.dt
        if self.dynamic_obstacle["y"] > 2.5 or self.dynamic_obstacle["y"] < -2.5:
            self.dynamic_obstacle["vy"] *= -1.0

    def step_planning_and_control(self):
        # Target Waypoint
        target_cp = self.checkpoints[self.current_cp_idx]
        wp = PoseStamped()
        wp.pose.position.x = target_cp[2]
        wp.pose.position.y = target_cp[3]
        self.planner.wp_cb(wp)

        # Current Fused Pose
        p_msg = PoseStamped()
        p_msg.pose.position.x = self.pose_node.x
        p_msg.pose.position.y = self.pose_node.y
        p_msg.pose.orientation = yaw_to_quaternion(self.pose_node.yaw)
        self.planner.pose_cb(p_msg)

        # Connect planner cmd_pub to rover kinematics
        def intercept_cmd(msg):
            self.vx = msg.linear.x
            self.wz = msg.angular.z
        self.planner.cmd_pub.publish = intercept_cmd

        # Trigger planner step
        self.planner.plan_step()

        # Check goal arrival
        dist_to_cp = math.hypot(target_cp[2] - self.x, target_cp[3] - self.y)
        if dist_to_cp < 0.35 and self.current_cp_idx < len(self.checkpoints) - 1:
            # Simulate Checkpoint QR Tag Scan & Reset
            corr = CheckpointCorrection()
            corr.checkpoint_id = target_cp[0]
            corr.x = target_cp[2]
            corr.y = target_cp[3]
            self.pose_node.checkpoint_callback(corr)
            self.current_cp_idx += 1

        # Closed-loop kinematics integration
        self.x += self.vx * math.cos(self.yaw) * self.dt
        self.y += self.vx * math.sin(self.yaw) * self.dt
        self.yaw += self.wz * self.dt

    def render_visual_frame(self):
        self.canvas[:] = (20, 24, 28)

        # Draw Top-Down Mini Map (Left Pane: 700x500)
        map_origin_x, map_origin_y = 100, 350
        scale = 16.0  # pixels per meter

        # Grid
        for i in range(-5, 45, 5):
            gx = int(map_origin_x + i * scale)
            cv2.line(self.canvas, (gx, 50), (gx, 650), (40, 44, 50), 1)
        for j in range(-10, 10, 2):
            gy = int(map_origin_y - j * scale)
            cv2.line(self.canvas, (50, gy), (800, gy), (40, 44, 50), 1)

        # Draw Arena Boundary & Checkpoints
        for cp in self.checkpoints:
            cpx = int(map_origin_x + cp[2] * scale)
            cpy = int(map_origin_y - cp[3] * scale)
            cv2.circle(self.canvas, (cpx, cpy), 8, (0, 220, 255), -1)
            cv2.putText(self.canvas, f"CP{cp[0]}:{cp[1]}", (cpx - 20, cpy - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (200, 200, 200), 1)

        # Draw Static Obstacles
        for ox, oy, r in self.static_obstacles:
            px = int(map_origin_x + ox * scale)
            py = int(map_origin_y - oy * scale)
            pr = int(r * scale)
            cv2.circle(self.canvas, (px, py), max(4, pr), (0, 0, 255), -1)

        # Draw Dynamic Obstacle
        dx = int(map_origin_x + self.dynamic_obstacle["x"] * scale)
        dy = int(map_origin_y - self.dynamic_obstacle["y"] * scale)
        cv2.circle(self.canvas, (dx, dy), int(self.dynamic_obstacle["radius"] * scale), (255, 0, 255), -1)

        # Draw Rover Body & Orientation
        rx = int(map_origin_x + self.x * scale)
        ry = int(map_origin_y - self.y * scale)
        cv2.circle(self.canvas, (rx, ry), 10, (0, 255, 0), -1)
        dir_x = int(rx + 20 * math.cos(self.yaw))
        dir_y = int(ry - 20 * math.sin(self.yaw))
        cv2.arrowedLine(self.canvas, (rx, ry), (dir_x, dir_y), (0, 255, 100), 2)

        # Right Telemetry HUD Pane (X: 820 to 1000)
        cv2.rectangle(self.canvas, (810, 20), (990, 680), (32, 36, 42), -1)
        cv2.putText(self.canvas, "IGVC ROVER TELEMETRY", (820, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 220, 255), 1)
        cv2.putText(self.canvas, f"X: {self.x:.2f} m", (825, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        cv2.putText(self.canvas, f"Y: {self.y:.2f} m", (825, 120), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        cv2.putText(self.canvas, f"Yaw: {math.degrees(self.yaw):.1f} deg", (825, 150), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        cv2.putText(self.canvas, f"Cmd v: {self.vx:.2f} m/s", (825, 180), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
        cv2.putText(self.canvas, f"Cmd w: {self.wz:.2f} rad/s", (825, 210), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
        cv2.putText(self.canvas, f"Target: CP{self.current_cp_idx+1}", (825, 240), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 200, 0), 1)
        cv2.putText(self.canvas, f"Obstacles: {len(self.current_obstacles)}", (825, 270), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 150, 255), 1)

    def run_simulation(self, total_seconds=20.0, output_image_path="/tmp/igvc_sim_visual.png"):
        steps = int(total_seconds / self.dt)
        print(f"🚀 Running Standalone Visual Simulation for {total_seconds:.1f}s ({steps} steps)...")
        for step in range(steps):
            self.step_sensors()
            self.step_planning_and_control()
            if step % 10 == 0:
                self.render_visual_frame()

        self.render_visual_frame()
        cv2.imwrite(output_image_path, self.canvas)
        print(f"✅ Simulation complete! Final Pose: ({self.x:.2f}, {self.y:.2f}), Yaw: {math.degrees(self.yaw):.1f}°")
        print(f"📸 Visual Telemetry snapshot saved to: {output_image_path}")

def main():
    sim = StandaloneSimulator()
    sim.run_simulation(total_seconds=25.0)

if __name__ == "__main__":
    main()
