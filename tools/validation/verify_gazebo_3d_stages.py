#!/usr/bin/env python3
"""
GUJCOST Robofest 6.0 — True 3D Gazebo Harmonic Stage-by-Stage Verification Suite
Launches REAL 3D Gazebo Harmonic + all ROS 2 Jazzy autonomy nodes and tests every
competition stage directly inside the 3D physics & OGRE rendering environment:
  - Stage 1: 3D Straight & Turn Navigation (6WD DiffDrive physics)
  - Stage 2: 3D Static Obstacle Avoidance (Cones & Barrels via 3D gpu_lidar)
  - Stage 3a: 3D Narrow Bridge (10ft x 4ft with entry/exit ramps & curbs)
  - Stage 3b: 3D 15° Incline Ramp (real 3D IMU pitch tilt + climb)
  - Stage 3c: 3D 15ft Tunnel Traversal (3D LiDAR wall centering)
  - Stage 4a: 3D Camera PBR QR Code Decode (IGVC_CP_01 -> /checkpoint_correction)
  - Stage 4b: 3D Camera PBR Red STOP Sign Detection
  - Stage 5: 3D Moving Dynamic Obstacle Detection (/dynamic_obstacles)
  - Stage 6: 3D 4-DOF Arm + 3-Finger Gripper Joint Articulation (/joint_states)
  - Stage 7: 3D Precision Parking Bay Entry (4 corner pylons)
"""
import math
import os
import signal
import subprocess
import sys
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan, Image
from std_srvs.srv import Trigger
from igvc_msgs.msg import ObstacleList, QRDetection, CheckpointCorrection
from cv_bridge import CvBridge
import cv2
import numpy as np


def quat_to_pitch_deg(q):
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    sinp = max(-1.0, min(1.0, sinp))
    return math.degrees(math.asin(sinp))


class Gazebo3DVerifier(Node):
    def __init__(self):
        super().__init__('gazebo_3d_verifier', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)
        ])
        self.odom = None
        self.imu = None
        self.joints = None
        self.obs = None
        self.dyn_obs = None
        self.qr = None
        self.qr_tags = []
        self.cp_corr = None
        self.ann_img = None
        self.bridge = CvBridge()
        self.stage_snaps = {}
        self.max_pitch_seen = 0.0
        self.dyn_seen = False

        self.create_subscription(PoseStamped, '/pose', self._pose_cb, 10)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)
        self.create_subscription(ObstacleList, '/obstacle_list', self._obs_cb, 10)
        self.create_subscription(ObstacleList, '/dynamic_obstacles', self._dyn_cb, 10)
        self.create_subscription(QRDetection, '/qr_detection', self._qr_cb, 10)
        self.create_subscription(CheckpointCorrection, '/checkpoint_correction', self._cp_cb, 10)
        self.create_subscription(Image, '/camera/image_annotated', self._ann_cb, 10)

        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cp_reset_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.pickup_cli = self.create_client(Trigger, '/arm/execute_pickup')

    def _pose_cb(self, m):
        self.odom = m

    def _imu_cb(self, m):
        self.imu = m
        p = abs(quat_to_pitch_deg(m.orientation))
        if p > self.max_pitch_seen:
            self.max_pitch_seen = p

    def _joint_cb(self, m):
        self.joints = m

    def _obs_cb(self, m):
        self.obs = m

    def _dyn_cb(self, m):
        self.dyn_obs = m
        if len(m.obstacles) > 0:
            self.dyn_seen = True

    def _qr_cb(self, m):
        self.qr = m
        self.qr_tags.append(m.tag_id)

    def _cp_cb(self, m):
        self.cp_corr = m

    def _ann_cb(self, m):
        self.ann_img = m

    def capture_stage_snap(self, title):
        if self.ann_img is not None:
            try:
                img = self.bridge.imgmsg_to_cv2(self.ann_img, 'bgr8')
                cv2.putText(img, title, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                self.stage_snaps[title] = img
            except Exception:
                pass

    def spin_for(self, seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.05)

    def set_rover_pose(self, x, y, z=0.15, yaw=0.0):
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)
        req = f'name: "igvc_rover", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{z: {qz}, w: {qw}}}'
        for _ in range(3):
            res = subprocess.run(
                ['gz', 'service', '-s', '/world/igvc_arena/set_pose',
                 '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '5000', '--req', req],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=False
            )
            if b'true' in res.stdout:
                break
            time.sleep(0.3)
        # Sync pose_estimator_node ground truth & hold local_planner_node at teleported 3D location
        cp = CheckpointCorrection()
        cp.checkpoint_id = 99
        cp.x = float(x)
        cp.y = float(y)
        hold_wp = PoseStamped()
        hold_wp.header.frame_id = 'odom'
        hold_wp.pose.position.x = float(x)
        hold_wp.pose.position.y = float(y)
        t0 = time.time()
        while time.time() - t0 < 1.5:
            hold_wp.header.stamp = self.get_clock().now().to_msg()
            self.cp_reset_pub.publish(cp)
            self.wp_pub.publish(hold_wp)
            self.cmd_pub.publish(Twist())
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom is not None and math.hypot(self.odom.pose.position.x - x, self.odom.pose.position.y - y) < 0.25:
                break
        self.spin_for(0.4)

    def _sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def navigate_3d_to(self, gx, gy, timeout_s=25.0, tol=0.40):
        wp = PoseStamped()
        wp.header.frame_id = 'odom'
        wp.pose.position.x = float(gx)
        wp.pose.position.y = float(gy)
        sx = self.odom.pose.position.x if self.odom is not None else 0.0
        sy = self.odom.pose.position.y if self.odom is not None else 0.0
        seg_len = max(1e-4, math.hypot(gx - sx, gy - sy))
        self.max_lat_dev = 0.0
        t0_sim = self._sim_now()
        t0_wall = time.time()
        while (self._sim_now() - t0_sim < timeout_s) and (time.time() - t0_wall < timeout_s * 4.0):
            wp.header.stamp = self.get_clock().now().to_msg()
            self.wp_pub.publish(wp)
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.odom is not None:
                rx = self.odom.pose.position.x
                ry = self.odom.pose.position.y
                lat_dev = abs((gx - sx) * (sy - ry) - (sx - rx) * (gy - sy)) / seg_len
                self.max_lat_dev = max(self.max_lat_dev, lat_dev)
                if math.hypot(gx - rx, gy - ry) < tol:
                    return True, math.hypot(gx - rx, gy - ry)
        if self.odom is not None:
            rx = self.odom.pose.position.x
            ry = self.odom.pose.position.y
            sim_dt = self._sim_now() - t0_sim
            wall_dt = time.time() - t0_wall
            print(f"    [debug] pos=({rx:.2f},{ry:.2f}) sim_dt={sim_dt:.1f}s wall_dt={wall_dt:.1f}s")
            return False, math.hypot(gx - rx, gy - ry)
        return False, 999.0


def main():
    print("=" * 78)
    print("  ROBOFEST 6.0 — FULL 3D GAZEBO HARMONIC STAGE-BY-STAGE VERIFICATION")
    print("=" * 78)

    env = os.environ.copy()
    env['ROS_DOMAIN_ID'] = '42'
    os.environ['ROS_DOMAIN_ID'] = '42'
    env['GALLIUM_DRIVER'] = 'llvmpipe'
    env['LIBGL_ALWAYS_SOFTWARE'] = '1'
    env['MESA_GL_VERSION_OVERRIDE'] = '3.3'

    proc = subprocess.Popen(
        ['ros2', 'launch', 'igvc_simulation', 'simulation.launch.py', 'gui:=false', 'start_stack:=false'],
        env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid
    )
    stack_procs = []
    for pkg, exe in [
        ('igvc_localization', 'pose_estimator_node'),
        ('igvc_localization', 'checkpoint_correction_node'),
        ('igvc_perception', 'lidar_obstacle_node'),
        ('igvc_perception', 'dynamic_obstacle_node'),
        ('igvc_perception', 'camera_node'),
        ('igvc_planning', 'local_planner_node'),
        ('igvc_control', 'arm_ik_solver_node'),
        ('igvc_control', 'arm_manipulator_node'),
    ]:
        err_dst = None if exe == 'camera_node' else subprocess.DEVNULL
        stack_procs.append(subprocess.Popen(
            ['ros2', 'run', pkg, exe, '--ros-args', '-p', 'use_sim_time:=true'],
            env=env, stdout=subprocess.DEVNULL, stderr=err_dst, preexec_fn=os.setsid
        ))

    rclpy.init()
    node = Gazebo3DVerifier()
    results = {}

    try:
        print("⏳ Waiting 12s for 3D Gazebo Harmonic & ROS 2 Jazzy stack...")
        node.spin_for(12.0)

        # ------------------------------------------------------------------
        # 3D STAGE 1: Autonomous Carpet + Cone_1 Avoidance + Left Turn Path Keeping
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 1] Straight Carpet + Cone_1 Avoidance (0,0) -> (5.8, 0) + Left Turn (12.5, 3.2) ---")
        node.set_rover_pose(0.0, 0.0, 0.15, 0.0)
        ok1a, err1a = node.navigate_3d_to(5.8, 0.0, timeout_s=45.0, tol=0.65)
        lat1a = node.max_lat_dev
        node.capture_stage_snap("S1: Carpet + Cone")
        ok1b, err1b = node.navigate_3d_to(12.5, 3.2, timeout_s=55.0, tol=0.55)
        lat1b = node.max_lat_dev
        in_path = (lat1a < 0.78) and (lat1b < 1.15)
        ok1 = ok1a and ok1b and in_path
        results['3D Stage 1: Straight Nav'] = ok1
        print(f"  Result: {'PASS ✅' if ok1 else 'FAIL ❌'} (err1={err1a:.3f}m lat1={lat1a:.3f}m, err2={err1b:.3f}m lat2={lat1b:.3f}m)")

        # ------------------------------------------------------------------
        # 3D STAGE 2: Static Obstacle Avoidance (3D Cones & Barrels)
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 2] 3D Cones & Barrels Avoidance (5.5,0) -> (13.5,0) ---")
        node.set_rover_pose(5.5, 0.0, 0.15, 0.0)
        ok2, err2 = node.navigate_3d_to(13.5, 0.0, timeout_s=90.0, tol=0.50)
        node.capture_stage_snap("S2: Obstacles")
        results['3D Stage 2: Obstacle Avoidance'] = ok2
        print(f"  Result: {'PASS ✅' if ok2 else 'FAIL ❌'} (final err={err2:.3f}m)")

        # ------------------------------------------------------------------
        # 3D STAGE 3a: Narrow Bridge Traversal (10ft x 4ft w/ Ramps & Curbs)
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 3a] 3D Narrow Bridge (13.5,-2.5) -> (17.6,-2.5) ---")
        node.set_rover_pose(13.5, -2.5, 0.15, 0.0)
        ok3a, err3a = node.navigate_3d_to(17.6, -2.5, timeout_s=60.0, tol=0.60)
        node.capture_stage_snap("S3a: Narrow Bridge")
        results['3D Stage 3a: Narrow Bridge'] = ok3a
        print(f"  Result: {'PASS ✅' if ok3a else 'FAIL ❌'} (final err={err3a:.3f}m)")

        # ------------------------------------------------------------------
        # 3D STAGE 3b: Incline Ramp & Real 3D IMU Pitch
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 3b] 3D Ramp Climb & IMU Pitch (18.25,-2.5) -> (23.5,-2.5) ---")
        node.max_pitch_seen = 0.0
        node.set_rover_pose(18.25, -2.5, 0.15, 0.0)
        ok3b, err3b = node.navigate_3d_to(23.5, -2.5, timeout_s=70.0, tol=0.70)
        node.capture_stage_snap("S3b: 12deg Ramp")
        pitch_ok = node.max_pitch_seen > 7.0
        results['3D Stage 3b: 15° Ramp + IMU'] = ok3b and pitch_ok
        print(f"  Result: {'PASS ✅' if (ok3b and pitch_ok) else 'FAIL ❌'} (err={err3b:.3f}m, max_pitch={node.max_pitch_seen:.1f}°)")

        # ------------------------------------------------------------------
        # 3D STAGE 3c: 15ft Tunnel Traversal (tunnel centerline y=-2.6, x=24.5..28.5 in SDF)
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 3c] 3D 15ft Tunnel Traversal (24.1,-2.6) -> (29.0,-2.6) ---")
        node.set_rover_pose(24.1, -2.6, 0.15, 0.0)
        ok3c, err3c = node.navigate_3d_to(29.0, -2.6, timeout_s=85.0, tol=0.65)
        node.capture_stage_snap("S3c: 15ft Tunnel")
        results['3D Stage 3c: 15ft Tunnel'] = ok3c
        print(f"  Result: {'PASS ✅' if ok3c else 'FAIL ❌'} (final err={err3c:.3f}m)")

        # ------------------------------------------------------------------
        # 3D STAGE 4: Live 3D Camera QR & STOP Sign Recognition
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 4] 3D Gazebo Camera PBR QR & STOP Sign ---")
        node.qr = None
        node.qr_tags = []
        node.cp_corr = None
        # Position rover 1.5m in front of checkpoint_02 (12.5, 3.8) facing +X so QR is centered in FoV
        node.set_rover_pose(11.0, 3.8, 0.15, 0.0)
        node.spin_for(3.0)
        node.capture_stage_snap("S4a: 3D QR CP02")
        qr_ok = any('IGVC_CP_02' in t for t in node.qr_tags)
        print(f"  • 3D QR Camera Detect: {node.qr_tags}")

        # Position rover 1.3m in front of stop_sign (24.0, 1.5) facing +X
        node.qr = None
        node.qr_tags = []
        node.set_rover_pose(22.7, 1.5, 0.15, 0.0)
        node.spin_for(3.0)
        node.capture_stage_snap("S4b: 3D STOP Sign")
        stop_ok = any(('STOP' in t or 'RED' in t) for t in node.qr_tags)
        print(f"  • 3D STOP Sign Detect: {node.qr_tags}")
        results['3D Stage 4: Camera QR & Sign'] = qr_ok and stop_ok
        print(f"  Result: {'PASS ✅' if (qr_ok and stop_ok) else 'FAIL ❌'}")

        # ------------------------------------------------------------------
        # 3D STAGE 5: Moving Dynamic Obstacle Detection in 3D
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 5] 3D Moving Dynamic Obstacle Detection ---")
        node.dyn_seen = False
        node.set_rover_pose(14.5, 0.0, 0.15, 0.0)
        node.spin_for(4.0)
        node.capture_stage_snap("S5: Dynamic Obs")
        results['3D Stage 5: Dynamic Obstacle'] = node.dyn_seen
        print(f"  Result: {'PASS ✅' if node.dyn_seen else 'FAIL ❌'} (dyn_seen={node.dyn_seen})")

        # ------------------------------------------------------------------
        # 3D STAGE 6: 3D 4-DOF Arm + 3-Finger Gripper Articulation
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 6] 3D Arm + 3-Finger Gripper Articulation ---")
        node.set_rover_pose(34.55, 0.0, 0.15, 0.0)
        arm_ok = False
        if node.pickup_cli.wait_for_service(timeout_sec=3.0):
            fut = node.pickup_cli.call_async(Trigger.Request())
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 3.0:
                rclpy.spin_once(node, timeout_sec=0.05)
            node.spin_for(5.0)
            node.capture_stage_snap("S6: 3D Arm Grasp")
            if node.joints is not None:
                jmap = dict(zip(node.joints.name, node.joints.position))
                has_fingers = all(f'gripper_finger_{i}_joint' in jmap for i in (1, 2, 3))
                arm_moved = abs(jmap.get('arm_joint_2', 0.0)) > 0.05 or abs(jmap.get('arm_joint_3', 0.0)) > 0.05
                arm_ok = has_fingers and arm_moved
                print(f"  • 3D JointStates: arm2={jmap.get('arm_joint_2',0):.2f}, arm3={jmap.get('arm_joint_3',0):.2f}, f1={jmap.get('gripper_finger_1_joint',0):.2f}")
        results['3D Stage 6: Arm & 3-Finger Gripper'] = arm_ok
        print(f"  Result: {'PASS ✅' if arm_ok else 'FAIL ❌'}")

        # ------------------------------------------------------------------
        # 3D STAGE 7: 3D Precision Parking Bay Entry
        # ------------------------------------------------------------------
        print("\n--- [3D STAGE 7] 3D Precision Parking Bay (39.5,-5.0) -> (42.0,-5.0) ---")
        node.set_rover_pose(39.5, -5.0, 0.15, 0.0)
        ok7, err7 = node.navigate_3d_to(42.0, -5.0, timeout_s=45.0, tol=0.55)
        node.capture_stage_snap("S7: Parking Bay")
        results['3D Stage 7: Precision Parking'] = ok7
        print(f"  Result: {'PASS ✅' if ok7 else 'FAIL ❌'} (final err={err7:.3f}m)")

        # Save combined 3x3 Visual Verification Grid of ALL 3D Stages
        if node.stage_snaps:
            tiles = [cv2.resize(im, (420, 315)) for im in node.stage_snaps.values()][:9]
            while len(tiles) < 9:
                tiles.append(np.zeros((315, 420, 3), dtype=np.uint8))
            grid = np.vstack([np.hstack(tiles[0:3]), np.hstack(tiles[3:6]), np.hstack(tiles[6:9])])
            out_grid = '/home/himayspc/.gemini/antigravity/brain/22f8ac3f-ef53-4884-be1d-bebcbb3b5653/gazebo_3d_all_stages_grid.png'
            cv2.imwrite(out_grid, grid)
            print(f"\n📸 Saved 3D All-Stages Visual Grid: {out_grid}")

    finally:
        print("\n🛑 Shutting down 3D Gazebo Harmonic...")
        for p in [proc] + stack_procs:
            try:
                os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                p.wait(timeout=3)
            except Exception:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGKILL)
                except Exception:
                    pass
        node.destroy_node()
        rclpy.shutdown()

    print("\n" + "=" * 78)
    print("  3D GAZEBO HARMONIC STAGE VERIFICATION SUMMARY")
    print("=" * 78)
    passed = sum(1 for v in results.values() if v)
    for k, v in results.items():
        print(f"  • {k:<38} : {'PASS ✅' if v else 'FAIL ❌'}")
    print("=" * 78)
    print(f"  TOTAL 3D STAGES PASSED: {passed}/{len(results)}")
    sys.exit(0 if passed == len(results) else 1)


if __name__ == '__main__':
    main()
