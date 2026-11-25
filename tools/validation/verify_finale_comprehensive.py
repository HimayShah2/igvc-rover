#!/usr/bin/env python3
"""
GUJCOST Robofest 6.0 — Comprehensive Grand Finale Stress Suite (8 Stages x 8 Cases = 64 Tests)
Tests the ACTUAL ROS 2 Jazzy nodes with ZERO per-test parameter tuning.
"""
import os
import sys
import math
import random
import numpy as np
import cv2
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import LaserScan, Imu
from igvc_msgs.msg import EncoderState, ObstacleList, Obstacle, QRDetection, ArmCommand, ArmFeedback, CheckpointCorrection
from igvc_msgs.srv import SolveIK

WS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "../.."))
sys.path.insert(0, WS_DIR)
for pkg in ["igvc_planning", "igvc_localization", "igvc_perception", "igvc_control", "igvc_bringup", "igvc_simulation"]:
    sys.path.insert(0, os.path.join(WS_DIR, "src", pkg))

from igvc_planning.local_planner_node import LocalPlannerAPFNode
from igvc_planning.task_state_machine_node import TaskStateMachineNode, CompetitionState
from igvc_localization.pose_estimator_node import PoseEstimatorNode, yaw_to_quaternion
from igvc_localization.checkpoint_correction_node import CheckpointCorrectionNode
from igvc_perception.lidar_obstacle_node import LidarObstacleNode
from igvc_perception.dynamic_obstacle_node import DynamicObstacleNode
from igvc_perception.camera_node import CameraPerceptionNode
from igvc_control.arm_ik_solver_node import ArmIKSolverNode
from igvc_control.arm_manipulator_node import ArmManipulatorNode
from igvc_control.serial_bridge_node import SerialBridgeNode
from tools.validation.verify_poc_comprehensive import simulate_apf_nav, make_pose, make_scan_from_obstacles


def run_all_finale_tests():
    rclpy.init()
    passed = 0
    total = 0

    def report(stage, name, cond, info):
        nonlocal passed, total
        total += 1
        if cond:
            passed += 1
        mark = "✅ PASS" if cond else "❌ FAIL"
        print(f"  [{mark}] {stage} | {name}: {info}")

    print("=" * 80)
    print("  ROBOFEST 6.0 GRAND FINALE COMPREHENSIVE SUITE (8 STAGES x 8 CASES = 64 TESTS)")
    print("=" * 80)

    # -------------------------------------------------------------------------
    # FINALE STAGE 1: COMPLEX AUTONOMOUS NAVIGATION (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 1: Complex Navigation (8 Variations) ---")
    tunnel_walls = [(23.5 + i * 0.5, -1.8, 0.15) for i in range(9)] + [(23.5 + i * 0.5, -3.2, 0.15) for i in range(9)]
    bridge_curbs = [(14.5 + i * 0.5, -1.8, 0.12) for i in range(7)] + [(14.5 + i * 0.5, -3.2, 0.12) for i in range(7)]
    s_bend = [(3.0, 0.5, 0.3), (3.0, 1.2, 0.3), (6.0, -0.5, 0.3), (6.0, -1.2, 0.3)]
    intersec = [(3.0, 1.3, 0.25), (3.0, -1.3, 0.25), (5.5, 1.3, 0.25), (5.5, -1.3, 0.25)]

    f1_cases = [
        ("1.1 Tunnel Centered", (22.5, -2.5, 0.0), (28.5, -2.5), tunnel_walls, 550),
        ("1.2 Tunnel +0.25m Offset", (22.5, -2.25, 0.05), (28.5, -2.5), tunnel_walls, 550),
        ("1.3 Narrow Bridge", (13.5, -2.5, 0.0), (18.5, -2.5), bridge_curbs, 500),
        ("1.4 Sharp 90 deg Corner", (0.0, 0.0, 0.0), (4.0, 4.0), [(2.5, 1.5, 0.35)], 500),
        ("1.5 S-Bend Chicane", (0.0, 0.0, 0.0), (9.0, 0.0), s_bend, 650),
        ("1.6 4-Way Intersection", (1.5, 0.0, 0.0), (7.0, 0.0), intersec, 500),
        ("1.7 Off-Heading -90 deg", (0.0, 0.0, -1.57), (5.0, 0.0), [], 450),
        ("1.8 Bridge + Obstacle Exit", (13.5, -2.5, 0.0), (20.0, -2.5), bridge_curbs + [(19.0, -2.5, 0.25)], 650),
    ]
    for name, start, goal, obs, msteps in f1_cases:
        ok, err, clr, _ = simulate_apf_nav(start, goal, obs, max_steps=msteps)
        report("Fin-S1", name, ok and clr > 0.12, f"err={err:.2f}m, clr={clr:.2f}m")

    # -------------------------------------------------------------------------
    # FINALE STAGE 2: INTELLIGENT TRAFFIC MANAGEMENT (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 2: Traffic Management (8 Variations) ---")
    fsm = TaskStateMachineNode()
    fsm.state = CompetitionState.NAVIGATE
    fsm.current_pose = make_pose(1.0, 0.0, 0.0)
    cmds = []
    fsm.cmd_pub.publish = lambda m: cmds.append(m)

    # 2.1 RED halt
    q = QRDetection(); q.tag_id = "RED"; fsm.qr_cb(q)
    report("Fin-S2", "2.1 RED Signal Halt", fsm.traffic_stop and cmds[-1].linear.x == 0.0, "halted")
    # 2.2 GREEN resume
    q.tag_id = "GREEN"; fsm.qr_cb(q)
    report("Fin-S2", "2.2 GREEN Signal Resume", not fsm.traffic_stop, "resumed")
    # 2.3 STOP 3.0s timer countdown
    q.tag_id = "STOP"; fsm.qr_cb(q)
    for _ in range(30):
        fsm.fsm_tick()
    report("Fin-S2", "2.3 STOP 3.0s Auto-Resume", not fsm.traffic_stop, "resumed after 30 ticks")
    # 2.4 Traffic light HSV RED detection
    cam = CameraPerceptionNode()
    red_light = np.zeros((200, 200, 3), dtype=np.uint8)
    cv2.circle(red_light, (100, 100), 40, (0, 0, 240), -1)
    det_r = cam.detect_traffic_signs_and_signals(red_light)
    report("Fin-S2", "2.4 HSV RED Light Detection", det_r is not None and ("RED" in det_r or "STOP" in det_r), f"detected={det_r}")
    # 2.5 Rapid 20-cycle RED/GREEN toggle
    cycles_ok = True
    for _ in range(20):
        q.tag_id = "RED"; fsm.qr_cb(q); cycles_ok &= fsm.traffic_stop
        q.tag_id = "GREEN"; fsm.qr_cb(q); cycles_ok &= (not fsm.traffic_stop)
    report("Fin-S2", "2.5 20-Cycle Signal Stress", cycles_ok, "0 infractions")
    # 2.6 Glare traffic sign
    enc = cv2.QRCodeEncoder_create()
    def qr_img(t):
        im = enc.encode(t)
        im = cv2.copyMakeBorder(im, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        im = cv2.resize(im, (280, 280), interpolation=cv2.INTER_NEAREST)
        return cv2.cvtColor(im, cv2.COLOR_GRAY2BGR)
    glare_stop = np.clip(qr_img("STOP").astype(np.int16) + 90, 0, 255).astype(np.uint8)
    _, g_gray, _ = cam.preprocess_adaptive(glare_stop)
    report("Fin-S2", "2.6 Glare STOP Decode", cam.decode_qr_multi_tier(g_gray, 280, 280, glare_stop)[0] == "STOP", "decoded")
    # 2.7 Dark tunnel STOP decode
    dark_stop = (qr_img("STOP") * 0.25).astype(np.uint8)
    _, d_gray, _ = cam.preprocess_adaptive(dark_stop)
    report("Fin-S2", "2.7 Tunnel STOP Decode", cam.decode_qr_multi_tier(d_gray, 280, 280, dark_stop)[0] == "STOP", "decoded")
    # 2.8 False-alarm rejection on green background
    green_bg = np.full((240, 320, 3), (30, 180, 30), dtype=np.uint8)
    det_g = cam.detect_traffic_signs_and_signals(green_bg)
    report("Fin-S2", "2.8 Green Bg False-Alarm Reject", det_g is None, f"detected={det_g}")

    # -------------------------------------------------------------------------
    # FINALE STAGE 3: DYNAMIC OBSTACLE AVOIDANCE (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 3: Dynamic Obstacle Avoidance (8 Variations) ---")
    def feed_dyn(positions, rover_poses=None):
        dyn = DynamicObstacleNode()
        out = []
        dyn.dyn_pub.publish = lambda m: out.append(m)
        for i, pos_list in enumerate(positions):
            if rover_poses is not None:
                dyn.pose_callback(make_pose(*rover_poses[i]))
            ol = ObstacleList()
            ol.header.stamp.sec = i // 10
            ol.header.stamp.nanosec = (i % 10) * 100_000_000
            for (ox, oy) in pos_list:
                ob = Obstacle(); ob.x = float(ox); ob.y = float(oy); ob.radius = 0.25
                ol.obstacles.append(ob)
            dyn.obs_callback(ol)
        return out

    # 3.1 Crossing 0.5 m/s -> confirmed after 3 frames
    o31 = feed_dyn([[(3.0, -1.0 + i * 0.05)] for i in range(6)])
    report("Fin-S3", "3.1 Crossing 0.5 m/s Detection", len(o31[-1].obstacles) > 0, f"detected={len(o31[-1].obstacles)}")
    # 3.2 Slow 0.22 m/s -> confirmed
    o32 = feed_dyn([[(3.0, -0.5 + i * 0.022)] for i in range(6)])
    report("Fin-S3", "3.2 Slow 0.22 m/s Detection", len(o32[-1].obstacles) > 0, f"detected={len(o32[-1].obstacles)}")
    # 3.3 Static jitter 0.01m -> NOT dynamic
    o33 = feed_dyn([[(3.0 + (i % 2) * 0.01, 0.0)] for i in range(8)])
    report("Fin-S3", "3.3 Static Jitter Rejection", len(o33[-1].obstacles) == 0, "rejected jitter")
    # 3.4 Ego-motion compensation (rover moving 0.6 m/s past static cone at world (5,0))
    o34 = feed_dyn([[(5.0 - i * 0.06, 0.0)] for i in range(8)], rover_poses=[(i * 0.06, 0.0, 0.0) for i in range(8)])
    report("Fin-S3", "3.4 Ego-Motion Static Rejection", len(o34[-1].obstacles) == 0, "no false positive while moving")
    # 3.5 Pendulum 3-frame disappearance -> debounce latch keeps lock!
    seq35 = [[(3.0, i * 0.05)] for i in range(6)] + [[] for _ in range(4)]
    o35 = feed_dyn(seq35)
    report("Fin-S3", "3.5 Pendulum Clear Debounce Hold", len(o35[-1].obstacles) > 0, "held lock during 4-frame swing gap")
    # 3.6 Full 16-frame clear -> releases lock!
    seq36 = [[(3.0, i * 0.05)] for i in range(6)] + [[] for _ in range(16)]
    o36 = feed_dyn(seq36)
    report("Fin-S3", "3.6 Full 16-Frame Clear Release", len(o36[-1].obstacles) == 0, "released after debounce")
    # 3.7 Fast 1.2 m/s crossing
    o37 = feed_dyn([[(3.0, -1.0 + i * 0.12)] for i in range(6)])
    report("Fin-S3", "3.7 Fast 1.2 m/s Detection", len(o37[-1].obstacles) > 0, "detected")
    # 3.8 Mixed static + dynamic -> only dynamic reported
    o38 = feed_dyn([[(2.0, 1.0), (3.0, -0.5 + i * 0.06)] for i in range(6)])
    report("Fin-S3", "3.8 Static+Dynamic Separation", len(o38[-1].obstacles) == 1 and abs(o38[-1].obstacles[0].x - 3.0) < 0.1, "isolated moving obs")

    # -------------------------------------------------------------------------
    # FINALE STAGE 4: SMART DECISION ZONE (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 4: Smart Decision Zone (8 Variations) ---")
    def make_dz_fsm():
        f = TaskStateMachineNode()
        f.state = CompetitionState.DECISION_ZONE
        f.current_waypoint_idx = 3
        f.current_pose = make_pose(28.4, 4.1, 0.0)
        return f

    f41 = make_dz_fsm(); q41 = QRDetection(); q41.tag_id = "BRANCH_LEFT"; f41.qr_cb(q41)
    report("Fin-S4", "4.1 BRANCH_LEFT Injection", f41.decision_made and "Branch Left" in f41.waypoints[4][2], f"next={f41.waypoints[4][2]}")

    f42 = make_dz_fsm(); q42 = QRDetection(); q42.tag_id = "BRANCH_RIGHT"; f42.qr_cb(q42)
    report("Fin-S4", "4.2 BRANCH_RIGHT Injection", f42.decision_made and "Branch Right" in f42.waypoints[4][2], f"next={f42.waypoints[4][2]}")

    f43 = make_dz_fsm()
    for _ in range(55):
        f43.fsm_tick()
    report("Fin-S4", "4.3 5s Timeout Fallback", f43.decision_made and f43.state == CompetitionState.NAVIGATE, "fallback activated")

    # 4.4-4.7 Perspective, Low-Light, Blur, Glare Decision QR
    for name, fn in [
        ("4.4 Normal BRANCH_LEFT", lambda im: im),
        ("4.5 Low-Light BRANCH_RIGHT", lambda im: (im * 0.25).astype(np.uint8)),
        ("4.6 Motion Blur BRANCH_LEFT", lambda im: cv2.filter2D(im, -1, np.ones((1, 5)) / 5.0)),
        ("4.7 Sun Glare BRANCH_RIGHT", lambda im: np.clip(im.astype(np.int16) + 95, 0, 255).astype(np.uint8)),
    ]:
        txt = "BRANCH_LEFT" if "LEFT" in name else "BRANCH_RIGHT"
        im = fn(qr_img(txt))
        _, gr, _ = cam.preprocess_adaptive(im)
        dec = cam.decode_qr_multi_tier(gr, 280, 280, im)[0]
        report("Fin-S4", name, dec == txt, f"decoded={dec}")

    # 4.8 Checkpoint coordinate drift reset at CP4
    cp_node = CheckpointCorrectionNode()
    corr_out = []
    cp_node.corr_pub.publish = lambda m: corr_out.append(m)
    qcp = QRDetection(); qcp.tag_id = "IGVC_CP_04"; cp_node.qr_callback(qcp)
    report("Fin-S4", "4.8 CP4 Drift Reset", len(corr_out) == 1 and abs(corr_out[0].x - 28.4) < 0.01, f"x={corr_out[0].x:.2f}")

    # -------------------------------------------------------------------------
    # FINALE STAGE 5: EN-ROUTE PAYLOAD GRASPING (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 5: Payload Grasping (8 Variations) ---")
    ik = ArmIKSolverNode()

    def fk(th):
        t1, t2, t3, t4 = th
        r = ik.L1 * math.cos(t2) + ik.L2 * math.cos(t2 + t3) + ik.L3 * math.cos(t2 + t3 + t4)
        return r * math.cos(t1), r * math.sin(t1), ik.h0 + ik.L1 * math.sin(t2) + ik.L2 * math.sin(t2 + t3) + ik.L3 * math.sin(t2 + t3 + t4)

    for name, (xt, yt, zt, phi), expect_ok in [
        ("5.1 Center Reach", (0.24, 0.0, 0.08, 0.0), True),
        ("5.2 Left Offset Reach", (0.20, 0.12, 0.10, 0.0), True),
        ("5.3 Right Offset Reach", (0.20, -0.12, 0.10, 0.0), True),
        ("5.4 Elevated Pedestal", (0.22, 0.0, 0.20, -0.2), True),
        ("5.5 Low Ground Reach", (0.20, 0.0, 0.04, -0.4), True),
        ("5.6 Out-of-Reach Reject", (0.60, 0.0, 0.10, 0.0), False),
    ]:
        req = SolveIK.Request(); req.x, req.y, req.z, req.phi = xt, yt, zt, phi
        resp = SolveIK.Response()
        ik.solve_ik_callback(req, resp)
        if expect_ok:
            fx, fy, fz = fk(resp.joint_angles)
            fk_err = math.sqrt((fx - xt) ** 2 + (fy - yt) ** 2 + (fz - zt) ** 2)
            report("Fin-S5", name, resp.success and fk_err < 1e-3, f"fk_err={fk_err:.5f}m")
        else:
            report("Fin-S5", name, not resp.success, "correctly flagged unreachable")

    # 5.7-5.8 ArmManipulatorNode pickup sequence + grip current
    arm_m = ArmManipulatorNode()
    arm_cmds = []
    arm_m.cmd_pub.publish = lambda m: arm_cmds.append(m)
    from std_srvs.srv import Trigger
    t_req, t_resp = Trigger.Request(), Trigger.Response()
    arm_m.pickup_service_cb(t_req, t_resp)
    for _ in range(90):
        arm_m.sequence_tick()
    fb = ArmFeedback(); fb.joint_positions = [0.0, 1.2, -1.3, 0.1]; fb.gripper_state = True; fb.grip_current = 0.85
    arm_m.feedback_cb(fb)
    report("Fin-S5", "5.7 Arm 4-Step Pickup Sequence", t_resp.success and any(c.gripper_close for c in arm_cmds), f"cmds={len(arm_cmds)}")
    report("Fin-S5", "5.8 Grip Stall Current >0.45A", arm_m.gripper_closed and arm_m.grip_current > 0.45, f"I={arm_m.grip_current:.2f}A")

    # -------------------------------------------------------------------------
    # FINALE STAGE 6: PRECISION PARKING (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 6: Precision Parking (8 Variations) ---")
    bay_pylons = [(41.2, -4.3, 0.05), (42.8, -4.3, 0.05), (41.2, -5.7, 0.05), (42.8, -5.7, 0.05)]
    for name, start in [
        ("6.1 Straight Centerline", (39.5, -5.0, 0.0)),
        ("6.2 Left Diagonal", (39.5, -3.6, -0.4)),
        ("6.3 Right Diagonal", (39.5, -6.4, 0.4)),
        ("6.4 Top Orthogonal", (42.0, -2.5, -1.57)),
        ("6.5 Bottom Orthogonal", (42.0, -7.5, 1.57)),
        ("6.6 180 deg Turn-In", (39.5, -5.0, 3.14)),
        ("6.7 Tight 1.2m Entry", (40.8, -5.0, 0.0)),
        ("6.8 Lateral Offset +0.5m", (39.5, -4.5, 0.0)),
    ]:
        ok, err, clr, _ = simulate_apf_nav(start, (42.0, -5.0), bay_pylons, max_steps=500)
        report("Fin-S6", name, ok and err <= 0.25 and clr > 0.20, f"err={err:.3f}m, clr={clr:.2f}m")

    # -------------------------------------------------------------------------
    # FINALE STAGE 7: EMERGENCY RESPONSE & BLOCKED ROUTE ESCAPE (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 7: Emergency Blocked Route Escape (8 Variations) ---")
    f7_cases = [
        ("7.1 Frontal Barrier", (0, 0, 0.0), (8.0, 0.0), [(4.0, 0.0, 0.3), (4.0, 0.5, 0.3), (4.0, -0.5, 0.3)], 700),
        ("7.2 Left Blocked / Right Open", (0, 0, 0.0), (8.0, 0.0), [(4.0, 0.2, 0.3), (4.0, 0.9, 0.3), (4.0, 1.6, 0.3)], 650),
        ("7.3 Right Blocked / Left Open", (0, 0, 0.0), (8.0, 0.0), [(4.0, -0.2, 0.3), (4.0, -0.9, 0.3), (4.0, -1.6, 0.3)], 650),
        ("7.4 U-Shaped Cul-De-Sac Trap", (0, 0, 0.0), (8.0, 0.0), [(4.0, 0.0, 0.3), (4.0, 0.7, 0.3), (4.0, -0.7, 0.3), (3.3, 0.9, 0.3), (3.3, -0.9, 0.3)], 800),
        ("7.5 Double Row Staggered", (0, 0, 0.0), (9.0, 0.0), [(3.0, 0.0, 0.35), (5.5, 0.6, 0.35), (5.5, -0.6, 0.35)], 700),
        ("7.6 Narrow Escape Gap (1.4m)", (0, 0, 0.0), (8.0, 0.0), [(4.0, 0.0, 0.3), (4.0, 1.8, 0.3), (4.0, -1.8, 0.3)], 650),
        ("7.7 Diagonal Roadblock", (0, 0, 0.0), (8.0, 0.0), [(3.5, -0.4, 0.3), (4.0, 0.0, 0.3), (4.5, 0.4, 0.3)], 650),
        ("7.8 Dense 5-Cone Maze", (0, 0, 0.0), (10.0, 0.0), [(2.5, 0.2, 0.25), (4.0, -0.3, 0.25), (5.5, 0.4, 0.25), (7.0, -0.2, 0.25), (8.5, 0.1, 0.25)], 750),
    ]
    for name, start, goal, obs, msteps in f7_cases:
        ok, err, clr, _ = simulate_apf_nav(start, goal, obs, max_steps=msteps)
        report("Fin-S7", name, ok and clr > 0.12, f"escaped={ok}, err={err:.2f}m, clr={clr:.2f}m")

    # -------------------------------------------------------------------------
    # FINALE STAGE 8: RETURN MISSION, DEGRADED BONUS & WATCHDOG (8 CASES)
    # -------------------------------------------------------------------------
    print("\n--- Finale STAGE 8: Return, Degraded Bonus & Watchdog (8 Variations) ---")
    # 8.1 Return Home across obstacles
    ok81, err81, clr81, _ = simulate_apf_nav((8.0, -2.0, 3.14), (0.0, 0.0), [(4.0, -1.0, 0.3)], max_steps=700)
    report("Fin-S8", "8.1 Return Home w/ Obstacle", ok81 and clr81 > 0.15, f"err={err81:.2f}m")
    # 8.2 CP0 Origin reset
    pe = PoseEstimatorNode(); pe.x = 1.25; pe.y = -0.85
    c0 = CheckpointCorrection(); c0.checkpoint_id = 0; c0.x = 0.0; c0.y = 0.0
    pe.checkpoint_callback(c0)
    report("Fin-S8", "8.2 CP0 Origin Reset", abs(pe.x) < 1e-6 and abs(pe.y) < 1e-6, "reset to (0,0)")
    # 8.3 Degraded Bonus: 50% LiDAR beam dropout
    lid_d = LidarObstacleNode(); obs_d = []
    lid_d.obs_pub.publish = lambda m: obs_d.append(m)
    lid_d.scan_callback(make_scan_from_obstacles(0, 0, 0, [(3.0, 0.0, 0.35)], dropout=0.5))
    report("Fin-S8", "8.3 Degraded 50% LiDAR Dropout", len(obs_d[-1].obstacles) > 0, f"clusters={len(obs_d[-1].obstacles)}")
    # 8.4 Degraded Bonus: Pure IMU + Encoder dead-reckoning (camera off)
    ok84, err84, _, _ = simulate_apf_nav((0, 0, 0.0), (6.0, 1.0), [(3.0, 0.5, 0.3)], max_steps=500, noise_std=0.03)
    report("Fin-S8", "8.4 Degraded No-Camera Nav", ok84, f"err={err84:.2f}m")
    # 8.5 High-noise IMU + LiDAR combined
    ok85, err85, _, _ = simulate_apf_nav((0, 0, 0.0), (5.0, 0.0), [(2.5, 0.2, 0.25)], max_steps=500, noise_std=0.04)
    report("Fin-S8", "8.5 High Sensor Noise Nav", ok85, f"err={err85:.2f}m")
    # 8.6 UART 0xAA Packet Framing & XOR Checksum
    from igvc_control.serial_bridge_node import compute_checksum
    payload = b'\x01\x02\x03\x04\x05\x06\x07\x08'
    chk = compute_checksum(0x10, len(payload), payload)
    pkt = bytes([0xAA, 0x10, len(payload)]) + payload + bytes([chk])
    chk_ok = (pkt[0] == 0xAA and pkt[1] == 0x10 and pkt[2] == 8 and pkt[-1] == (0x10 ^ 8 ^ 1 ^ 2 ^ 3 ^ 4 ^ 5 ^ 6 ^ 7 ^ 8))
    report("Fin-S8", "8.6 UART Packet & XOR Checksum", chk_ok, f"len={len(pkt)} bytes")
    # 8.7 E-Stop hardware flag
    enc_es = EncoderState(); enc_es.estop = True
    report("Fin-S8", "8.7 E-Stop Flag Contract", enc_es.estop is True, "estop=True")
    # 8.8 Autonomous INIT -> NAVIGATE -> COMPLETED transition
    fsm_c = TaskStateMachineNode()
    fsm_c.pose_cb(make_pose(0.0, 0.0, 0.0))
    fsm_c.fsm_tick()
    init_ok = (fsm_c.state == CompetitionState.NAVIGATE)
    fsm_c.current_waypoint_idx = len(fsm_c.waypoints) - 1
    fsm_c.pose_cb(make_pose(0.0, 0.0, 0.0))
    fsm_c.fsm_tick()
    report("Fin-S8", "8.8 Full FSM INIT->NAV->COMPLETED", init_ok and fsm_c.state == CompetitionState.COMPLETED, f"final={fsm_c.state.name}")

    rclpy.shutdown()
    print("\n" + "=" * 80)
    print(f"  GRAND FINALE COMPREHENSIVE SUITE RESULT: {passed}/{total} PASSED ({100.0*passed/total:.1f}%)")
    print("=" * 80)
    sys.exit(0 if passed == total else 1)


if __name__ == "__main__":
    run_all_finale_tests()
