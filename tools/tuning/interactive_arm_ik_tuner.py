#!/usr/bin/env python3
"""
Interactive 4-DOF Cartesian Inverse Kinematics (IK) Tuner for IGVC Rover
Robofest Gujarat 6.0 | Appendix 5.6 Analytical Closed-Form Equations

Controls:
  [w] / [s] : Reach X (Forward / Backward)   ±1.0 cm  [W] / [S] : ±5.0 cm
  [a] / [d] : Reach Y (Left / Right)         ±1.0 cm  [A] / [D] : ±5.0 cm
  [r] / [f] : Height Z (Up / Down)           ±1.0 cm  [R] / [F] : ±5.0 cm
  [t] / [g] : Gripper Pitch Angle (phi)      ±2.0 deg
  [SPACE]   : Toggle Gripper Clamp
  [h]       : Reset to Default Payload Grasp Target
  [c]       : Save Tuned Target as Competition Payload Waypoint
  [ESC]     : Exit
"""

import sys
import os
import time
import math
import curses
import yaml
import threading

import rclpy
from rclpy.node import Node
from igvc_msgs.msg import ArmCommand, ArmFeedback
from igvc_msgs.srv import SolveIK


class ArmIKTunerNode(Node):
    def __init__(self):
        super().__init__('interactive_arm_ik_tuner')

        # Link lengths from Robofest proposal (meters)
        self.L1 = 0.12       # Shoulder-to-elbow
        self.L2 = 0.15       # Elbow-to-wrist
        self.L3 = 0.10       # Wrist-to-gripper-tip
        self.h0 = 0.08       # Waist height above ground/chassis base

        # Joint angle trim offsets (radians) to compensate for spline misalignment
        self.trims = [0.0, 0.0, 0.0, 0.0]

        # Cartesian End-Effector Target (meters, radians)
        self.target_x = 0.22   # 22 cm forward
        self.target_y = 0.00   # Centered
        self.target_z = 0.05   # 5 cm above ground
        self.target_phi = -0.35 # Slightly angled down for grasp

        self.gripper_closed = False

        # Computed joint angles (radians)
        self.solved_joints = [0.0, 0.0, 0.0, 0.0]
        self.ik_solvable = True
        self.singular_reason = "OK"

        # Telemetry from arm
        self.actual_joints = [0.0, 0.0, 0.0, 0.0]
        self.actual_current = 0.0
        self.last_fb_time = time.time()

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
        self.fb_sub = self.create_subscription(
            ArmFeedback, '/arm_feedback', self.feedback_cb, 10)

        # Solve initial IK
        self.recompute_ik()

        # 10 Hz command publishing timer
        self.timer = self.create_timer(0.10, self.publish_cmd)

    def feedback_cb(self, msg: ArmFeedback):
        if len(msg.joint_positions) >= 4:
            self.actual_joints = list(msg.joint_positions[:4])
        self.actual_current = msg.grip_current
        self.last_fb_time = time.time()

    def publish_cmd(self):
        if not self.ik_solvable:
            return
        cmd = ArmCommand()
        # Apply trim calibration offsets
        cmd.joint_angles = [
            float(self.solved_joints[i] + self.trims[i]) for i in range(4)
        ]
        cmd.gripper_close = bool(self.gripper_closed)
        self.cmd_pub.publish(cmd)

    def recompute_ik(self):
        """
        Exact closed-form solution from Appendix 5.6 of report
        """
        x_t = self.target_x
        y_t = self.target_y
        z_t = self.target_z
        phi_t = self.target_phi

        # 1. Waist yaw
        theta1 = math.atan2(y_t, x_t)

        # 2. Planar projection in arm plane
        r_target = math.hypot(x_t, y_t)
        r_wrist = r_target - self.L3 * math.cos(phi_t)
        z_prime_wrist = (z_t - self.h0) - self.L3 * math.sin(phi_t)

        d_sq = r_wrist * r_wrist + z_prime_wrist * z_prime_wrist
        numerator = d_sq - self.L1 * self.L1 - self.L2 * self.L2
        denominator = 2.0 * self.L1 * self.L2

        if abs(denominator) < 1e-6:
            self.ik_solvable = False
            self.singular_reason = "Link length error (div by zero)"
            return

        D = numerator / denominator

        if abs(D) > 1.0:
            self.ik_solvable = False
            self.singular_reason = f"OUT OF REACH (D={D:.2f} > 1.0)"
            return

        # 3. Elbow-down configuration
        theta3 = math.atan2(-math.sqrt(max(0.0, 1.0 - D * D)), D)

        # 4. Shoulder angle
        beta = math.atan2(z_prime_wrist, r_wrist)
        gamma = math.atan2(self.L2 * math.sin(theta3), self.L1 + self.L2 * math.cos(theta3))
        theta2 = beta - gamma

        # 5. Wrist angle
        theta4 = phi_t - theta2 - theta3

        # 6. Physical joint limit validation
        limits = [(-1.57, 1.57), (-1.57, 1.57), (-2.00, 2.00), (-1.57, 1.57)]
        angles = [theta1, theta2, theta3, theta4]

        for i in range(4):
            if not (limits[i][0] <= angles[i] <= limits[i][1]):
                self.ik_solvable = False
                self.singular_reason = f"JOINT {i+1} LIMIT EXCEEDED ({math.degrees(angles[i]):.1f}°)"
                return

        self.solved_joints = angles
        self.ik_solvable = True
        self.singular_reason = "SOLVABLE"


def curses_interface(stdscr, node: ArmIKTunerNode):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(50)  # 20 Hz UI

    status_msg = ""
    status_timer = 0

    while rclpy.ok():
        key = stdscr.getch()

        if key != -1:
            if key == 27:  # ESC
                break

            # X (Reach)
            elif key == ord('w'): node.target_x = min(0.35, node.target_x + 0.01); node.recompute_ik()
            elif key == ord('s'): node.target_x = max(0.10, node.target_x - 0.01); node.recompute_ik()
            elif key == ord('W'): node.target_x = min(0.35, node.target_x + 0.05); node.recompute_ik()
            elif key == ord('S'): node.target_x = max(0.10, node.target_x - 0.05); node.recompute_ik()

            # Y (Lateral)
            elif key == ord('a'): node.target_y = min(0.20, node.target_y + 0.01); node.recompute_ik()
            elif key == ord('d'): node.target_y = max(-0.20, node.target_y - 0.01); node.recompute_ik()
            elif key == ord('A'): node.target_y = min(0.20, node.target_y + 0.05); node.recompute_ik()
            elif key == ord('D'): node.target_y = max(-0.20, node.target_y - 0.05); node.recompute_ik()

            # Z (Height)
            elif key == ord('r'): node.target_z = min(0.30, node.target_z + 0.01); node.recompute_ik()
            elif key == ord('f'): node.target_z = max(-0.05, node.target_z - 0.01); node.recompute_ik()
            elif key == ord('R'): node.target_z = min(0.30, node.target_z + 0.05); node.recompute_ik()
            elif key == ord('F'): node.target_z = max(-0.05, node.target_z - 0.05); node.recompute_ik()

            # Gripper Pitch (phi)
            elif key == ord('t'): node.target_phi = min(1.0, node.target_phi + 0.05); node.recompute_ik()
            elif key == ord('g'): node.target_phi = max(-1.5, node.target_phi - 0.05); node.recompute_ik()

            # Toggle Gripper
            elif key == ord(' '):
                node.gripper_closed = not node.gripper_closed

            # Reset default
            elif key == ord('h') or key == ord('H'):
                node.target_x = 0.22
                node.target_y = 0.00
                node.target_z = 0.05
                node.target_phi = -0.35
                node.recompute_ik()
                status_msg = "Reset to default grasp pose"
                status_timer = 30

            # Save calibrated target
            elif key == ord('c') or key == ord('C'):
                out_path = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/calibrated_grasp_pose.yaml'
                os.makedirs(os.path.dirname(out_path), exist_ok=True)
                data = {
                    'payload_grasp_target': {
                        'x': round(node.target_x, 4),
                        'y': round(node.target_y, 4),
                        'z': round(node.target_z, 4),
                        'phi': round(node.target_phi, 4),
                        'gripper_closed': bool(node.gripper_closed),
                        'solved_angles_deg': [round(math.degrees(a), 2) for a in node.solved_joints]
                    }
                }
                with open(out_path, 'w') as f:
                    yaml.dump(data, f)
                status_msg = f"Saved calibrated target to {os.path.basename(out_path)}!"
                status_timer = 40

        # UI Rendering
        stdscr.erase()
        h, w = stdscr.getmaxyx()

        title = "=== IGVC ROVER | 4-DOF CARTESIAN IK & REACHABILITY TUNER ==="
        stdscr.addstr(0, max(0, (w - len(title)) // 2), title, curses.A_BOLD | curses.A_STANDOUT)

        stdscr.addstr(2, 2, "Cartesian Controls:  [w/s] Reach X ±1cm  |  [a/d] Reach Y ±1cm  |  [r/f] Height Z ±1cm")
        stdscr.addstr(3, 2, "Coarse Controls:     [W/S] Reach X ±5cm  |  [A/D] Reach Y ±5cm  |  [R/F] Height Z ±5cm")
        stdscr.addstr(4, 2, "Approach Angle:      [t/g] Gripper Pitch (phi) ±3°  |  [SPACE] Gripper Clamp")
        stdscr.addstr(5, 2, "─" * min(w - 4, 76))

        # Target Coordinates
        stdscr.addstr(7, 2, "DESIRED END-EFFECTOR GRASP TARGET:", curses.A_BOLD)
        stdscr.addstr(8, 2, f"  Forward Reach (X): {node.target_x*100:6.1f} cm   (Distance in front of arm base)")
        stdscr.addstr(9, 2, f"  Lateral Offset(Y): {node.target_y*100:6.1f} cm   (Lateral center offset)")
        stdscr.addstr(10, 2, f"  Height AGL    (Z): {node.target_z*100:6.1f} cm   (Altitude above ground plane)")
        stdscr.addstr(11, 2, f"  Approach Pitch(phi): {math.degrees(node.target_phi):6.1f}°   (Gripper orientation angle)")

        # IK Solvability Status
        stdscr.addstr(13, 2, "─" * min(w - 4, 76))
        status_flag = "VALID & REACHABLE" if node.ik_solvable else f"UNREACHABLE: {node.singular_reason}"
        status_attr = (curses.A_BOLD | curses.A_STANDOUT) if not node.ik_solvable else curses.A_BOLD
        stdscr.addstr(14, 2, f"IK SOLUTION STATUS:  [{status_flag}]", status_attr)

        # Solved Angles
        stdscr.addstr(16, 2, "ANALYTICAL JOINT ANGLES (Appendix 5.6):", curses.A_UNDERLINE)
        j_names = ["Joint 1 (Waist Yaw)    ", "Joint 2 (Shoulder Pitch)", "Joint 3 (Elbow Pitch)   ", "Joint 4 (Wrist Pitch)   "]
        for i in range(4):
            sol_rad = node.solved_joints[i]
            sol_deg = math.degrees(sol_rad)
            act_rad = node.actual_joints[i]
            stdscr.addstr(17 + i, 2, f"  {j_names[i]}: Solved={sol_deg:+6.1f}° ({sol_rad:+5.2f} rad)  |  Live Actual={act_rad:+5.2f} rad")

        stdscr.addstr(22, 2, f"GRIPPER: {'CLOSED [CLAMPED]' if node.gripper_closed else 'OPEN [RELEASED]'} | Grip Current: {node.actual_current:.2f} A")
        stdscr.addstr(23, 2, "Actions: [c] Save Target to YAML  |  [h] Reset Default  |  [ESC] Exit")

        if status_timer > 0:
            stdscr.addstr(24, 2, f"STATUS: {status_msg}", curses.A_STANDOUT)
            status_timer -= 1

        stdscr.refresh()


def main(args=None):
    rclpy.init(args=args)
    node = ArmIKTunerNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        curses.wrapper(curses_interface, node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
