#!/usr/bin/env python3
"""
Interactive 4-DOF Manipulator Arm Jogger & Posture Calibrator for IGVC Rover
Compatible with ROS 2 Jazzy Jalisco | Works with Gazebo Sim & the physical Arduino Mega

Controls:
  Joint 1 (Waist Yaw):     [1] / [q] (±0.05 rad)  |  [!] / [Q] (±0.20 rad)
  Joint 2 (Shoulder):      [2] / [w] (±0.05 rad)  |  [@] / [W] (±0.20 rad)
  Joint 3 (Elbow):         [3] / [e] (±0.05 rad)  |  [#] / [E] (±0.20 rad)
  Joint 4 (Wrist):         [4] / [r] (±0.05 rad)  |  [$] / [R] (±0.20 rad)
  Gripper Toggle:          [g] or [SPACE] (Open / Close)
  Presets:
    [h] Home/Stow          [k] Approach Ready     [l] Ground Grasp
  [s] Save Current Posture to YAML Presets
  [ESC] Exit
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


class ArmJoggerNode(Node):
    def __init__(self):
        super().__init__('interactive_arm_jogger')

        # Joint angle limits (radians)
        self.limits = [
            (-1.57, 1.57),   # Joint 1: Waist Yaw
            (-1.57, 1.57),   # Joint 2: Shoulder Pitch
            (-2.00, 2.00),   # Joint 3: Elbow Pitch
            (-1.57, 1.57)    # Joint 4: Wrist Pitch
        ]

        # Commanded joint targets (radians)
        self.target_angles = [0.0, 1.20, -1.30, 0.10]  # Default: Stowed
        self.target_gripper = False

        # Measured telemetry from the Mega or simulation
        self.actual_angles = [0.0, 1.20, -1.30, 0.10]
        self.actual_gripper = False
        self.actual_current = 0.0
        self.feedback_received = False
        self.last_fb_time = time.time()

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
        self.fb_sub = self.create_subscription(
            ArmFeedback, '/arm_feedback', self.feedback_cb, 10)

        # 10 Hz Command loop
        self.timer = self.create_timer(0.10, self.publish_cmd)

    def feedback_cb(self, msg: ArmFeedback):
        if len(msg.joint_positions) >= 4:
            self.actual_angles = list(msg.joint_positions[:4])
        self.actual_gripper = msg.gripper_state
        self.actual_current = msg.grip_current
        self.feedback_received = True
        self.last_fb_time = time.time()

    def publish_cmd(self):
        msg = ArmCommand()
        msg.joint_angles = [float(a) for a in self.target_angles]
        msg.gripper_close = bool(self.target_gripper)
        self.cmd_pub.publish(msg)

    def adjust_joint(self, index: int, delta: float):
        min_lim, max_lim = self.limits[index]
        self.target_angles[index] = max(min_lim, min(max_lim, self.target_angles[index] + delta))

    def set_preset(self, angles, gripper: bool):
        for i in range(4):
            min_lim, max_lim = self.limits[i]
            self.target_angles[i] = max(min_lim, min(max_lim, angles[i]))
        self.target_gripper = gripper


def curses_interface(stdscr, node: ArmJoggerNode):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(50)  # 20 Hz UI

    status_msg = ""
    status_timer = 0

    joint_names = ["1. Waist (Yaw)    ", "2. Shoulder (Pitch)", "3. Elbow (Pitch)   ", "4. Wrist (Pitch)   "]

    while rclpy.ok():
        key = stdscr.getch()

        if key != -1:
            if key == 27:  # ESC
                break

            # Joint 1
            elif key == ord('1'): node.adjust_joint(0, +0.05)
            elif key == ord('q'): node.adjust_joint(0, -0.05)
            elif key == ord('!'): node.adjust_joint(0, +0.20)
            elif key == ord('Q'): node.adjust_joint(0, -0.20)

            # Joint 2
            elif key == ord('2'): node.adjust_joint(1, +0.05)
            elif key == ord('w'): node.adjust_joint(1, -0.05)
            elif key == ord('@'): node.adjust_joint(1, +0.20)
            elif key == ord('W'): node.adjust_joint(1, -0.20)

            # Joint 3
            elif key == ord('3'): node.adjust_joint(2, +0.05)
            elif key == ord('e'): node.adjust_joint(2, -0.05)
            elif key == ord('#'): node.adjust_joint(2, +0.20)
            elif key == ord('E'): node.adjust_joint(2, -0.20)

            # Joint 4
            elif key == ord('4'): node.adjust_joint(3, +0.05)
            elif key == ord('r'): node.adjust_joint(3, -0.05)
            elif key == ord('$'): node.adjust_joint(3, +0.20)
            elif key == ord('R'): node.adjust_joint(3, -0.20)

            # Gripper
            elif key == ord('g') or key == ord(' '):
                node.target_gripper = not node.target_gripper

            # Presets
            elif key == ord('h') or key == ord('H'):
                node.set_preset([0.0, 1.20, -1.30, 0.10], False)
                status_msg = "Applied Preset: HOME / STOW"
                status_timer = 30
            elif key == ord('k') or key == ord('K'):
                node.set_preset([0.0, 0.50, -0.80, 0.30], False)
                status_msg = "Applied Preset: APPROACH READY"
                status_timer = 30
            elif key == ord('l') or key == ord('L'):
                node.set_preset([0.0, 0.25, -0.60, 0.35], True)
                status_msg = "Applied Preset: GROUND GRASP"
                status_timer = 30

            # Save Posture
            elif key == ord('s') or key == ord('S'):
                out_path = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/arm_posture_presets.yaml'
                os.makedirs(os.path.dirname(out_path), exist_ok=True)
                preset_name = f"custom_pose_{int(time.time()) % 1000}"
                entry = {
                    preset_name: {
                        'waist': round(node.target_angles[0], 3),
                        'shoulder': round(node.target_angles[1], 3),
                        'elbow': round(node.target_angles[2], 3),
                        'wrist': round(node.target_angles[3], 3),
                        'gripper_closed': bool(node.target_gripper)
                    }
                }
                existing = {}
                if os.path.exists(out_path):
                    with open(out_path, 'r') as f:
                        existing = yaml.safe_load(f) or {}
                existing.update(entry)
                with open(out_path, 'w') as f:
                    yaml.dump(existing, f)
                status_msg = f"Saved '{preset_name}' to {os.path.basename(out_path)}!"
                status_timer = 40

        # UI Rendering
        stdscr.erase()
        h, w = stdscr.getmaxyx()

        title = "=== IGVC ROVER | 4-DOF MANIPULATOR KEYBOARD JOGGER ==="
        stdscr.addstr(0, max(0, (w - len(title)) // 2), title, curses.A_BOLD | curses.A_STANDOUT)

        stdscr.addstr(2, 2, "Controls: [+] Increase [1, 2, 3, 4]  |  [-] Decrease [q, w, e, r]  |  [g/SPACE] Gripper")
        stdscr.addstr(3, 2, "Presets:  [h] Home/Stow  |  [k] Ready Approach  |  [l] Low Grasp  |  [s] Save Pose")
        stdscr.addstr(4, 2, "─" * min(w - 4, 76))

        # Joint angle bars
        bar_width = 24
        for i in range(4):
            min_l, max_l = node.limits[i]
            target_a = node.target_angles[i]
            actual_a = node.actual_angles[i]
            target_deg = math.degrees(target_a)
            actual_deg = math.degrees(actual_a)

            # Normalize to [0, bar_width]
            norm = (target_a - min_l) / (max_l - min_l)
            bar_pos = int(max(0, min(1.0, norm)) * bar_width)
            bar_str = "[" + "-" * bar_pos + "O" + "-" * (bar_width - bar_pos) + "]"

            line = f"{joint_names[i]}: Target={target_a:+6.2f} rad ({target_deg:+6.1f}°)  {bar_str}  Actual={actual_a:+6.2f} rad"
            stdscr.addstr(6 + i * 2, 2, line, curses.A_BOLD if i == 0 else curses.A_NORMAL)

        # Gripper Status
        stdscr.addstr(15, 2, "─" * min(w - 4, 76))
        grip_state_str = "CLOSED [CLAMPED]" if node.target_gripper else "OPEN [RELEASED]"
        grip_color = curses.A_BOLD | curses.A_STANDOUT
        stdscr.addstr(16, 2, f"GRIPPER STATE:     {grip_state_str} (Toggle: [SPACE] or [g])", grip_color)
        stdscr.addstr(17, 2, f"GRIP SENSE CURRENT:{node.actual_current:6.2f} A  ({'STALLED / LOAD DETECTED' if node.actual_current > 0.40 else 'NORMAL / IDLE'})")

        # Telemetry Connection
        comm_status = "ONLINE (Active 10 Hz)" if (time.time() - node.last_fb_time < 0.5) else "WAITING FOR FEEDBACK..."
        stdscr.addstr(19, 2, f"FEEDBACK STATUS:   {comm_status}")

        if status_timer > 0:
            stdscr.addstr(21, 2, f"STATUS: {status_msg}", curses.A_STANDOUT)
            status_timer -= 1

        stdscr.refresh()


def main(args=None):
    rclpy.init(args=args)
    node = ArmJoggerNode()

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
