#!/usr/bin/env python3
"""
Interactive Motor Velocity PID & Speed Tuner for IGVC Rover
Compatible with ROS 2 Jazzy Jalisco | Works in Simulation & Physical Hardware

Controls:
  [q] / [a] : Kp (+ / - 0.1)     [Q] / [A] : Kp (+ / - 1.0)
  [w] / [s] : Ki (+ / - 0.02)    [W] / [S] : Ki (+ / - 0.10)
  [e] / [d] : Kd (+ / - 0.01)    [E] / [D] : Kd (+ / - 0.05)
  [r] / [f] : Target Velocity (+ / - 0.05 m/s)
  [t]       : Step Response Pulse (1-second step to test overshoot)
  [SPACE]   : Emergency Brake (target_v = 0.0)
  [x]       : Save current tuned values to YAML
  [ESC]     : Exit safely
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
from geometry_msgs.msg import Twist
from igvc_msgs.msg import EncoderState


class PIDTunerNode(Node):
    def __init__(self):
        super().__init__('interactive_pid_tuner')

        # Tuned parameters
        self.kp = 2.10
        self.ki = 0.25
        self.kd = 0.08

        self.target_v = 0.0
        self.target_w = 0.0

        # Physical constants
        self.wheel_radius = 0.10   # meters
        self.encoder_cpr = 39524   # RMCS-5030 CPR
        self.ticks_per_meter = self.encoder_cpr / (2.0 * math.pi * self.wheel_radius)

        # Measured telemetry
        self.last_ticks = [0] * 6
        self.delta_ticks = [0] * 6
        self.measured_v_left = 0.0
        self.measured_v_right = 0.0
        self.measured_v_avg = 0.0
        self.seq = 0
        self.estop = False
        self.last_msg_time = time.time()

        # Step response testing
        self.step_active = False
        self.step_start_time = 0.0
        self.step_target = 0.35
        self.peak_velocity = 0.0
        self.rise_time = 0.0
        self.settling_error = 0.0

        # ROS 2 Publisher & Subscriber
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.enc_sub = self.create_subscription(
            EncoderState, '/encoder_state', self.enc_callback, 10)

        # 20 Hz Command timer
        self.cmd_timer = self.create_timer(0.05, self.publish_cmd)

    def enc_callback(self, msg: EncoderState):
        now = time.time()
        dt = max(now - self.last_msg_time, 0.001)
        self.last_msg_time = now

        self.delta_ticks = list(msg.ticks)
        self.seq = msg.seq
        self.estop = msg.estop

        # Indices: 0:FL, 1:ML, 2:RL, 3:FR, 4:MR, 5:RR
        d_left = sum(msg.ticks[0:3]) / 3.0
        d_right = sum(msg.ticks[3:6]) / 3.0

        self.measured_v_left = (d_left / self.ticks_per_meter) / dt
        self.measured_v_right = (d_right / self.ticks_per_meter) / dt
        self.measured_v_avg = (self.measured_v_left + self.measured_v_right) / 2.0

        # Step response analysis
        if self.step_active:
            elapsed = now - self.step_start_time
            if self.measured_v_avg > self.peak_velocity:
                self.peak_velocity = self.measured_v_avg

            if self.rise_time == 0.0 and self.measured_v_avg >= 0.90 * self.step_target:
                self.rise_time = elapsed

            if elapsed >= 1.5:  # End of step test
                self.step_active = False
                self.target_v = 0.0
                self.settling_error = abs(self.step_target - self.measured_v_avg)

    def publish_cmd(self):
        cmd = Twist()
        cmd.linear.x = float(self.target_v)
        cmd.angular.z = float(self.target_w)
        self.cmd_pub.publish(cmd)

    def trigger_step_test(self):
        self.step_active = True
        self.step_start_time = time.time()
        self.peak_velocity = 0.0
        self.rise_time = 0.0
        self.target_v = self.step_target


def curses_interface(stdscr, node: PIDTunerNode):
    curses.curs_set(0)
    stdscr.nodelay(True)
    stdscr.timeout(50)  # 20 Hz UI refresh

    save_status_msg = ""
    save_status_timer = 0

    while rclpy.ok():
        key = stdscr.getch()

        if key != -1:
            # Quit on ESC or 'x'
            if key == 27:  # ESC
                node.target_v = 0.0
                node.publish_cmd()
                break

            # Emergency Stop
            elif key == ord(' '):
                node.target_v = 0.0

            # Kp Tuning
            elif key == ord('q'):
                node.kp += 0.10
            elif key == ord('a'):
                node.kp = max(0.0, node.kp - 0.10)
            elif key == ord('Q'):
                node.kp += 1.00
            elif key == ord('A'):
                node.kp = max(0.0, node.kp - 1.00)

            # Ki Tuning
            elif key == ord('w'):
                node.ki += 0.02
            elif key == ord('s'):
                node.ki = max(0.0, node.ki - 0.02)
            elif key == ord('W'):
                node.ki += 0.10
            elif key == ord('S'):
                node.ki = max(0.0, node.ki - 0.10)

            # Kd Tuning
            elif key == ord('e'):
                node.kd += 0.01
            elif key == ord('d'):
                node.kd = max(0.0, node.kd - 0.01)
            elif key == ord('E'):
                node.kd += 0.05
            elif key == ord('D'):
                node.kd = max(0.0, node.kd - 0.05)

            # Velocity Tuning
            elif key == ord('r'):
                node.target_v = min(1.20, node.target_v + 0.05)
            elif key == ord('f'):
                node.target_v = max(-1.20, node.target_v - 0.05)

            # Step test
            elif key == ord('t'):
                node.trigger_step_test()

            # Save to YAML
            elif key == ord('x') or key == ord('X'):
                out_path = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/tuned_pid.yaml'
                os.makedirs(os.path.dirname(out_path), exist_ok=True)
                data = {
                    'pid_gains': {
                        'kp': round(node.kp, 3),
                        'ki': round(node.ki, 3),
                        'kd': round(node.kd, 3),
                        'timestamp': time.strftime('%Y-%m-%d %H:%M:%S')
                    }
                }
                with open(out_path, 'w') as f:
                    yaml.dump(data, f)
                save_status_msg = f"Saved to {os.path.basename(out_path)}!"
                save_status_timer = 40

        # UI Rendering
        stdscr.erase()
        h, w = stdscr.getmaxyx()

        title = "=== IGVC ROVER | INTERACTIVE MOTOR PID & VELOCITY TUNER ==="
        stdscr.addstr(0, max(0, (w - len(title)) // 2), title, curses.A_BOLD | curses.A_STANDOUT)

        # PID Display Box
        stdscr.addstr(2, 2, f"PID GAINS:       Kp: {node.kp:6.2f}  |  Ki: {node.ki:6.3f}  |  Kd: {node.kd:6.3f}", curses.A_BOLD)
        stdscr.addstr(3, 2, "Adjust Gains:    [q/a] Kp±0.1   |  [w/s] Ki±0.02  |  [e/d] Kd±0.01")
        stdscr.addstr(4, 2, "Coarse Adjust:   [Q/A] Kp±1.0   |  [W/S] Ki±0.10  |  [E/D] Kd±0.05")

        # Velocity Command & Measured
        stdscr.addstr(6, 2, "─" * min(w - 4, 76))
        stdscr.addstr(7, 2, f"TARGET SPEED:    {node.target_v:+6.2f} m/s    (Adjust: [r] Accelerate / [f] Decelerate | [SPACE] Stop)", curses.A_BOLD)
        stdscr.addstr(8, 2, f"MEASURED LEFT:   {node.measured_v_left:+6.2f} m/s   |   MEASURED RIGHT: {node.measured_v_right:+6.2f} m/s")
        stdscr.addstr(9, 2, f"MEASURED AVG:    {node.measured_v_avg:+6.2f} m/s   |   ERROR e(t):    {(node.target_v - node.measured_v_avg):+6.2f} m/s")

        # ASCII Velocity Bar Graph
        bar_len = 30
        max_speed = 1.0
        v_norm = int(max(0, min(1.0, abs(node.measured_v_avg) / max_speed)) * bar_len)
        t_norm = int(max(0, min(1.0, abs(node.target_v) / max_speed)) * bar_len)
        bar_str = "[" + "=" * v_norm + " " * (bar_len - v_norm) + "]"
        stdscr.addstr(11, 2, f"Velocity Gauge:  {bar_str}  ({abs(node.measured_v_avg):.2f}/{max_speed:.2f} m/s)")

        # Encoder Raw Deltas
        stdscr.addstr(13, 2, "─" * min(w - 4, 76))
        ticks_str = f"Ticks: FL={node.delta_ticks[0]:+5d} ML={node.delta_ticks[1]:+5d} RL={node.delta_ticks[2]:+5d} | FR={node.delta_ticks[3]:+5d} MR={node.delta_ticks[4]:+5d} RR={node.delta_ticks[5]:+5d}"
        stdscr.addstr(14, 2, ticks_str)
        stdscr.addstr(15, 2, f"Sequence: {node.seq} | E-Stop: {'TRIGGERED' if node.estop else 'OK'} | Rate: 50 Hz")

        # Step Response Diagnostics
        stdscr.addstr(17, 2, "─" * min(w - 4, 76))
        step_txt = "ACTIVE RUNNING..." if node.step_active else "IDLE (Press [t] to run 1.5s pulse test)"
        stdscr.addstr(18, 2, f"STEP RESPONSE TEST:  {step_txt}", curses.A_BOLD)
        overshoot = max(0.0, (node.peak_velocity - node.step_target) / node.step_target * 100.0) if node.step_target > 0 else 0.0
        stdscr.addstr(19, 2, f"Peak: {node.peak_velocity:.2f} m/s | Overshoot: {overshoot:5.1f}% | Rise Time (90%): {node.rise_time:.2f}s | Settling Err: {node.settling_error:.3f}m/s")

        # Footer
        stdscr.addstr(21, 2, "Commands: [t] Step Test  |  [x] Save YAML  |  [SPACE] E-Stop  |  [ESC] Exit")
        if save_status_timer > 0:
            stdscr.addstr(22, 2, f"STATUS: {save_status_msg}", curses.A_STANDOUT)
            save_status_timer -= 1

        stdscr.refresh()

    node.target_v = 0.0
    node.publish_cmd()


def main(args=None):
    rclpy.init(args=args)
    node = PIDTunerNode()

    # Spin ROS 2 in background daemon thread
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        curses.wrapper(curses_interface, node)
    except KeyboardInterrupt:
        pass
    finally:
        node.target_v = 0.0
        node.publish_cmd()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
