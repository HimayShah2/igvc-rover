#!/usr/bin/env python3
"""
Interactive Artificial Potential Field (APF) & Motion Planner Tuner for IGVC Rover
Compatible with ROS 2 Jazzy Jalisco | Works in Simulation & Physical Hardware

Controls:
  [u] / [j] : Attractive Gain (k_att)     ±0.10   [U] / [J] : ±0.50
  [i] / [k] : Repulsive Gain (k_rep)      ±0.20   [I] / [K] : ±1.00
  [o] / [l] : Influence Radius (d0)       ±0.10m  [O] / [L] : ±0.50m
  [t] / [g] : Max Linear Speed (v_max)    ±0.05m/s
  [y] / [h] : Max Turn Speed (w_max)      ±0.10rad/s
  [m]       : Trigger Manual Local-Minima Escape Kick (±45° perturbation)
  [s]       : Save Tuned Parameters to rover_params.yaml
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
from geometry_msgs.msg import PoseStamped, Twist
from igvc_msgs.msg import ObstacleList


class APFTunerNode(Node):
    def __init__(self):
        super().__init__('interactive_apf_tuner')

        # Default APF & Velocity Parameters
        self.k_att = 1.00
        self.k_rep = 1.50
        self.d0 = 1.80
        self.v_max = 0.60
        self.w_max = 1.20

        # Live State
        self.current_pose = None
        self.goal_pose = None
        self.obstacle_count = 0
        self.nearest_obstacle_dist = float('inf')
        self.calculated_cmd_v = 0.0
        self.calculated_cmd_w = 0.0

        # Subscribers
        self.pose_sub = self.create_subscription(
            PoseStamped, '/pose', self.pose_cb, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/target_waypoint', self.goal_cb, 10)
        self.obs_sub = self.create_subscription(
            ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_cb, 10)

        # Publisher for manual escape kick injection
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

    def pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    def goal_cb(self, msg: PoseStamped):
        self.goal_pose = msg

    def obs_cb(self, msg: ObstacleList):
        self.obstacle_count = len(msg.obstacles)
        if self.obstacle_count > 0:
            self.nearest_obstacle_dist = min(
                math.hypot(obs.x, obs.y) for obs in msg.obstacles
            )
        else:
            self.nearest_obstacle_dist = float('inf')

    def cmd_cb(self, msg: Twist):
        self.calculated_cmd_v = msg.linear.x
        self.calculated_cmd_w = msg.angular.z

    def inject_escape_kick(self):
        cmd = Twist()
        cmd.linear.x = 0.15
        cmd.angular.z = 0.85  # Turn left escape
        self.cmd_pub.publish(cmd)


def curses_interface(stdscr, node: APFTunerNode):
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

            # k_att
            elif key == ord('u'): node.k_att = max(0.1, node.k_att + 0.10)
            elif key == ord('j'): node.k_att = max(0.1, node.k_att - 0.10)
            elif key == ord('U'): node.k_att = max(0.1, node.k_att + 0.50)
            elif key == ord('J'): node.k_att = max(0.1, node.k_att - 0.50)

            # k_rep
            elif key == ord('i'): node.k_rep = max(0.1, node.k_rep + 0.20)
            elif key == ord('k'): node.k_rep = max(0.1, node.k_rep - 0.20)
            elif key == ord('I'): node.k_rep = max(0.1, node.k_rep + 1.00)
            elif key == ord('K'): node.k_rep = max(0.1, node.k_rep - 1.00)

            # d0
            elif key == ord('o'): node.d0 = max(0.3, node.d0 + 0.10)
            elif key == ord('l'): node.d0 = max(0.3, node.d0 - 0.10)
            elif key == ord('O'): node.d0 = max(0.3, node.d0 + 0.50)
            elif key == ord('L'): node.d0 = max(0.3, node.d0 - 0.50)

            # v_max
            elif key == ord('t'): node.v_max = max(0.1, min(1.5, node.v_max + 0.05))
            elif key == ord('g'): node.v_max = max(0.1, min(1.5, node.v_max - 0.05))

            # w_max
            elif key == ord('y'): node.w_max = max(0.2, min(2.5, node.w_max + 0.10))
            elif key == ord('h'): node.w_max = max(0.2, min(2.5, node.w_max - 0.10))

            # Escape kick
            elif key == ord('m') or key == ord('M'):
                node.inject_escape_kick()
                status_msg = "Injected Local-Minima Escape Perturbation!"
                status_timer = 30

            # Save to rover_params.yaml
            elif key == ord('s') or key == ord('S'):
                params_file = '/home/himayspc/igvc-rover-master/src/igvc_bringup/config/rover_params.yaml'
                try:
                    with open(params_file, 'r') as f:
                        data = yaml.safe_load(f) or {}

                    if 'local_planner_node' not in data:
                        data['local_planner_node'] = {'ros__parameters': {}}

                    lp_params = data['local_planner_node']['ros__parameters']
                    lp_params['k_att'] = round(node.k_att, 2)
                    lp_params['k_rep'] = round(node.k_rep, 2)
                    lp_params['influence_radius'] = round(node.d0, 2)
                    lp_params['max_linear_velocity'] = round(node.v_max, 2)
                    lp_params['max_angular_velocity'] = round(node.w_max, 2)

                    with open(params_file, 'w') as f:
                        yaml.dump(data, f, default_flow_style=False)

                    status_msg = f"Updated and saved to {os.path.basename(params_file)}!"
                    status_timer = 40
                except Exception as e:
                    status_msg = f"Save error: {e}"
                    status_timer = 40

        # UI Rendering
        stdscr.erase()
        h, w = stdscr.getmaxyx()

        title = "=== IGVC ROVER | ARTIFICIAL POTENTIAL FIELD (APF) TUNER ==="
        stdscr.addstr(0, max(0, (w - len(title)) // 2), title, curses.A_BOLD | curses.A_STANDOUT)

        stdscr.addstr(2, 2, f"ATTRACTIVE GAIN (k_att):  {node.k_att:6.2f}    [u / j] ±0.10   [U / J] ±0.50", curses.A_BOLD)
        stdscr.addstr(3, 2, f"REPULSIVE GAIN  (k_rep):  {node.k_rep:6.2f}    [i / k] ±0.20   [I / K] ±1.00", curses.A_BOLD)
        stdscr.addstr(4, 2, f"INFLUENCE RADIUS (d0):    {node.d0:6.2f} m  [o / l] ±0.10m  [O / L] ±0.50m", curses.A_BOLD)
        stdscr.addstr(5, 2, f"MAX LINEAR SPEED (v_max): {node.v_max:6.2f} m/s  [t / g] ±0.05m/s")
        stdscr.addstr(6, 2, f"MAX TURN SPEED   (w_max): {node.w_max:6.2f} r/s  [y / h] ±0.10rad/s")

        stdscr.addstr(8, 2, "─" * min(w - 4, 76))
        stdscr.addstr(9, 2, "LIVE NAVIGATION & OBSTACLE TELEMETRY:", curses.A_UNDERLINE)

        # Position readout
        if node.current_pose:
            rx = node.current_pose.pose.position.x
            ry = node.current_pose.pose.position.y
            stdscr.addstr(11, 2, f"Rover Pose:      x={rx:+6.2f}m, y={ry:+6.2f}m")
        else:
            stdscr.addstr(11, 2, "Rover Pose:      WAITING FOR /pose...")

        if node.goal_pose:
            gx = node.goal_pose.pose.position.x
            gy = node.goal_pose.pose.position.y
            stdscr.addstr(12, 2, f"Target Waypoint: gx={gx:+6.2f}m, gy={gy:+6.2f}m")
        else:
            stdscr.addstr(12, 2, "Target Waypoint: WAITING FOR /target_waypoint...")

        # Obstacle proximity
        obs_str = f"{node.nearest_obstacle_dist:.2f} m" if node.nearest_obstacle_dist < 50 else "CLEAR (>10m)"
        alert = " [CAUTION: INSIDE INFLUENCE RADIUS]" if (node.nearest_obstacle_dist <= node.d0) else " [SAFE]"
        stdscr.addstr(14, 2, f"Obstacles Count: {node.obstacle_count} clusters  |  Nearest: {obs_str}{alert}")

        # Computed velocity command
        stdscr.addstr(16, 2, f"APF OUTPUT:      Linear v={node.calculated_cmd_v:+6.2f} m/s  |  Angular w={node.calculated_cmd_w:+6.2f} rad/s")

        stdscr.addstr(18, 2, "─" * min(w - 4, 76))
        stdscr.addstr(19, 2, "Actions:  [m] Test Escape Perturbation  |  [s] Save YAML  |  [ESC] Exit")

        if status_timer > 0:
            stdscr.addstr(21, 2, f"STATUS: {status_msg}", curses.A_STANDOUT)
            status_timer -= 1

        stdscr.refresh()


def main(args=None):
    rclpy.init(args=args)
    node = APFTunerNode()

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
