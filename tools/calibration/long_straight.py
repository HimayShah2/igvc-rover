#!/usr/bin/env python3
"""Long straight run (default 15 m) with IMU heading hold. The rover MOVES: only with --confirm, only when the owner said go.

No wheel encoders: the run is TIMED. time = distance / (v * gain), gain = --gain (motor_gain, 1.03 measured 2026-12-18). You tape the real distance after.
Needs the bridge up (drive_base.sh or the full launch), /imu/data, and /scan for the stop-ahead check (--no-scan-stop to disable).
Never opens the Mega port. Needs a clear, flat lane of distance + 1 m, a person at the E-stop, walking beside or ahead of the rover.

  python3 tools/calibration/long_straight.py --confirm --distance 15 --v 0.3
  Mark the front centre on the floor at the start. After the stop, type the tape distance in m and the sideways offset in m (+ = left of the start line).

Stops (zero Twist, also on Ctrl-C and on any error): the time is up; the IMU heading error passes --abort-deg (default 20); /imu/data silent for 1 s;
an obstacle closer than --stop-m (default 0.6 m) within +-25 deg ahead in /scan; /scan silent for 1.5 s. Hard limits: v <= 0.3 m/s (0.6 with --allow-fast), distance <= 20 m, run <= 90 s.
Heading hold: w = -kp * (yaw - yaw_start), |w| <= 0.5 rad/s (same law as motor_calibration.py drift).
PASS: the distance is within 5 % of the planned one, and the sideways offset is under 0.30 m over 15 m (about 1.1 deg). One RESULT line.
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

MAX_V, MAX_DIST, MAX_T, RATE = 0.3, 20.0, 90.0, 20.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Run(Node):
    def __init__(self):
        super().__init__('long_straight')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Imu, '/imu/data', self._imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)
        self.yaw = None
        self.t_imu = self.t_scan = None
        self.ahead = None
        self.imu_gap = 0.0

    def _imu(self, m):
        q = m.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = time.monotonic()
        if self.t_imu is not None:
            self.imu_gap = max(self.imu_gap, now - self.t_imu)
        self.t_imu = now

    def _scan(self, m):
        r = np.asarray(m.ranges, dtype=float)
        t = m.angle_min + m.angle_increment * np.arange(r.size)
        ok = np.isfinite(r) & (r > max(m.range_min, 0.05)) & (r < m.range_max) & (np.abs(wrap_arr(t)) < math.radians(25))
        self.ahead = float(r[ok].min()) if ok.any() else float('inf')
        self.t_scan = time.monotonic()

    def stop(self):
        try:
            self.pub.publish(Twist())
        except Exception:
            pass


def wrap_arr(t):
    return np.arctan2(np.sin(t), np.cos(t))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--confirm', action='store_true')
    p.add_argument('--distance', type=float, default=15.0)
    p.add_argument('--v', type=float, default=0.3)
    p.add_argument('--gain', type=float, default=1.03, help='speed gain: real speed = v * gain (motor_gain)')
    p.add_argument('--kp', type=float, default=2.0)
    p.add_argument('--w-max', type=float, default=0.5)
    p.add_argument('--abort-deg', type=float, default=20.0)
    p.add_argument('--stop-m', type=float, default=0.6)
    p.add_argument('--allow-fast', action='store_true', help='owner OK 2026-12-18: raise the speed cap from 0.3 to 0.6 m/s (the planner maximum)')
    p.add_argument('--no-scan-stop', action='store_true')
    p.add_argument('--open-loop', action='store_true', help='no heading hold and no IMU-silent abort (w = 0); distance <= 6 m; the IMU error is still printed if it publishes')
    a = p.parse_args()
    if not a.confirm:
        sys.exit('Refusing to move the rover: add --confirm.')
    v_cap = 0.6 if a.allow_fast else MAX_V
    if not (0 < a.v <= v_cap) or not (0 < a.distance <= MAX_DIST) or a.gain <= 0.3 or not (0 < a.w_max <= 0.5):
        sys.exit('limits: 0 < v <= %.2f (--allow-fast: 0.6), 0 < distance <= %.0f, gain > 0.3, 0 < w-max <= 0.5' % (v_cap, MAX_DIST))
    if a.open_loop and a.distance > 6.0:
        sys.exit('--open-loop is limited to 6 m')
    t_run = a.distance / (a.v * a.gain)
    if t_run > MAX_T:
        sys.exit('planned time %.0f s is over the %.0f s limit' % (t_run, MAX_T))
    rclpy.init()
    n = Run()
    reason, el, herr = 'error', 0.0, 0.0
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 5.0 and (n.yaw is None or (n.t_scan is None and not a.no_scan_stop)):
            rclpy.spin_once(n, timeout_sec=0.1)
        if n.yaw is None:
            sys.exit('no /imu/data within 5 s')
        if n.t_scan is None and not a.no_scan_stop:
            sys.exit('no /scan within 5 s (start the LiDAR, or use --no-scan-stop)')
        print('Plan: %.1f m at %.2f m/s x gain %.2f = %.1f s. Clear lane of %.0f m? Person at the E-stop?' % (a.distance, a.v, a.gain, t_run, a.distance + 1))
        input('Enter to start (Ctrl-C aborts)... ')
        t_f = time.monotonic()
        while time.monotonic() - t_f < 0.5:      # refresh /imu/data and /scan after the wait for Enter
            rclpy.spin_once(n, timeout_sec=0.05)
        yaw0 = n.yaw
        n.imu_gap = 0.0                          # count only the gap while the motors run
        cmd = Twist()
        t0 = time.monotonic()
        reason = 'time up'
        while True:
            now = time.monotonic()
            el = now - t0
            herr = wrap(n.yaw - yaw0)
            if el >= t_run:
                break
            if not a.open_loop and abs(herr) > math.radians(a.abort_deg):
                reason = 'ABORT heading error %.1f deg' % math.degrees(herr)
                break
            if not a.open_loop and now - n.t_imu > 1.0:
                reason = 'ABORT /imu/data silent'
                break
            if not a.no_scan_stop:
                if n.t_scan is None or now - n.t_scan > 1.5:
                    reason = 'ABORT /scan silent'
                    break
                if n.ahead is not None and n.ahead < a.stop_m:
                    reason = 'STOP obstacle %.2f m ahead' % n.ahead
                    break
            cmd.linear.x = a.v
            cmd.angular.z = 0.0 if a.open_loop else max(-a.w_max, min(a.w_max, -a.kp * herr))
            n.pub.publish(cmd)
            rclpy.spin_once(n, timeout_sec=1.0 / RATE)
            for _ in range(60):          # drain the queued IMU / scan messages
                rclpy.spin_once(n, timeout_sec=0.0)
    except (KeyboardInterrupt, EOFError):
        reason = 'Ctrl-C'
    finally:
        for _ in range(10):
            n.stop()
            rclpy.spin_once(n, timeout_sec=0.05)
    print('Stopped (%s) after %.1f s, IMU heading error %+.2f deg, longest IMU gap %.2f s.' % (reason, el, math.degrees(herr), n.imu_gap))
    try:
        d = float(input('Tape distance moved in m: '))
        y = float(input('Sideways offset in m (+ = left of the start line): '))
    except (ValueError, EOFError, KeyboardInterrupt):
        d = y = float('nan')
    plan = a.v * a.gain * min(el, t_run)
    print('RESULT C-long: stop "%s", %.1f s of %.1f s, v_cmd %.2f, tape %.2f m vs plan %.2f m (%+.1f %%), speed gain %.3f, sideways %+.2f m, IMU heading error %+.2f deg; %s'
          % (reason, el, t_run, a.v, d, plan, 100 * (d - plan) / plan if plan else float('nan'), d / (a.v * el) if el else float('nan'), y,
             math.degrees(herr), 'PASS' if abs(d - plan) <= 0.05 * plan and abs(y) < 0.30 else 'FAIL or incomplete'))
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
