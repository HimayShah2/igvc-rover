#!/usr/bin/env python3
"""Breakaway and pivot motor tests (C1, C2, C3 extra, C4). The rover MOVES: only with --confirm, only when the owner said go for that test.

Needs the bridge up (drive_base.sh or the full launch) and /imu/data. Publishes /cmd_vel at 20 Hz for a hard time limit, then zero Twist
(also on Ctrl-C, on any error, and when the IMU heading error goes wrong). Never opens the Mega port. 2 m of clear flat floor, someone at the E-stop.

  C1 forward breakaway   python3 tools/calibration/breakaway.py --confirm fwd --speeds 0.03 0.05 0.07 0.10 --duration 3
  C2 reverse breakaway   python3 tools/calibration/breakaway.py --confirm rev --speeds 0.05 0.10 0.15 --duration 3
     Mark the front centre on the floor before each run; after each run type the tape distance moved in m (0 if it did not move).
     C1 PASS: records the lowest speed that moves >= 50 % of v*t. C2 PASS: -0.15 m/s moves >= 0.35 m in 3 s.
  C3 pivot breakaway     python3 tools/calibration/breakaway.py --confirm pivot --rates 0.25 0.35 0.45 0.6 --duration 3
     No tape needed: the IMU measures the turn. PASS: turns >= 70 % of the commanded rate (gain = measured / commanded).
     (motor_calibration.py spin does the same with longer runs; this one also reports the lowest rate that turns at all.)
  C4 four 90 deg pivots  python3 tools/calibration/breakaway.py --confirm pivots90 --w 0.5 --turns 4
     Each pivot turns right (negative yaw) until the IMU has turned 90 deg (stops at the IMU angle, timeout 12 s per turn).
     Draw a straight tape line along the rover's side at the start, and mark the front centre. After the 4 turns (360 deg) type the REAL
     remaining heading error against the tape line in deg (+ = rover nose left of the line) and the mark shift in m.
     PASS: real heading error < 3 deg after 360 deg.

Limits (hard): |v| <= 0.15 m/s, run <= 4 s; pivot |w| <= 0.8 rad/s, run <= 4 s; pivots90 w <= 0.6, <= 4 turns. A turn aborts at 130 deg.
Prints one `RESULT` line per test; paste it back. Stop with Ctrl-C in this terminal. Never pkill.
"""
import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

RATE = 20.0
MAX_V, MAX_T, MAX_W_PIVOT, MAX_W_90, MAX_TURNS = 0.15, 4.0, 0.8, 0.6, 4


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Rig(Node):
    def __init__(self):
        super().__init__('breakaway')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Imu, '/imu/data', self._imu, qos_profile_sensor_data)
        self.yaw = None
        self.wz = 0.0
        self.log = []

    def _imu(self, m):
        q = m.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.wz = m.angular_velocity.z
        self.log.append((time.monotonic(), self.yaw, self.wz))

    def stop(self):
        try:
            self.pub.publish(Twist())
        except Exception:
            pass

    def wait_imu(self):
        t = time.monotonic()
        while self.yaw is None and time.monotonic() - t < 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.yaw is None:
            raise RuntimeError('no /imu/data within 5 s')

    def settle(self, s=1.0):
        t = time.monotonic()
        while time.monotonic() - t < s:
            self.stop()
            rclpy.spin_once(self, timeout_sec=0.05)

    def drive(self, v, w, dur, until=None):
        """Publish (v, w) for at most dur s (or until `until()` is true). Returns (elapsed s, IMU unwrapped yaw change rad, mean wz in the last half)."""
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        self.log = []
        y0 = self.yaw
        t0 = time.monotonic()
        unwrapped, prev = 0.0, y0
        try:
            while time.monotonic() - t0 < dur:
                self.pub.publish(cmd)
                rclpy.spin_once(self, timeout_sec=1.0 / RATE)
                unwrapped += wrap(self.yaw - prev)
                prev = self.yaw
                self.cur = unwrapped
                if until and until(unwrapped):
                    break
        finally:
            self.stop()
        el = time.monotonic() - t0
        self.settle(1.0)
        unwrapped += wrap(self.yaw - prev)      # coasting
        tail = [x[2] for x in self.log if x[0] >= t0 + el / 2 and x[0] <= t0 + el]
        return el, unwrapped, (sum(tail) / len(tail) if tail else float('nan'))


def ask(prompt):
    return float(input(prompt).strip())


def linear(rig, a, sign):
    rows = []
    name = 'C1 forward' if sign > 0 else 'C2 reverse'
    for v in a.speeds:
        print('\n%s: %+.2f m/s for %.1f s. Clear 1 m %s. Mark the front centre.' % (name, sign * v, a.duration, 'ahead' if sign > 0 else 'behind'))
        input('Enter to start (Ctrl-C aborts)... ')
        el, dyaw, _ = rig.drive(sign * v, 0.0, a.duration)
        d = ask('Tape distance moved in m (0 if it did not move): ')
        rows.append((v, d, d / el if el else 0.0, math.degrees(dyaw)))
    print('\n v_cmd   dist[m]  v_meas  gain   yaw_change[deg]')
    for v, d, vm, y in rows:
        print(' %5.2f  %7.3f  %6.3f  %5.2f  %+7.2f' % (v, d, vm, vm / v, y))
    moved = [r[0] for r in rows if r[1] >= 0.5 * r[0] * a.duration]
    lowest = min(moved) if moved else None
    ok = ''
    if sign < 0:
        r15 = [r for r in rows if abs(r[0] - 0.15) < 1e-6]
        if r15:
            ok = '; %s (0.15 m/s needs >= %.2f m in %.0f s)' % ('PASS' if r15[0][1] >= 0.35 else 'FAIL', 0.35, a.duration) if a.duration == 3.0 else ''
    print('RESULT %s: lowest speed that moves >= 50%% of v*t = %s m/s; distances %s for speeds %s over %.1f s%s'
          % (name, lowest, [r[1] for r in rows], [r[0] for r in rows], a.duration, ok))


def pivot(rig, a):
    rows = []
    for w in a.rates:
        print('\nC3 pivot at %.2f rad/s (left) for %.1f s. Rover turns on the spot.' % (w, a.duration))
        input('Enter to start (Ctrl-C aborts)... ')
        el, dyaw, wz = rig.drive(0.0, w, a.duration)
        mean_rate = math.degrees(dyaw) / el / (180 / math.pi) if el else 0.0       # rad/s over the whole run (includes spin-up)
        gain = wz / w
        rows.append((w, math.degrees(dyaw), mean_rate, wz, gain))
    print('\n w_cmd  turned[deg]  mean rate[rad/s]  settled rate[rad/s]  gain')
    for r in rows:
        print(' %5.2f  %9.1f  %14.3f  %17.3f  %5.2f' % r)
    ok = [r[0] for r in rows if r[4] >= 0.7]
    print('RESULT C3 pivot: gains %s at w %s; lowest w with gain >= 0.7 = %s -> heading_min_w; turned deg %s'
          % ([round(r[4], 2) for r in rows], [r[0] for r in rows], min(ok) if ok else None, [round(r[1], 1) for r in rows]))


def pivots90(rig, a):
    print('\nC4: %d right pivots of 90 deg at %.2f rad/s (IMU stops each turn). Mark the front centre and a tape line along the side.' % (a.turns, a.w))
    input('Enter to start (Ctrl-C aborts)... ')
    imu_total, per = 0.0, []
    for i in range(a.turns):
        el, dyaw, _ = rig.drive(0.0, -a.w, 12.0, until=lambda u: u <= -math.radians(90.0 - a.lead_deg))
        if abs(dyaw) > math.radians(130):
            print('ABORT: turn %d went %.0f deg' % (i + 1, math.degrees(dyaw)))
            break
        per.append(math.degrees(dyaw))
        imu_total += dyaw
        print('turn %d: IMU %+.1f deg in %.1f s' % (i + 1, math.degrees(dyaw), el))
    err = ask('REAL heading error vs the tape line in deg (+ = nose left of the line): ')
    shift = ask('Mark shift in m (front centre vs start): ')
    expect = -90.0 * len(per)
    real_total = expect + err
    print('RESULT C4 pivots90: %d turns, IMU turned %s deg (total %+.1f), real heading error %+.1f deg after %.0f deg, mark shift %.3f m; real/IMU turn ratio %.3f; %s'
          % (len(per), [round(x, 1) for x in per], math.degrees(imu_total), err, -expect, shift,
             real_total / math.degrees(imu_total) if imu_total else float('nan'), 'PASS' if abs(err) < 3.0 else 'FAIL (>3 deg)'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--confirm', action='store_true', help='required: allow the rover to move')
    sub = p.add_subparsers(dest='test', required=True)
    for n in ('fwd', 'rev'):
        s = sub.add_parser(n)
        s.add_argument('--speeds', type=float, nargs='+', default=[0.03, 0.05, 0.07, 0.10] if n == 'fwd' else [0.05, 0.10, 0.15])
        s.add_argument('--duration', type=float, default=3.0)
    s = sub.add_parser('pivot')
    s.add_argument('--rates', type=float, nargs='+', default=[0.25, 0.35, 0.45, 0.6])
    s.add_argument('--duration', type=float, default=3.0)
    s = sub.add_parser('pivots90')
    s.add_argument('--w', type=float, default=0.5)
    s.add_argument('--turns', type=int, default=4)
    s.add_argument('--lead-deg', type=float, default=3.0, help='stop this many deg before 90 to allow for coasting (the IMU total is reported anyway)')
    a = p.parse_args()
    if not a.confirm:
        sys.exit('Refusing to move the rover: add --confirm (before the test name).')
    if a.test in ('fwd', 'rev'):
        if any(v <= 0 or v > MAX_V for v in a.speeds) or not 0 < a.duration <= MAX_T:
            sys.exit('speeds must be in (0, %.2f] m/s and duration in (0, %.0f] s' % (MAX_V, MAX_T))
    elif a.test == 'pivot':
        if any(w <= 0 or w > MAX_W_PIVOT for w in a.rates) or not 0 < a.duration <= MAX_T:
            sys.exit('rates must be in (0, %.1f] rad/s and duration in (0, %.0f] s' % (MAX_W_PIVOT, MAX_T))
    elif not (0 < a.w <= MAX_W_90 and 1 <= a.turns <= MAX_TURNS):
        sys.exit('--w must be in (0, %.1f] and --turns in 1..%d' % (MAX_W_90, MAX_TURNS))
    rclpy.init()
    rig = Rig()
    try:
        rig.wait_imu()
        if a.test == 'fwd':
            linear(rig, a, +1)
        elif a.test == 'rev':
            linear(rig, a, -1)
        elif a.test == 'pivot':
            pivot(rig, a)
        else:
            pivots90(rig, a)
    except (KeyboardInterrupt, EOFError):
        pass
    except RuntimeError as e:
        print('ERROR: %s' % e)
    finally:
        rig.stop()
        rig.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
