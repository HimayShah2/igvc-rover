#!/usr/bin/env python3
"""Motor calibration for the real rover (no wheel encoders): ROS 2 rclpy script.

Run on the Pi with the bridge, IMU and battery topics live and the rover on the floor, wheels free to move.
The rover MOVES: it only does so with --confirm. Ctrl-C or any exit publishes a zero Twist.

  python3 tools/calibration/motor_calibration.py --help
  python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 4
  python3 tools/calibration/motor_calibration.py --confirm step --speed 0.2
  python3 tools/calibration/motor_calibration.py --confirm spin --w 0.8 --duration 4

Tests (each prints a table):
  straight  timed straight runs; you measure the distance with a tape (input prompt), so speed = distance / duration
            and gain k = speed / commanded speed (motor_gain of pose_estimator_node). Also prints mean battery voltage
            and the mean |yaw rate| from /imu/data (should be near 0).
  step      a step of angular velocity w_cmd (in place): time for the IMU yaw rate to reach 63 % of its final value
            = motor lag (motor_tau).
  spin      in-place spin at commanded w: yaw gain = mean measured yaw rate (settled part) / w_cmd.
Limits: speed <= 0.3 m/s, |w| <= 1.5 rad/s, run time <= 5 s (values above are rejected).
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

MAX_V = 0.3
MAX_W = 1.5
MAX_T = 5.0
RATE = 20.0     # Hz, command rate (the Mega watchdog needs a packet within 500 ms)


class MotorCalibration(Node):
    def __init__(self):
        super().__init__('motor_calibration')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, '/battery_voltage', self.batt_cb, 10)
        self.imu = []       # (t, yaw rate)
        self.batt = []      # (t, V)

    def imu_cb(self, m):
        self.imu.append((time.monotonic(), m.angular_velocity.z))

    def batt_cb(self, m):
        self.batt.append((time.monotonic(), float(m.data)))

    def stop(self):
        try:
            self.pub.publish(Twist())
        except Exception:
            pass

    def wait_topics(self, timeout=5.0):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end and not (self.imu and self.batt):
            rclpy.spin_once(self, timeout_sec=0.1)
        if not self.imu:
            raise RuntimeError('no /imu/data received in %.0f s' % timeout)
        if not self.batt:
            self.get_logger().warn('no /battery_voltage received: voltage column will be nan')

    def run(self, v, w, duration):
        """Publish (v, w) for `duration` s, then zero. Returns (t_start, t_end) on the monotonic clock."""
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        t0 = time.monotonic()
        try:
            while True:
                now = time.monotonic()
                if now - t0 >= duration:
                    break
                self.pub.publish(cmd)
                rclpy.spin_once(self, timeout_sec=1.0 / RATE)
        finally:
            self.stop()
        t1 = time.monotonic()
        self.settle(1.0)
        return t0, t1

    def settle(self, secs):
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end:
            self.stop()
            rclpy.spin_once(self, timeout_sec=0.05)

    def window(self, data, t0, t1):
        return [x for (t, x) in data if t0 <= t <= t1]


def mean(xs):
    return sum(xs) / len(xs) if xs else float('nan')


def test_straight(node, args):
    rows = []
    for v in args.speeds:
        print('\nStraight run at %.2f m/s for %.1f s. Clear the path. Mark the start point.' % (v, args.duration))
        input('Press Enter to start (Ctrl-C aborts)... ')
        t0, t1 = node.run(v, 0.0, args.duration)
        dist = float(input('Measured distance travelled in m (tape): '))
        speed = dist / args.duration
        rows.append((v, dist, speed, speed / v, mean(node.window(node.batt, t0, t1)),
                     mean([abs(x) for x in node.window(node.imu, t0, t1)])))
    print('\n v_cmd[m/s]  dist[m]  v_meas[m/s]  gain k   V_batt[V]  mean|yaw rate|[rad/s]')
    for r in rows:
        print(' %9.2f  %7.3f  %11.3f  %6.3f  %9.2f  %8.4f' % r)
    gains = [r[3] for r in rows if not math.isnan(r[3])]
    print('Mean gain k = %.3f  -> pose_estimator_node motor_gain (at the V_batt above; nominal_voltage 12 V)' % mean(gains))


def first_crossing(series, t0, level):
    """Time after t0 at which |series| first reaches `level`, linearly interpolated; None if never."""
    prev = None
    for t, x in series:
        if t < t0:
            continue
        if abs(x) >= level:
            if prev is None or abs(prev[1]) >= level:
                return t - t0
            f = (level - abs(prev[1])) / (abs(x) - abs(prev[1]))
            return prev[0] + f * (t - prev[0]) - t0
        prev = (t, x)
    return None


def test_step(node, args):
    print('\nStep response: in-place yaw step of %.2f rad/s for %.1f s. Clear 1 m around the rover.' % (args.w, args.duration))
    input('Press Enter to start (Ctrl-C aborts)... ')
    t0, t1 = node.run(0.0, args.w, args.duration)
    seg = [(t, x) for (t, x) in node.imu if t0 - 0.2 <= t <= t1]
    tail = [x for (t, x) in seg if t >= t0 + 0.6 * (t1 - t0)]
    final = mean(tail)
    if not seg or math.isnan(final) or abs(final) < 0.05:
        print('No usable yaw-rate response (final = %s rad/s). Check the drive and /imu/data.' % final)
        return
    t63 = first_crossing(seg, t0, 0.632 * abs(final))
    print('\n w_cmd[rad/s]  final yaw rate[rad/s]  time to 63 %%[s]')
    print(' %11.2f  %21.3f  %s' % (args.w, final, 'n/a' if t63 is None else '%.3f' % t63))
    if t63 is not None:
        print('Motor lag estimate motor_tau = %.3f s (includes IMU and serial latency; repeat 3 times and average)' % t63)


def test_spin(node, args):
    print('\nSpin: in place at %.2f rad/s for %.1f s. Clear 1 m around the rover.' % (args.w, args.duration))
    input('Press Enter to start (Ctrl-C aborts)... ')
    t0, t1 = node.run(0.0, args.w, args.duration)
    ts = t0 + 0.5      # skip the spin-up
    rate = mean(node.window(node.imu, ts, t1))
    print('\n w_cmd[rad/s]  mean yaw rate[rad/s]  yaw gain')
    print(' %11.2f  %20.3f  %8.3f' % (args.w, rate, rate / args.w))
    print('Yaw gain = measured / commanded (1.0 = ideal; skid-steer scrub usually gives < 1).')


def parse_args(argv):
    p = argparse.ArgumentParser(description='Motor calibration (needs --confirm to move the rover). See the file docstring.')
    p.add_argument('--confirm', action='store_true', help='required: allow the rover to move')
    sub = p.add_subparsers(dest='test', required=True)
    s = sub.add_parser('straight', help='timed straight runs, operator measures the distance')
    s.add_argument('--speeds', type=float, nargs='+', default=[0.1, 0.2, 0.3])
    s.add_argument('--duration', type=float, default=4.0)
    s = sub.add_parser('step', help='yaw-rate step response: motor lag')
    s.add_argument('--w', type=float, default=0.8)
    s.add_argument('--duration', type=float, default=3.0)
    s = sub.add_parser('spin', help='in-place spin: yaw gain')
    s.add_argument('--w', type=float, default=0.8)
    s.add_argument('--duration', type=float, default=4.0)
    return p.parse_args(argv)


def check_limits(args):
    if args.duration <= 0.0 or args.duration > MAX_T:
        sys.exit('duration must be in (0, %.1f] s' % MAX_T)
    if args.test == 'straight':
        if any(v <= 0.0 or v > MAX_V for v in args.speeds):
            sys.exit('speeds must be in (0, %.2f] m/s' % MAX_V)
    elif args.w == 0.0 or abs(args.w) > MAX_W:
        sys.exit('|w| must be in (0, %.1f] rad/s' % MAX_W)


def main(args=None):
    opts = parse_args(sys.argv[1:] if args is None else args)
    check_limits(opts)
    if not opts.confirm:
        sys.exit('Refusing to move the rover: add --confirm.')
    rclpy.init()
    node = MotorCalibration()
    try:
        node.wait_topics()
        {'straight': test_straight, 'step': test_step, 'spin': test_spin}[opts.test](node, opts)
    except (KeyboardInterrupt, EOFError):
        pass
    except RuntimeError as e:
        node.get_logger().error(str(e))
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
