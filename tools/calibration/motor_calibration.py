#!/usr/bin/env python3
"""Motor calibration for the real rover (no wheel encoders): ROS 2 rclpy script.

Run on the Pi with the bridge, IMU and battery topics live and the rover on the floor, wheels free to move.
The rover MOVES: it only does so with --confirm. Ctrl-C or any exit publishes a zero Twist.

  python3 tools/calibration/motor_calibration.py --help
  python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 4
  python3 tools/calibration/motor_calibration.py --confirm step --w 0.8
  python3 tools/calibration/motor_calibration.py --confirm spin --w 0.8 --duration 4

Tests (each prints a table):
  straight  timed straight runs; you measure the distance with a tape (input prompt), so speed = distance / duration
            and gain k = speed / commanded speed (motor_gain of pose_estimator_node). Also prints mean battery voltage
            and the mean |yaw rate| from /imu/data (should be near 0).
  step      a step of angular velocity w_cmd (in place): time for the IMU yaw rate to reach 63 % of its final value
            = motor lag (motor_tau).
  spin      in-place spin at commanded w: yaw gain = mean measured yaw rate (settled part) / w_cmd.
  drift     straight run at --v, first test to run. With --hold (default) the IMU yaw holds the start heading
            (w = -kp * heading error, |w| <= --w-max); with --no-hold it drives open loop (w = 0) to show the raw pull.
            Logs /imu/data yaw and /vo_speed (MTF-02P flow, needs enable_flow_vo:=true on the bridge) and prints:
            heading drift, the steering the hold needed (= left/right motor imbalance, as a percent of v),
            flow distance forward and sideways in the start frame, flow speed gain, and (optional) your tape
            distance and sideways offset to check the flow scale. A CSV of every sample goes to --log.
            It stops at once when the heading error passes --abort-deg (wrong IMU sign or a stuck wheel).
              python3 tools/calibration/motor_calibration.py --confirm drift --no-hold --v 0.2 --duration 5
              python3 tools/calibration/motor_calibration.py --confirm drift --v 0.2 --duration 8
Limits: speed <= 0.3 m/s, |w| <= 1.5 rad/s, run time <= 5 s (drift: <= 10 s) (values above are rejected).
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, Vector3Stamped
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32

MAX_V = 0.3
MAX_W = 1.5
MAX_T = 5.0
MAX_T_DRIFT = 10.0
RATE = 20.0     # Hz, command rate (the Mega watchdog needs a packet within 500 ms)


class MotorCalibration(Node):
    def __init__(self):
        super().__init__('motor_calibration')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(Float32, '/battery_voltage', self.batt_cb, 10)
        self.create_subscription(Vector3Stamped, '/vo_speed', self.flow_cb, qos_profile_sensor_data)
        self.imu = []       # (t, yaw rate)
        self.yaw = []       # (t, yaw from the IMU quaternion, rad)
        self.batt = []      # (t, V)
        self.flow = []      # (t, vx forward, vy left, quality)

    def imu_cb(self, m):
        t = time.monotonic()
        self.imu.append((t, m.angular_velocity.z))
        self.yaw.append((t, quat_yaw(m.orientation)))

    def flow_cb(self, m):
        self.flow.append((time.monotonic(), m.vector.x, m.vector.y, m.vector.z))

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


def quat_yaw(q):
    """Yaw (rad) of a geometry_msgs Quaternion (REP 103, z up)."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def hold_w(err, kp, w_max):
    """Heading hold: angular velocity that turns the heading error (yaw - yaw0) back to 0."""
    return max(-w_max, min(w_max, -kp * err))


def integrate_flow(flow, yaw, t0, t1, q_min=0.2):
    """Dead-reckon the /vo_speed samples in [t0, t1] into the start frame (x along the start heading, y left).
    Each body-frame sample is rotated by the IMU heading change at its time. Returns
    (fwd, left, n_used, n_all, mean_vx, mean_vy, mean_q); samples with quality < q_min are skipped."""
    seg = [f for f in flow if t0 <= f[0] <= t1]
    ys = [(t, a) for (t, a) in yaw if t0 - 0.5 <= t <= t1]
    if not ys:
        return 0.0, 0.0, 0, len(seg), float('nan'), float('nan'), float('nan')
    yaw0 = ys[0][1]
    fx = fy = 0.0
    used = []
    prev_t = t0
    j = 0
    for (t, vx, vy, q) in seg:
        while j + 1 < len(ys) and ys[j + 1][0] <= t:
            j += 1
        if q < q_min:
            continue                    # a bad sample: the next good one covers the gap (up to 0.5 s)
        dt = t - prev_t
        prev_t = t
        if dt <= 0.0 or dt > 0.5:
            continue
        h = wrap(ys[j][1] - yaw0)
        fx += (vx * math.cos(h) - vy * math.sin(h)) * dt
        fy += (vx * math.sin(h) + vy * math.cos(h)) * dt
        used.append((vx, vy, q))
    return (fx, fy, len(used), len(seg), mean([u[0] for u in used]), mean([u[1] for u in used]), mean([u[2] for u in used]))


def imbalance_pct(w_mean, v, track):
    """Left/right speed difference that a mean turn rate w_mean at forward speed v means, as a percent of v
    (+ = the right side is faster, the rover pulls left). Skid-steer: v_R - v_L = w * W."""
    return 100.0 * w_mean * track / v if v else float('nan')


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


def test_drift(node, args):
    track = args.track
    mode = 'IMU heading hold (kp %.2f, |w| <= %.2f rad/s)' % (args.kp, args.w_max) if args.hold else 'open loop (w = 0)'
    print('\nDrift run: %.2f m/s for %.1f s (about %.1f m), %s.' % (args.v, args.duration, args.v * args.duration, mode))
    print('Clear %.1f m ahead and 0.5 m each side. Mark the start point and the start heading (a tape line).'
          % (args.v * args.duration + 0.5))
    if not node.flow:
        print('NOTE: no /vo_speed yet (bridge enable_flow_vo:=true?). The run still logs the IMU.')
    input('Press Enter to start (Ctrl-C aborts)... ')
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.02)
    yaw0 = node.yaw[-1][1]
    log = []           # (t, err, w_cmd)
    cmd = Twist()
    cmd.linear.x = float(args.v)
    abort = None
    t0 = time.monotonic()
    try:
        while True:
            now = time.monotonic()
            if now - t0 >= args.duration:
                break
            t_last, y = node.yaw[-1]
            if now - t_last > 0.3:
                abort = 'IMU silent for %.2f s' % (now - t_last)
                break
            err = wrap(y - yaw0)
            if abs(err) > math.radians(args.abort_deg):
                abort = 'heading error %.1f deg > %.0f deg (wrong IMU yaw sign or a stuck side?)' % (math.degrees(err), args.abort_deg)
                break
            w = hold_w(err, args.kp, args.w_max) if args.hold else 0.0
            cmd.angular.z = float(w)
            node.pub.publish(cmd)
            log.append((now, err, w))
            rclpy.spin_once(node, timeout_sec=1.0 / RATE)
    finally:
        node.stop()
    t1 = time.monotonic()
    node.settle(1.0)
    if abort:
        print('\nSTOPPED: %s' % abort)
    if args.log:
        with open(args.log, 'w') as f:
            f.write('kind,t,a,b,c\n')
            for (t, e, w) in log:
                f.write('cmd,%.4f,%.5f,%.5f,\n' % (t - t0, e, w))
            for (t, vx, vy, q) in node.flow:
                if t0 - 0.5 <= t <= t1 + 1.0:
                    f.write('flow,%.4f,%.4f,%.4f,%.3f\n' % (t - t0, vx, vy, q))
            for (t, y) in node.yaw:
                if t0 - 0.5 <= t <= t1 + 1.0:
                    f.write('yaw,%.4f,%.5f,,\n' % (t - t0, wrap(y - yaw0)))
        print('Log: %s' % args.log)
    if not log:
        return
    settled = [r for r in log if r[0] >= t0 + 1.0] or log       # skip the spin-up
    t_run = log[-1][0] - t0
    end_err = math.degrees(log[-1][1])
    max_err = max(abs(math.degrees(r[1])) for r in log)
    print('\n--- heading (IMU) ---')
    print('run time %.2f s, final heading error %+.2f deg, largest %.2f deg' % (t_run, end_err, max_err))
    if args.hold:
        w_corr = mean([r[2] for r in settled])
        print('mean steering the hold needed: %+.4f rad/s' % w_corr)
        print('=> the drive pulls %s; left/right imbalance about %+.1f %% of v (+ = right side faster), track %.3f m'
              % ('RIGHT (hold steers left)' if w_corr > 0 else 'LEFT (hold steers right)', -imbalance_pct(w_corr, args.v, track), track))
    else:
        yr = [x for (t, x) in node.imu if t0 + 1.0 <= t <= t1] or [x for (t, x) in node.imu if t0 <= t <= t1]
        w_drift = mean(yr)
        print('mean yaw rate (open loop): %+.4f rad/s = %+.2f deg/s  (+ = turns left)' % (w_drift, math.degrees(w_drift)))
        print('=> left/right imbalance about %+.1f %% of v (+ = right side faster), track %.3f m'
              % (imbalance_pct(w_drift, args.v, track), track))
    fx, fy, n_used, n_all, vx, vy, q = integrate_flow(node.flow, node.yaw, t0, t1, args.flow_q_min)
    print('\n--- optical flow (/vo_speed) ---')
    if n_all == 0:
        print('no /vo_speed samples in the run: start the bridge with enable_flow_vo:=true (MTF-02P on the Mega).')
    else:
        print('samples used %d of %d (quality >= %.2f), mean quality %.2f' % (n_used, n_all, args.flow_q_min, q))
        print('flow distance in the start frame: forward %.3f m, sideways %+.3f m (+ = left)' % (fx, fy))
        print('mean flow speed: forward %.3f m/s (cmd %.2f -> speed gain %.3f), sideways %+.3f m/s'
              % (vx, args.v, vx / args.v if args.v else float('nan'), vy))
    ans = input('\nTape: forward distance in m (Enter = skip): ').strip()
    if ans:
        d = float(ans)
        side = input('Tape: sideways offset of the rover centre in cm, + = left (Enter = skip): ').strip()
        print('\n--- tape check ---')
        print('tape speed %.3f m/s -> motor gain k %.3f (cmd %.2f)' % (d / t_run, d / t_run / args.v, args.v))
        if n_used:
            print('flow / tape forward = %.3f (1.000 = flow scale right; else fix flow_scale on the bridge)' % (fx / d if d else float('nan')))
        if side:
            s_m = float(side) / 100.0
            print('tape sideways %+.3f m%s' % (s_m, ('  vs flow %+.3f m' % fy) if n_used else ''))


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
    s = sub.add_parser('drift', help='straight run with IMU heading hold (or --no-hold) and flow logging: drift and imbalance')
    s.add_argument('--v', type=float, default=0.2)
    s.add_argument('--duration', type=float, default=5.0)
    s.add_argument('--hold', action=argparse.BooleanOptionalAction, default=True, help='IMU heading hold (default on)')
    s.add_argument('--kp', type=float, default=2.0, help='rad/s of steering per rad of heading error')
    s.add_argument('--w-max', type=float, default=0.5, help='largest hold steering, rad/s')
    s.add_argument('--abort-deg', type=float, default=25.0, help='stop when the heading error passes this')
    s.add_argument('--track', type=float, default=0.63, help='track width for the imbalance percent (robot_geometry.yaml)')
    s.add_argument('--flow-q-min', type=float, default=0.2, help='ignore /vo_speed samples below this quality')
    s.add_argument('--log', default='/tmp/igvc_drift_%d.csv' % int(time.time()), help='CSV of every sample (empty = none)')
    return p.parse_args(argv)


def check_limits(args):
    t_max = MAX_T_DRIFT if args.test == 'drift' else MAX_T
    if args.duration <= 0.0 or args.duration > t_max:
        sys.exit('duration must be in (0, %.1f] s' % t_max)
    if args.test == 'drift':
        if args.v <= 0.0 or args.v > MAX_V:
            sys.exit('--v must be in (0, %.2f] m/s' % MAX_V)
        if args.w_max <= 0.0 or args.w_max > MAX_W or args.kp <= 0.0:
            sys.exit('--w-max must be in (0, %.1f] rad/s and --kp > 0' % MAX_W)
    elif args.test == 'straight':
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
        {'straight': test_straight, 'step': test_step, 'spin': test_spin, 'drift': test_drift}[opts.test](node, opts)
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
