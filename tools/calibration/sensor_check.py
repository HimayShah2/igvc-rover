#!/usr/bin/env python3
"""Read-only sensor calibration checks (A3-A8). Sends NOTHING, never moves the rover, never opens the Mega serial port (ROS topics only).

Run on the Pi: source ~/igvc-rover/tools/real/rover_env.sh ; cd ~/igvc-rover ; bridge / sensors running in another terminal.
One sub-command per item; each prints ONE line starting with `RESULT` that you paste back.

  A3 IMU level (roll/pitch mean over 5 s, rover on flat floor, still)
     python3 tools/calibration/sensor_check.py imu-level
     PASS: |roll| and |pitch| mean < 0.5 deg. Else the value is the mount offset for rover_params (mount_pitch, rad).
  A4 LiDAR rate (alone, then under load: run it again while the full stack runs)
     python3 tools/calibration/sensor_check.py lidar-rate --duration 20
     PASS: mean 9.5-10.5 Hz and longest gap < 0.5 s. Also write down the CPU % of `top` for the second run.
  A5 LiDAR mount yaw (rover square to a long wall, front at 1.0 m, corners equal within 0.5 cm)
     python3 tools/calibration/sensor_check.py lidar-yaw
     PASS: |wall angle| <= 1 deg (0 = LiDAR square to the body). Else the value is the LiDAR yaw offset.
  A6 LiDAR range scale (tape the TRUE distance from the LiDAR housing FRONT to a flat wall/board straight ahead)
     python3 tools/calibration/sensor_check.py lidar-range --true 1.00
     python3 tools/calibration/sensor_check.py lidar-range --true 3.00
     Median of /scan within +-3 deg of straight ahead for 3 s. PASS: |error| < 1 cm at 1 m and < 2 cm at 3 m.
     Give both RESULT lines; with two distances the script cannot fit, so run: ... lidar-range --fit 1.00:<meas1> 3.00:<meas3>
     (fit = measured = scale * true + offset, no scan needed).
  A7 Ultrasonics (read only: lists /ultrasonic/{fl,fr,rl,rr,rear}, prints each live range; hold a hand at 30 cm in front of one sensor)
     python3 tools/calibration/sensor_check.py ultrasonic --duration 15
     PASS: all five publish; the sensor with the hand reads 0.30 m +-0.03 m. One line per sensor: rate, min/median/max, fraction at max range.
  A8 Battery divider (/battery_voltage; measure the pack with a multimeter at the same time)
     python3 tools/calibration/sensor_check.py battery --meter 13.10
     New ratio = old ratio * meter / reported. Old ratio = firmware BATTERY_DIVIDER_RATIO (4.079 in config.h; --ratio to override).
     PASS: reported within 0.1 V of the meter. Else the new ratio goes in config.h (Mega firmware, flashed by the owner).

Exit code: 0 = ran, 2 = a needed topic gave no data.
"""
import argparse
import math
import statistics as st
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import Float32

US_NAMES = ['fl', 'fr', 'rl', 'rr', 'rear']


def collect(node, topics, duration, wait=5.0):
    """topics: {key: (type, name)}. Returns {key: [(t, msg)]}; waits up to `wait` s for the first message, then `duration` s."""
    data = {k: [] for k in topics}
    for k, (typ, name) in topics.items():
        node.create_subscription(typ, name, lambda m, k=k: data[k].append((time.monotonic(), m)), qos_profile_sensor_data)
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait and not any(data.values()):
        rclpy.spin_once(node, timeout_sec=0.1)
    t1 = time.monotonic()
    while time.monotonic() - t1 < duration:
        rclpy.spin_once(node, timeout_sec=0.05)
    return data


def rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    return roll, pitch


def scan_xy(m, max_deg=180.0):
    r = np.asarray(m.ranges, dtype=float)
    t = m.angle_min + m.angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (r > max(m.range_min, 0.05)) & (r < m.range_max) & (np.abs(t) < math.radians(max_deg))
    return r[ok], t[ok]


def fail(msg):
    print('RESULT FAIL: ' + msg)
    sys.exit(2)


def cmd_imu_level(node, a):
    d = collect(node, {'imu': (Imu, a.imu_topic)}, a.duration)['imu']
    if not d:
        fail('no %s' % a.imu_topic)
    rp = np.array([rpy(m.orientation) for _, m in d])
    r, p = np.degrees(rp[:, 0].mean()), np.degrees(rp[:, 1].mean())
    ok = abs(r) < 0.5 and abs(p) < 0.5
    print('RESULT A3 imu-level: roll %+.2f deg pitch %+.2f deg (mean of %d samples, sd %.2f/%.2f deg); mount_pitch if used = %+.4f rad; %s'
          % (r, p, len(d), np.degrees(rp[:, 0].std()), np.degrees(rp[:, 1].std()), math.radians(p), 'PASS' if ok else 'FAIL (>0.5 deg)'))


def cmd_lidar_rate(node, a):
    d = collect(node, {'scan': (LaserScan, a.scan_topic)}, a.duration)['scan']
    if len(d) < 3:
        fail('no %s (got %d)' % (a.scan_topic, len(d)))
    ts = np.array([t for t, _ in d])
    gaps = np.diff(ts)
    rate = (len(d) - 1) / (ts[-1] - ts[0])
    n_pts = st.median(len(m.ranges) for _, m in d)
    ok = 9.5 <= rate <= 10.5 and gaps.max() < 0.5
    print('RESULT A4 lidar-rate: mean %.2f Hz over %.0f s, longest gap %.2f s, shortest %.3f s, %d scans, %d points/scan; %s'
          % (rate, ts[-1] - ts[0], gaps.max(), gaps.min(), len(d), n_pts, 'PASS' if ok else 'FAIL'))


def cmd_lidar_yaw(node, a):
    d = collect(node, {'scan': (LaserScan, a.scan_topic)}, 3.0)['scan']
    if len(d) < 5:
        fail('no %s (got %d)' % (a.scan_topic, len(d)))
    ang = []
    for _, m in d:
        r, t = scan_xy(m)
        k = (np.abs(t) < math.radians(a.window_deg)) & (r > 0.2) & (r < 3.0)
        if k.sum() < 20:
            continue
        x, y = r[k] * np.cos(t[k]), r[k] * np.sin(t[k])
        slope = np.polyfit(y, x, 1)[0]
        ang.append(math.degrees(math.atan(slope)))
    if not ang:
        fail('no wall points within +-%.0f deg and 0.2-3 m' % a.window_deg)
    mean = float(np.mean(ang))
    # wall x = c + slope*y, slope > 0 : wall farther on the left. Scan frame is the LiDAR frame as published.
    print('RESULT A5 lidar-yaw: wall angle %+.2f deg (sd %.2f, %d scans, window +-%.0f deg); mount yaw offset (sign to be confirmed by the session) %+.2f deg = %+.4f rad; %s'
          % (mean, float(np.std(ang)), len(ang), a.window_deg, -mean, -math.radians(mean), 'PASS' if abs(mean) <= 1.0 else 'FAIL (>1 deg)'))


def cmd_lidar_range(node, a):
    if a.fit:
        pts = [tuple(float(x) for x in s.split(':')) for s in a.fit]
        tr = np.array([p[0] for p in pts])
        ms = np.array([p[1] for p in pts])
        scale, off = np.polyfit(tr, ms, 1) if len(pts) > 1 else (ms[0] / tr[0], 0.0)
        print('RESULT A6 lidar-range fit: measured = %.4f * true %+.4f m (from %d points); correction: true = (measured %+.4f) / %.4f; scale error %+.2f %%'
              % (scale, off, len(pts), -off, scale, 100 * (scale - 1)))
        return
    if a.true is None:
        fail('give --true <metres> (or --fit)')
    d = collect(node, {'scan': (LaserScan, a.scan_topic)}, a.duration)['scan']
    if not d:
        fail('no %s' % a.scan_topic)
    vals = []
    for _, m in d:
        r, t = scan_xy(m)
        k = np.abs(t) < math.radians(a.window_deg)
        vals.extend(r[k].tolist())
    if not vals:
        fail('no valid returns within +-%.0f deg straight ahead' % a.window_deg)
    med = float(np.median(vals))
    err = med - a.true
    tol = 0.01 if a.true <= 1.5 else 0.02
    print('RESULT A6 lidar-range: true %.3f m, median %.3f m (%d returns, %d scans, sd %.3f), error %+.3f m = %+.2f %%; offset to the housing front NOT removed; %s'
          % (a.true, med, len(vals), len(d), float(np.std(vals)), err, 100 * err / a.true, 'PASS' if abs(err) < tol else 'FAIL (tol %.0f cm)' % (tol * 100)))


def cmd_ultrasonic(node, a):
    topics = {n: (Range, '/ultrasonic/%s' % n) for n in US_NAMES}
    d = collect(node, topics, a.duration, wait=3.0)
    live = []
    print('topics seen: %s' % ', '.join('%s=%s' % (n, 'yes' if d[n] else 'NO') for n in US_NAMES))
    for n in US_NAMES:
        s = d[n]
        if not s:
            print('RESULT A7 %-4s: NO MESSAGES on /ultrasonic/%s' % (n, n))
            continue
        live.append(n)
        r = np.array([m.range for _, m in s], dtype=float)
        m0 = s[0][1]
        ts = np.array([t for t, _ in s])
        hz = (len(s) - 1) / (ts[-1] - ts[0]) if len(s) > 1 and ts[-1] > ts[0] else 0.0
        fin = r[np.isfinite(r)]
        far = float(np.mean(~np.isfinite(r) | (r >= m0.max_range - 1e-3)))
        print('RESULT A7 %-4s: %.1f Hz, frame %s, min/median/max %.3f/%.3f/%.3f m, at max range or inf %.0f %%, fov %.1f deg, limits %.2f-%.2f m'
              % (n, hz, m0.header.frame_id, fin.min() if fin.size else float('nan'), float(np.median(fin)) if fin.size else float('nan'),
                 fin.max() if fin.size else float('nan'), 100 * far, math.degrees(m0.field_of_view), m0.min_range, m0.max_range))
    if len(live) < len(US_NAMES):
        sys.exit(2)


def cmd_battery(node, a):
    d = collect(node, {'b': (Float32, a.topic)}, a.duration)['b']
    if not d:
        fail('no %s' % a.topic)
    v = np.array([m.data for _, m in d], dtype=float)
    rep = float(np.median(v))
    line = 'RESULT A8 battery: reported median %.3f V (min %.3f max %.3f, %d samples), old ratio %.4f' % (rep, v.min(), v.max(), len(v), a.ratio)
    if a.meter:
        new = a.ratio * a.meter / rep
        line += '; meter %.3f V, difference %+.3f V, NEW RATIO %.4f; %s' % (a.meter, rep - a.meter, new, 'PASS' if abs(rep - a.meter) < 0.1 else 'FAIL (>0.1 V)')
    else:
        line += '; no --meter given, no correction'
    print(line)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='cmd', required=True)
    for name, dur in (('imu-level', 5.0), ('lidar-rate', 20.0), ('lidar-yaw', 3.0), ('lidar-range', 3.0), ('ultrasonic', 15.0), ('battery', 5.0)):
        s = sub.add_parser(name)
        s.add_argument('--duration', type=float, default=dur)
        s.add_argument('--scan-topic', default='/scan')
        if name == 'imu-level':
            s.add_argument('--imu-topic', default='/imu/data')
        if name == 'lidar-yaw':
            s.add_argument('--window-deg', type=float, default=25.0, help='use scan points within +- this angle of straight ahead')
        if name == 'lidar-range':
            s.add_argument('--true', type=float, default=None, help='taped true distance from the LiDAR housing front, m')
            s.add_argument('--window-deg', type=float, default=3.0)
            s.add_argument('--fit', nargs='+', metavar='TRUE:MEASURED', help='fit scale/offset from earlier readings, no scan')
        if name == 'battery':
            s.add_argument('--meter', type=float, default=0.0, help='multimeter volts at the pack/divider input')
            s.add_argument('--ratio', type=float, default=4.079, help='divider ratio now in the firmware (BATTERY_DIVIDER_RATIO)')
            s.add_argument('--topic', default='/battery_voltage')
    a = p.parse_args()
    rclpy.init()
    node = rclpy.create_node('sensor_check')
    try:
        {'imu-level': cmd_imu_level, 'lidar-rate': cmd_lidar_rate, 'lidar-yaw': cmd_lidar_yaw, 'lidar-range': cmd_lidar_range,
         'ultrasonic': cmd_ultrasonic, 'battery': cmd_battery}[a.cmd](node, a)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
