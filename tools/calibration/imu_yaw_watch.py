#!/usr/bin/env python3
"""IMU yaw drift watch (no motion commanded). Prints the /imu/data yaw once per second and, at the end, the total change and the rate.

  python3 tools/calibration/imu_yaw_watch.py --duration 120          rover still: rest drift
  python3 tools/calibration/imu_yaw_watch.py --duration 60 --mark     press Enter to mark events (motors on, teleop pivot start/stop ...)

Run it with the IMU driver up (drive_base.sh or the full launch). It sends nothing. Exit code: 0 = ran, 2 = no /imu/data within 5 s.
"""
import argparse
import math
import select
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--duration', type=float, default=120.0)
    p.add_argument('--topic', default='/imu/data')
    p.add_argument('--mark', action='store_true', help='Enter key marks an event in the output')
    a = p.parse_args()
    rclpy.init()
    node = rclpy.create_node('imu_yaw_watch')
    st = {'yaw': None, 'n': 0}

    def cb(m):
        st['yaw'] = yaw_of(m.orientation)
        st['n'] += 1
    node.create_subscription(Imu, a.topic, cb, qos_profile_sensor_data)
    t0 = time.time()
    while st['yaw'] is None and time.time() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if st['yaw'] is None:
        print('no %s within 5 s' % a.topic)
        sys.exit(2)
    y0, prev, unwrapped, t_start, t_print = st['yaw'], st['yaw'], 0.0, time.time(), 0.0
    print('t_s  yaw_deg  change_deg')
    while time.time() - t_start < a.duration:
        rclpy.spin_once(node, timeout_sec=0.05)
        d = math.atan2(math.sin(st['yaw'] - prev), math.cos(st['yaw'] - prev))
        unwrapped += d
        prev = st['yaw']
        t = time.time() - t_start
        if a.mark and select.select([sys.stdin], [], [], 0.0)[0]:
            sys.stdin.readline()
            print('%6.1f  MARK  change %+.2f deg' % (t, math.degrees(unwrapped)))
        if t - t_print >= 1.0:
            t_print = t
            print('%6.1f  %7.2f  %+7.2f' % (t, math.degrees(st['yaw']), math.degrees(unwrapped)))
    t = time.time() - t_start
    print('RESULT: start %.2f deg, change %+.2f deg in %.0f s = %+.3f deg/min, %d samples (%.0f Hz)'
          % (math.degrees(y0), math.degrees(unwrapped), t, 60.0 * math.degrees(unwrapped) / t, st['n'], st['n'] / t))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
