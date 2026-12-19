#!/usr/bin/env python3
"""Drive straight an exact distance and stop (owner 2026-12-19: "300 cm it has to go and stop").

Distance = integral of /vo_speed x (calibrated MTF-02P flow, -0.4 % on the tape check); quality-0 samples are
bridged with the last good speed. Heading = IMU yaw held at the start value (P control on /cmd_vel angular z).
Speed ramps down over the last `slow_m` and the command goes to 0 at target - `coast_m` (the rover rolls a little
after the stop command; measure it and set --coast).
Needs the drive base running (bridge with flow on + IMU): FLOW=1 bash tools/real/drive_base.sh
Usage: python3 drive_distance.py 3.0 [--v 0.25] [--coast 0.03]
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist, Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('distance', type=float)
    ap.add_argument('--v', type=float, default=0.25)
    ap.add_argument('--v_min', type=float, default=0.08)
    ap.add_argument('--slow', type=float, default=0.40)
    ap.add_argument('--coast', type=float, default=0.03)
    ap.add_argument('--k_yaw', type=float, default=1.5)
    ap.add_argument('--timeout', type=float, default=60.0)
    a = ap.parse_args()

    rclpy.init()
    n = Node('drive_distance')
    st = {'d': 0.0, 'v': 0.0, 't': None, 'yaw': None, 'yaw0': None, 'flow_n': 0}

    def flow_cb(m):
        t = time.monotonic()
        if m.vector.z > 0.0:
            st['v'] = m.vector.x
        if st['t'] is not None:
            st['d'] += st['v'] * (t - st['t'])
        st['t'] = t
        st['flow_n'] += 1

    def imu_cb(m):
        st['yaw'] = yaw_of(m.orientation)

    n.create_subscription(Vector3Stamped, '/vo_speed', flow_cb, qos_profile_sensor_data)
    n.create_subscription(Imu, '/imu/data', imu_cb, qos_profile_sensor_data)
    pub = n.create_publisher(Twist, '/cmd_vel', 10)

    t_wait = time.monotonic()
    while (st['yaw'] is None or st['flow_n'] < 5) and time.monotonic() - t_wait < 10.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    if st['yaw'] is None or st['flow_n'] < 5:
        print('NO IMU or NO FLOW data: not driving (imu=%s flow msgs=%d)' % (st['yaw'] is not None, st['flow_n']))
        return 1
    st['yaw0'] = st['yaw']
    st['d'] = 0.0
    st['t'] = None
    stop_at = a.distance - a.coast
    print('driving %.2f m (stop command at %.2f m), heading hold %.1f deg' % (a.distance, stop_at, math.degrees(st['yaw0'])))
    t0 = time.monotonic()
    last_print = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(n, timeout_sec=0.02)
            rem = stop_at - st['d']
            if rem <= 0.0 or time.monotonic() - t0 > a.timeout:
                break
            v = a.v if rem > a.slow else max(a.v_min, a.v * rem / a.slow)
            err = math.atan2(math.sin(st['yaw0'] - st['yaw']), math.cos(st['yaw0'] - st['yaw']))
            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = max(-0.5, min(0.5, a.k_yaw * err))
            pub.publish(cmd)
            if time.monotonic() - last_print > 1.0:
                last_print = time.monotonic()
                print('  d %.2f m  v_flow %.2f  heading err %+.1f deg' % (st['d'], st['v'], math.degrees(err)))
    finally:
        for _ in range(30):
            pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=0.03)
        t_end = time.monotonic()
        while time.monotonic() - t_end < 1.5:                      # count the roll after the stop command
            rclpy.spin_once(n, timeout_sec=0.02)
            pub.publish(Twist())
        print('STOPPED: flow distance %.3f m (target %.2f m), heading err %+.1f deg'
              % (st['d'], a.distance, math.degrees(math.atan2(math.sin(st['yaw0'] - st['yaw']), math.cos(st['yaw0'] - st['yaw'])))))
        n.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
