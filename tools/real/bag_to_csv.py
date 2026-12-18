#!/usr/bin/env python3
"""Export a field-run bag (tools/real/record_run.sh) to CSV files for plots and the results table.

  python3 tools/real/bag_to_csv.py ~/runs/drift10m_20261218_101500

Writes next to the bag: pose.csv (t, x, y, yaw_deg), cmd.csv (t, v, w), imu.csv (t, yaw_deg, pitch_deg, roll_deg, wz),
battery.csv, vo.csv (t, vx, vy, quality), events.csv (estop / planner_pause / target_waypoint / speed_limit) and rosout.csv
(t, node, level, message). It prints a summary: duration, distance driven, net heading change, max pitch, longest /scan gap.
Exit code: 0 = written, 2 = no bag or unreadable.
"""
import csv
import math
import os
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def rpy(q):
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return roll, pitch, yaw


def main():
    if len(sys.argv) != 2 or not os.path.isdir(sys.argv[1]):
        print(__doc__)
        sys.exit(2)
    d = sys.argv[1]
    r = rosbag2_py.SequentialReader()
    try:
        r.open(rosbag2_py.StorageOptions(uri=d, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    except Exception as e:  # noqa: BLE001
        print('cannot open bag:', e)
        sys.exit(2)
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    files, writers = {}, {}

    def w(name, header):
        if name not in writers:
            files[name] = open(os.path.join(d, name + '.csv'), 'w', newline='')
            writers[name] = csv.writer(files[name])
            writers[name].writerow(header)
        return writers[name]

    t0 = None
    dist, last_xy, yaw0, yaw_last, max_pitch, last_scan, max_gap = 0.0, None, None, None, 0.0, None, 0.0
    while r.has_next():
        topic, raw, stamp = r.read_next()
        t0 = stamp if t0 is None else t0
        t = (stamp - t0) * 1e-9
        if topic not in types:
            continue
        try:
            m = deserialize_message(raw, get_message(types[topic]))
        except (ModuleNotFoundError, AttributeError, ValueError):
            continue          # message type not importable here (igvc_msgs needs the workspace sourced): skip that topic
        if topic == '/pose':
            p = m.pose.position
            yaw = rpy(m.pose.orientation)[2]
            w('pose', ['t', 'x', 'y', 'yaw_deg']).writerow([f'{t:.3f}', f'{p.x:.3f}', f'{p.y:.3f}', f'{math.degrees(yaw):.2f}'])
            if last_xy is not None:
                dist += math.hypot(p.x - last_xy[0], p.y - last_xy[1])
            last_xy = (p.x, p.y)
            yaw0 = yaw if yaw0 is None else yaw0
            yaw_last = yaw
        elif topic == '/cmd_vel':
            w('cmd', ['t', 'v', 'w']).writerow([f'{t:.3f}', f'{m.linear.x:.3f}', f'{m.angular.z:.3f}'])
        elif topic == '/imu/data':
            ro, pi, ya = rpy(m.orientation)
            max_pitch = max(max_pitch, abs(math.degrees(pi)))
            w('imu', ['t', 'yaw_deg', 'pitch_deg', 'roll_deg', 'wz']).writerow(
                [f'{t:.3f}', f'{math.degrees(ya):.2f}', f'{math.degrees(pi):.2f}', f'{math.degrees(ro):.2f}', f'{m.angular_velocity.z:.3f}'])
        elif topic == '/battery_voltage':
            w('battery', ['t', 'v']).writerow([f'{t:.3f}', f'{m.data:.2f}'])
        elif topic == '/vo_speed':
            w('vo', ['t', 'vx', 'vy', 'quality']).writerow([f'{t:.3f}', f'{m.vector.x:.3f}', f'{m.vector.y:.3f}', f'{m.vector.z:.2f}'])
        elif topic == '/scan':
            if last_scan is not None:
                max_gap = max(max_gap, t - last_scan)
            last_scan = t
        elif topic in ('/estop', '/planner_pause'):
            w('events', ['t', 'topic', 'value']).writerow([f'{t:.3f}', topic, m.data])
        elif topic == '/speed_limit':
            w('events', ['t', 'topic', 'value']).writerow([f'{t:.3f}', topic, f'{m.data:.2f}'])
        elif topic == '/target_waypoint':
            w('events', ['t', 'topic', 'value']).writerow([f'{t:.3f}', topic, f'{m.pose.position.x:.2f},{m.pose.position.y:.2f}'])
        elif topic == '/rosout':
            w('rosout', ['t', 'node', 'level', 'message']).writerow([f'{t:.3f}', m.name, m.level, m.msg])
    for f in files.values():
        f.close()
    dur = 0.0 if last_scan is None and last_xy is None else t
    print(f'{d}: {dur:.1f} s, written: {", ".join(sorted(writers)) or "nothing"}')
    if yaw0 is not None:
        dy = math.degrees(math.atan2(math.sin(yaw_last - yaw0), math.cos(yaw_last - yaw0)))
        print(f'distance driven (pose) {dist:.2f} m, net heading change {dy:+.1f} deg, end pose {last_xy[0]:.2f}, {last_xy[1]:.2f}')
    print(f'max |pitch| {max_pitch:.1f} deg, longest /scan gap {max_gap:.2f} s')


if __name__ == '__main__':
    main()
