#!/usr/bin/env python3
"""Measure the rate of the real sensor topics. Needs the real stack (or the drivers) to be running.

Exit codes: 0 = every checked topic meets its minimum rate, 1 = a topic is too slow or silent,
2 = inconclusive (rclpy cannot start, or bad arguments).

Topic names are the frozen data contract (CLAUDE.md section 3). Minimum rates are about 80 % of the nominal rate (ASSUMED margin).
/vo_speed comes from serial_bridge_node (Mega frame 0x04, MTF-02P) only when its parameter enable_flow_vo is true: it is checked with --flow.
Example:  python3 tools/real/check_topic_rates.py --window 5 --camera
"""
import argparse
import sys
import time

# topic -> (type name, minimum Hz)
CORE = {
    '/scan': ('sensor_msgs/msg/LaserScan', 8.0),             # 10 Hz nominal
    '/imu/data': ('sensor_msgs/msg/Imu', 80.0),              # 100 Hz nominal
    '/battery_voltage': ('std_msgs/msg/Float32', 4.0),       # 5 Hz nominal
}
CAMERA = {'/camera/image_raw': ('sensor_msgs/msg/Image', 10.0)}   # 15-30 Hz nominal
FLOW = {'/vo_speed': ('geometry_msgs/msg/Vector3Stamped', 5.0)}   # per sensor sample; rate ASSUMED until the MTF-02P is on the bench


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--window', type=float, default=5.0, help='seconds to measure (default 5)')
    ap.add_argument('--camera', action='store_true', help='also check /camera/image_raw')
    ap.add_argument('--flow', action='store_true', help='also check /vo_speed (needs enable_flow_vo:=true on serial_bridge_node)')
    ap.add_argument('--only', nargs='*', help='check only these topics')
    try:
        args = ap.parse_args(argv)
    except SystemExit as e:
        return 0 if e.code == 0 else 2
    topics = dict(CORE)
    if args.camera:
        topics.update(CAMERA)
    if args.flow:
        topics.update(FLOW)
    if args.only:
        allt = {**CORE, **CAMERA, **FLOW}
        unknown = [t for t in args.only if t not in allt]
        if unknown:
            print(f'inconclusive: unknown topic(s) {unknown}')
            return 2
        topics = {t: allt[t] for t in args.only}

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from rosidl_runtime_py.utilities import get_message
        rclpy.init()
    except Exception as e:  # noqa: BLE001
        print(f'inconclusive: cannot start rclpy: {e}')
        return 2

    node = Node('check_topic_rates')
    counts = {t: 0 for t in topics}
    for t, (typ, _) in topics.items():
        node.create_subscription(get_message(typ), t, lambda _m, t=t: counts.__setitem__(t, counts[t] + 1), qos_profile_sensor_data)

    try:
        end0 = time.monotonic() + 1.0                       # let discovery settle
        while time.monotonic() < end0:
            rclpy.spin_once(node, timeout_sec=0.1)
        for t in counts:
            counts[t] = 0
        t0 = time.monotonic()
        while time.monotonic() - t0 < args.window:
            rclpy.spin_once(node, timeout_sec=0.05)
        dt = time.monotonic() - t0
        failed = False
        for t, (_, min_hz) in topics.items():
            hz = counts[t] / dt
            pubs = node.count_publishers(t)
            if counts[t] == 0:
                print(f'FAIL  {t}: no messages in {dt:.1f} s ({pubs} publisher(s) seen)')
                failed = True
            elif hz < min_hz:
                print(f'FAIL  {t}: {hz:.1f} Hz, minimum {min_hz:.1f} Hz')
                failed = True
            else:
                print(f'PASS  {t}: {hz:.1f} Hz (minimum {min_hz:.1f} Hz)')
        return 1 if failed else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
