#!/usr/bin/env python3
"""Check that the Mega and the RPLiDAR serial devices exist on the Pi. No ROS needed.

Exit codes: 0 = both found, 1 = a device is missing or cannot be opened, 2 = bad arguments.
The Mega port is the one that rover_bringup.launch.py would use (igvc_bringup.serial_ports.find_mega_port).
Default LiDAR port: /dev/ttyRPLIDAR (the value in rover_params.yaml and sensors.launch.py).
"""
import argparse
import os
import sys


def _find_mega():
    try:
        from igvc_bringup.serial_ports import find_mega_port
        return find_mega_port()
    except Exception:  # package not built or not sourced: fall back to the udev alias
        return '/dev/ttyMEGA'


def _check(label, path):
    if not os.path.exists(path):
        print(f'FAIL  {label}: {path} does not exist (udev rule installed? cable? see docs/real_rover/DEPLOY.md)')
        return False
    real = os.path.realpath(path)
    if not os.access(real, os.R_OK | os.W_OK):
        print(f'FAIL  {label}: {path} -> {real} exists but is not readable and writable (add the user to group dialout)')
        return False
    print(f'PASS  {label}: {path} -> {real}')
    return True


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mega-port', default=None, help='Mega device (default: auto, as the launch file does)')
    ap.add_argument('--lidar-port', default='/dev/ttyRPLIDAR')
    try:
        args = ap.parse_args(argv)
    except SystemExit as e:
        return 0 if e.code == 0 else 2
    mega = args.mega_port or _find_mega()
    ok_mega = _check('Mega', mega)
    ok_lidar = _check('RPLiDAR', args.lidar_port)
    return 0 if (ok_mega and ok_lidar) else 1


if __name__ == '__main__':
    sys.exit(main())
