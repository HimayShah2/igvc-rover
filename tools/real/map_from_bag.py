#!/usr/bin/env python3
"""Offline 2D map from a recorded teleop drive: /scan + /pose (odom) -> map.png + landmarks.yaml (landmark_map format).

Usage: python3 tools/real/map_from_bag.py <bag_dir> [--out-dir DIR]
Needs: source /opt/ros/jazzy/setup.bash && source install/setup.bash (rosbag2_py, igvc_localization, igvc_description).
Features come from igvc_localization.self_map (walls, posts) fed with scans placed by the recorded /pose; no scan matching, no tilt
gate (the IMU mount offset is not real tilt). The map lives in the odom frame of the run and inherits its drift.
"""
import argparse
import bisect
import math
import os

import numpy as np
import yaml

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from igvc_localization import scan_match
from igvc_localization.self_map import SelfMap

try:
    from igvc_description.geometry import lidar_self_mask
except ImportError:
    lidar_self_mask = None


def read_bag(path):
    storage = 'mcap' if any(f.endswith('.mcap') for f in os.listdir(path)) else 'sqlite3'
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage),
            rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    want = {'/scan', '/pose'}
    scans, poses = [], []
    while rd.has_next():
        topic, data, _ = rd.read_next()
        if topic not in want:
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == '/pose':
            q = msg.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            poses.append((t, msg.pose.position.x, msg.pose.position.y, yaw))
        else:
            scans.append((t, msg))
    return scans, sorted(poses)


def pose_at(poses, times, ts):
    i = bisect.bisect_left(times, ts)
    if i == 0 or i >= len(poses):
        return None
    a, b = poses[i - 1], poses[i]
    if b[0] - a[0] > 0.2:
        return None
    f = (ts - a[0]) / max(b[0] - a[0], 1e-9)
    dyaw = math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * dyaw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out-dir', default='media/maps/out')
    ap.add_argument('--lidar-x', type=float, default=0.28)
    ap.add_argument('--r-max', type=float, default=8.0)
    ap.add_argument('--cell', type=float, default=0.05)
    args = ap.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    scans, poses = read_bag(args.bag)
    times = [p[0] for p in poses]
    print(f'read {len(scans)} scans, {len(poses)} poses')
    sm = SelfMap(min_obs=6, min_spread_m=0.5, max_features=400)
    allpts = []
    used = 0
    for ts0, msg in scans:
        ts = ts0 + (0.5 * msg.scan_time if msg.scan_time > 0 else 0.0)
        p = pose_at(poses, times, ts)
        if p is None:
            continue
        x, y, yaw = p
        pts = scan_match.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, p, args.lidar_x,
                                        r_min=max(0.15, msg.range_min), r_max=min(args.r_max, msg.range_max),
                                        self_mask=lidar_self_mask)
        sensor = np.array([x + args.lidar_x * math.cos(yaw), y + args.lidar_x * math.sin(yaw)])
        used += 1
        if len(pts) == 0:
            continue
        allpts.append(pts)
        sm.n_scans += 1
        sm._update(pts, sensor, yaw, msg.ranges, msg.angle_min, msg.angle_increment, True, True)
    P = np.vstack(allpts)
    segs, circ = sm.confirmed_arrays()
    path = np.array([(p[1], p[2]) for p in poses])
    lo, hi = P.min(0), P.max(0)
    print(f'scans used {used}, points {len(P)}, walls {len(segs)}, posts {len(circ)}')
    print(f'points bbox x [{lo[0]:.2f}, {hi[0]:.2f}] y [{lo[1]:.2f}, {hi[1]:.2f}] m; '
          f'path x [{path[:,0].min():.2f}, {path[:,0].max():.2f}] y [{path[:,1].min():.2f}, {path[:,1].max():.2f}]')

    out = dict(segments=[[round(float(v), 3) for v in s] for s in segs],
               circles=[[round(float(v), 3) for v in c] for c in circ])
    yp = os.path.join(args.out_dir, 'landmarks.yaml')
    with open(yp, 'w') as f:
        f.write(f'# Learned offline by tools/real/map_from_bag.py from {os.path.basename(os.path.normpath(args.bag))}.\n'
                '# Frame: odom frame of that run (origin = start pose, +x = start heading). Same format as landmark_map.yaml.\n')
        yaml.safe_dump(out, f, default_flow_style=None)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(12, 10))
    cell = args.cell
    ij = np.floor((P - lo) / cell).astype(int)
    grid = np.zeros(ij.max(0) + 1)
    np.add.at(grid, (ij[:, 0], ij[:, 1]), 1)
    ax.imshow(np.where(grid.T > 0, np.minimum(grid.T, 10), np.nan), origin='lower', cmap='Greys', vmin=0, vmax=12,
              extent=(lo[0], lo[0] + grid.shape[0] * cell, lo[1], lo[1] + grid.shape[1] * cell), interpolation='nearest')
    ax.plot(path[:, 0], path[:, 1], 'b-', lw=1.2, label='driven path')
    ax.plot(*path[0], 'go', ms=9, label='start')
    ax.plot(*path[-1], 'bs', ms=7, label='end')
    for i, s in enumerate(segs):
        ax.plot([s[0], s[2]], [s[1], s[3]], 'r-', lw=2.2, label='wall' if i == 0 else None)
    for i, c in enumerate(circ):
        ax.add_patch(plt.Circle((c[0], c[1]), max(c[2], 0.05), fc='orange', ec='darkorange', alpha=0.9, zorder=5))
    if len(circ):
        ax.plot([], [], 'o', color='orange', label='post')
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.4)
    ax.set_xticks(np.arange(math.floor(lo[0]), math.ceil(hi[0]) + 1, 1))
    ax.set_yticks(np.arange(math.floor(lo[1]), math.ceil(hi[1]) + 1, 1))
    ax.set_xlabel('x (m, odom)')
    ax.set_ylabel('y (m, odom)')
    ax.set_title(f'{os.path.basename(os.path.normpath(args.bag))}: {used} scans, {len(P)} pts, {len(segs)} walls, {len(circ)} posts')
    ax.legend(loc='upper right')
    fig.tight_layout()
    pp = os.path.join(args.out_dir, 'map.png')
    fig.savefig(pp, dpi=110)
    print(f'wrote {pp}\nwrote {yp}')


if __name__ == '__main__':
    main()
