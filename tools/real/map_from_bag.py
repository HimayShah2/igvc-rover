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
    ap.add_argument('--smooth', action='store_true', help='also write map_smooth.png + landmarks_smooth.yaml and run a match check')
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

    pp = os.path.join(args.out_dir, 'map.png')
    plot_map(P, path, segs, circ, args, used, pp)
    print(f'wrote {pp}\nwrote {yp}')

    if args.smooth:
        ss, sc = smooth(segs, circ, P, path, None)
        print(f'SMOOTH: walls {len(segs)} -> {len(ss)}, posts {len(circ)} -> {len(sc)}')
        yp2 = os.path.join(args.out_dir, 'landmarks_smooth.yaml')
        with open(yp2, 'w') as f:
            f.write('# Smoothed by tools/real/map_from_bag.py --smooth: walls >= 1 m, merged, axis-snapped, faces toward the driven path;\n# only isolated compact posts kept. Odom frame of the run.\n')
            yaml.safe_dump(dict(segments=[[round(float(v), 3) for v in x] for x in ss], circles=[[round(float(v), 3) for v in x] for x in sc]), f, default_flow_style=None)
        plot_map(P, path, ss, sc, args, used, os.path.join(args.out_dir, 'map_smooth.png'), ' (smoothed)')
        print(f'wrote map_smooth.png and {yp2}')
        self_check(scans, poses, times, ss, sc, args)


def plot_map(P, path, segs, circ, args, used, pp, tag=''):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    lo, hi = P.min(0), P.max(0)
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
    ax.set_title(f'{os.path.basename(os.path.normpath(args.bag))}: {used} scans, {len(P)} pts, {len(segs)} walls, {len(circ)} posts'+tag)
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(pp, dpi=110)
    print(f'wrote {pp}')




def self_check(scans, poses, times, segs, circ, args, n=10):
    idx = np.linspace(100, len(scans) - 100, n).astype(int)
    oks, offs = 0, []
    for k in idx:
        ts0, msg = scans[k]
        p = pose_at(poses, times, ts0 + 0.5 * msg.scan_time)
        if p is None:
            continue
        pts = scan_match.scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, p, args.lidar_x,
                                        r_min=max(0.15, msg.range_min), r_max=min(args.r_max, msg.range_max), self_mask=lidar_self_mask)
        sensor = np.array([p[0] + args.lidar_x * math.cos(p[2]), p[1] + args.lidar_x * math.sin(p[2])])
        r = scan_match.match(pts, segs, circ, sensor=sensor, search_m=1.0, gate_m=0.15, min_inliers=15, max_rms=0.06)
        print(f'  scan {k}: ok={r["ok"]} delta=({r["delta"][0]:+.3f},{r["delta"][1]:+.3f}) n_in={r["n_in"]} rms={r["rms"]:.3f} {r["reason"]}')
        if r['ok']:
            oks += 1
            offs.append(np.hypot(*r['delta']))
    print(f'match check: {oks}/{n} ok, mean |offset| {np.mean(offs) if offs else float("nan"):.3f} m')


def _ang(s):
    return math.atan2(s[3] - s[1], s[2] - s[0])


def smooth(segs, circ, P, path, sensor_path, min_len=1.0, merge_deg=10.0, merge_dist=0.3, snap_deg=5.0, max_path_dist=8.0):
    """Cleaned walls/posts. Walls: >= min_len, near-parallel overlapping ones merged (PCA line through the endpoints and the
    LiDAR points close to them), snapped to the dominant axes, faces oriented so the normal (dy, -dx) points to the driven path."""
    def dpath(pt):
        return float(np.min(np.hypot(path[:, 0] - pt[0], path[:, 1] - pt[1])))
    segs = [np.asarray(s, float) for s in segs if math.hypot(s[2] - s[0], s[3] - s[1]) >= 0.3]
    segs = [s for s in segs if dpath((s[:2] + s[2:]) / 2) <= max_path_dist]
    # work with undirected line segments: (centre, unit dir mod 180)
    def norm_dir(s):
        a = _ang(s) % math.pi
        return a
    groups = []
    for s in sorted(segs, key=lambda s: -math.hypot(s[2] - s[0], s[3] - s[1])):
        placed = False
        for g in groups:
            r = g[0]
            da = abs((norm_dir(s) - norm_dir(r) + math.pi / 2) % math.pi - math.pi / 2)
            if da > math.radians(merge_deg):
                continue
            u = np.array([math.cos(norm_dir(r)), math.sin(norm_dir(r))])
            n = np.array([-u[1], u[0]])
            c = (s[:2] + s[2:]) / 2
            c0 = (r[:2] + r[2:]) / 2
            if abs(np.dot(c - c0, n)) > merge_dist:
                continue
            t = [np.dot(s[:2], u), np.dot(s[2:], u)]
            t0 = [np.dot(r[:2], u), np.dot(r[2:], u)]
            if min(max(t), max(t0)) - max(min(t), min(t0)) <= 0:
                continue
            g.append(s)
            placed = True
            break
        if not placed:
            groups.append([s])
    merged = []
    for g in groups:
        E = np.vstack([np.vstack([s[:2], s[2:]]) for g_s in [g] for s in g_s])
        # add the LiDAR points within 0.15 m of any member segment
        near = np.zeros(len(P), bool)
        for s in g:
            a, b = s[:2], s[2:]
            ab = b - a
            tt = np.clip(((P - a) @ ab) / max(ab @ ab, 1e-9), 0, 1)
            near |= np.hypot(*(P - (a + tt[:, None] * ab)).T) < 0.15
        Q = np.vstack([E, P[near]]) if near.any() else E
        w = np.concatenate([np.full(len(E), max(1, near.sum() // 4)), np.ones(len(Q) - len(E))])
        m = (Q * w[:, None]).sum(0) / w.sum()
        C = ((Q - m).T * w) @ (Q - m)
        ev, evec = np.linalg.eigh(C)
        u = evec[:, 1]
        t = (E - m) @ u
        merged.append([m + t.min() * u, m + t.max() * u])
    merged = [m for m in merged if np.hypot(*(m[1] - m[0])) >= min_len]
    # dominant axes: from the 3 longest walls, length-weighted
    if merged:
        L = np.array([np.hypot(*(m[1] - m[0])) for m in merged])
        A = np.array([math.atan2(*(m[1] - m[0])[::-1]) for m in merged])
        top = np.argsort(-L)[:3]
        ax0 = math.atan2(sum(L[i] * math.sin(4 * A[i]) for i in top), sum(L[i] * math.cos(4 * A[i]) for i in top)) / 4
    out = []
    for m in merged:
        a, b = m
        d = b - a
        ang = math.atan2(d[1], d[0])
        rel = (ang - ax0 + math.pi / 4) % (math.pi / 2) - math.pi / 4
        if abs(rel) <= math.radians(snap_deg):
            c = (a + b) / 2
            h = np.hypot(*d) / 2
            ang = ang - rel
            u = np.array([math.cos(ang), math.sin(ang)])
            a, b = c - h * u, c + h * u
        c = (a + b) / 2
        i = int(np.argmin(np.hypot(path[:, 0] - c[0], path[:, 1] - c[1])))
        d = b - a
        nrm = np.array([d[1], -d[0]])          # outward normal (dy, -dx) must face the driven path
        if np.dot(path[i] - c, nrm) < 0:
            a, b = b, a
        out.append(np.concatenate([a, b]))
    outs = np.array(out).reshape(-1, 4)
    keep = []
    for c in circ:
        if c[2] > 0.15 or dpath(c[:2]) > max_path_dist:
            continue
        dw = min([_pt_seg(c[:2], s) for s in outs] or [9.0])
        if dw <= 0.5:
            continue
        d = np.hypot(*(P - c[:2]).T)
        core, ring = (d < 0.12).sum(), ((d > 0.25) & (d < 0.45)).sum()
        if core >= 8 and ring <= 0.5 * core:          # a compact cluster with little around it
            keep.append(c)
    return outs, np.array(keep).reshape(-1, 3)


def _pt_seg(p, s):
    a, b = s[:2], s[2:]
    ab = b - a
    t = np.clip(np.dot(p - a, ab) / max(ab @ ab, 1e-9), 0, 1)
    return float(np.hypot(*(p - (a + t * ab))))


if __name__ == '__main__':
    main()
