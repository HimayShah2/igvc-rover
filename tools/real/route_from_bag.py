#!/usr/bin/env python3
"""Route YAML from the driven /pose path of a recorded teleop drive (odom frame of that run = start pose).

Usage: python3 tools/real/route_from_bag.py <bag_dir> --out route.yaml [--spacing 0.5] [--corner-radius 0.4] [--plot map_smooth.png --plot-out route.png]
Stand-still parts are dropped, the path is simplified (Douglas-Peucker 0.05 m), sharp corners (> 50 deg) are replaced by an arc
(forward arcs only, no yaw= pivot), then waypoints every `spacing` m on straights and every spacing/2 through turns.
"""
import argparse
import math
import os

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_xy(path):
    storage = 'mcap' if any(f.endswith('.mcap') for f in os.listdir(path)) else 'sqlite3'
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=path, storage_id=storage), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in rd.get_all_topics_and_types()}
    out = []
    while rd.has_next():
        topic, data, _ = rd.read_next()
        if topic == '/pose':
            m = deserialize_message(data, get_message(types[topic]))
            out.append((m.pose.position.x, m.pose.position.y))
    return np.array(out)


def dp(P, tol):
    if len(P) < 3:
        return P
    a, b = P[0], P[-1]
    ab = b - a
    n = np.hypot(*ab)
    d = np.hypot(*(P - a).T) if n < 1e-9 else np.abs(ab[0] * (P[:, 1] - a[1]) - ab[1] * (P[:, 0] - a[0])) / n
    i = int(np.argmax(d))
    if d[i] <= tol:
        return np.array([a, b])
    return np.vstack([dp(P[:i + 1], tol)[:-1], dp(P[i:], tol)])


def fillet(V, radius, min_turn_deg=50.0):
    """Replace each vertex whose turn exceeds min_turn_deg by an arc of `radius` (tangent to both legs). Returns (points, is_turn)."""
    out, turn = [V[0]], [False]
    for k in range(1, len(V) - 1):
        p0, p1, p2 = V[k - 1], V[k], V[k + 1]
        u, w = p1 - p0, p2 - p1
        lu, lw = np.hypot(*u), np.hypot(*w)
        u, w = u / lu, w / lw
        ang = math.atan2(u[0] * w[1] - u[1] * w[0], u @ w)
        if abs(ang) < math.radians(min_turn_deg):
            out.append(p1)
            turn.append(False)
            continue
        t = radius * math.tan(abs(ang) / 2)
        t = min(t, 0.45 * lu, 0.45 * lw)
        r = t / math.tan(abs(ang) / 2)
        a, b = p1 - u * t, p1 + w * t
        sgn = 1.0 if ang > 0 else -1.0
        c = a + sgn * r * np.array([-u[1], u[0]])
        a0 = math.atan2(a[1] - c[1], a[0] - c[0])
        n = max(3, int(abs(ang) * r / 0.2) + 1)
        for j in range(n + 1):
            th = a0 + sgn * abs(ang) * j / n
            out.append(c + r * np.array([math.cos(th), math.sin(th)]))
            turn.append(True)
    out.append(V[-1])
    turn.append(False)
    return np.array(out), np.array(turn)


def resample(Q, turn, spacing):
    seg = np.hypot(*np.diff(Q, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    sturn = np.concatenate([[turn[0]], turn[1:] | turn[:-1]])
    pts, s0 = [Q[0]], 0.0
    while True:
        i = min(int(np.searchsorted(s, s0, side='right')) - 1, len(Q) - 2)
        step = spacing / 2 if sturn[i] or sturn[i + 1] else spacing
        s0 += step
        if s0 >= s[-1] - 0.5 * step:
            break
        i = int(np.searchsorted(s, s0, side='right')) - 1
        f = (s0 - s[i]) / seg[i]
        pts.append(Q[i] + f * (Q[i + 1] - Q[i]))
    pts.append(Q[-1])
    return np.array(pts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', required=True)
    ap.add_argument('--spacing', type=float, default=0.5)
    ap.add_argument('--corner-radius', type=float, default=0.4)
    ap.add_argument('--plot', default='', help='background png is not read; pass --landmarks to draw walls')
    ap.add_argument('--landmarks', default='')
    ap.add_argument('--plot-out', default='')
    a = ap.parse_args()
    xy = read_xy(a.bag)
    keep = [0]
    for i in range(1, len(xy)):                      # drop stand-still: keep a sample only after 3 cm of travel
        if np.hypot(*(xy[i] - xy[keep[-1]])) >= 0.03:
            keep.append(i)
    P = xy[keep]
    V = dp(P, 0.05)
    Q, turn = fillet(V, a.corner_radius)
    W = resample(Q, turn, a.spacing)
    print(f'path samples {len(xy)} -> moving {len(P)} -> DP vertices {len(V)} -> waypoints {len(W)}; length {np.hypot(*np.diff(Q, axis=0).T).sum():.2f} m')
    corners = [V[k] for k in range(1, len(V) - 1)]
    with open(a.out, 'w') as f:
        f.write(f'# Route from the driven path of {os.path.basename(os.path.normpath(a.bag))} (tools/real/route_from_bag.py). Frame: odom = the start pose of that\n'
                '# run (rover centre, +x = its heading, +y = left): place the rover at the SAME spot and heading. Douglas-Peucker 0.05 m, waypoints every\n'
                f'# {a.spacing} m on straights and {a.spacing / 2} m through turns. Corners sharper than 50 deg are ROUNDED with a {a.corner_radius} m arc (forward arcs only,\n'
                '# no yaw= pivot: pivot_enabled false; a skid-steer rover cannot follow a sharp corner within 20 cm). The LAST waypoint is the path end.\n'
                'waypoints:\n')
        for i, (x, y) in enumerate(W):
            d = 'Path end, finish' if i == len(W) - 1 else ('Start' if i == 0 else f'Path {i}')
            f.write(f'  - [{x:.3f}, {y:.3f}, "{d}"]\n')
    print('wrote', a.out)
    if a.plot_out:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        import yaml
        fig, ax = plt.subplots(figsize=(12, 10))
        if a.landmarks:
            d = yaml.safe_load(open(a.landmarks))
            for s in d.get('segments') or []:
                ax.plot([s[0], s[2]], [s[1], s[3]], 'r-', lw=2)
            for c in d.get('circles') or []:
                ax.add_patch(plt.Circle(c[:2], c[2], fc='orange'))
        ax.plot(xy[:, 0], xy[:, 1], 'b-', lw=1, alpha=0.5, label='driven path')
        ax.plot(Q[:, 0], Q[:, 1], 'c--', lw=1, label='rounded path')
        ax.plot(W[:, 0], W[:, 1], 'k.', ms=7, label=f'{len(W)} waypoints')
        ax.plot(*W[0], 'go', ms=10)
        ax.plot(*W[-1], 'ms', ms=8)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.4)
        ax.legend()
        ax.set_title('route over smoothed walls')
        fig.tight_layout()
        fig.savefig(a.plot_out, dpi=110)
        print('wrote', a.plot_out)


if __name__ == '__main__':
    main()
