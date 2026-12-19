#!/usr/bin/env python3
"""Find the rover's own start pose on a saved landmark map (translation + heading), with the rover standing still.

Live:    python3 tools/real/relocalize.py --map landmarks.yaml [--scans 20] [--search-m 2.0] [--search-deg 45]
Offline: python3 tools/real/relocalize.py --map landmarks.yaml --bag <bag_dir> --bag-time 60 --center x,y,yaw_deg   (testing)
The map frame is the odom frame of the mapping run. The search is centred on --center (default 0,0,0 = the mapped start) and covers
+-search_m in x, y and +-search_deg in yaw. Output: START_POSE line plus the launch args start_x / start_y / start_yaw (start_yaw in RAD).
Needs only /scan (no Mega, no IMU). No rover motion.
"""
import argparse
import math
import sys

import numpy as np

from igvc_localization import scan_match

try:
    from igvc_description.geometry import lidar_self_mask
except ImportError:
    lidar_self_mask = None

LIDAR_X = 0.28
REFINE_GATE = 0.15      # m: inlier gate (drawing-made maps are 5-10 cm off)
MIN_PTS = 30            # scan points needed
MIN_INL = 40            # inliers needed for ok


def thin(P, cell=0.05, max_pts=600):
    k = np.unique(np.floor(P / cell).astype(int), axis=0, return_index=True)[1]
    P = P[np.sort(k)]
    if len(P) > max_pts:
        P = P[np.linspace(0, len(P) - 1, max_pts).astype(int)]
    return P


def _rot(P, th):
    c, s = math.cos(th), math.sin(th)
    return P @ np.array([[c, s], [-s, c]])


def _eval(base_pts, th, centre, segs, circ, search_m, step, gate, lidar_x, refine_only=None):
    """Base-link points (N,2) with the rover heading th at centre + offset. Returns (offset, count, rms)."""
    pts = _rot(base_pts, th) + centre[:2]
    sensor = centre[:2] + lidar_x * np.array([math.cos(th), math.sin(th)])
    if refine_only is None:
        d0, _, _, _ = scan_match.coarse_offset(pts, segs, circ, search_m, step, gate, sensor=sensor)
    else:
        d0 = refine_only
    d, H, n, rms = scan_match.refine(pts, segs, circ, d0, REFINE_GATE, sensor=sensor)
    if np.hypot(*d) > search_m + 0.3:
        return d, 0, float('inf')
    return d, n, rms


def relocalize(base_pts, segs, circ, centre=(0.0, 0.0, 0.0), search_m=2.0, search_deg=45.0, lidar_x=LIDAR_X):
    """base_pts: scan points in base_link (rover at 0,0, heading 0). centre = (x, y, yaw_rad) of the search. Returns a dict."""
    centre = np.asarray(centre, float)
    P = thin(np.asarray(base_pts, float))
    res = dict(ok=False, why='', pose=None, inliers=0, rms=float('inf'), ambiguous=False)
    if len(P) < MIN_PTS or (len(segs) + len(circ)) == 0:
        res['why'] = 'too few scan points or empty map'
        return res
    cand = []
    for dth in np.radians(np.arange(-search_deg, search_deg + 1e-9, 3.0)):
        th = centre[2] + dth
        d, n, rms = _eval(P, th, centre, segs, circ, search_m, 0.2, 0.25, lidar_x)
        cand.append((n, th, d))
    cand.sort(key=lambda c: -c[0])
    fine = []
    for n0, th0, d0 in cand[:3]:
        best = None
        for th in th0 + np.radians(np.arange(-3, 3.01, 1.0)):
            d, n, rms = _eval(P, th, centre, segs, circ, search_m, 0.2, 0.25, lidar_x)
            sc = (n, -rms)
            if best is None or sc > best[0]:
                best = (sc, th, d, n, rms)
        fine.append(best)
    fine.sort(key=lambda b: b[0], reverse=True)
    _, th, d, n, rms = fine[0]
    pose = (centre[0] + d[0], centre[1] + d[1], th)
    res.update(pose=pose, inliers=n, rms=rms)
    for f in fine[1:]:
        _, th2, d2, n2, rms2 = f
        far = np.hypot(*(d2 - d)) > 0.3 or abs(math.degrees(math.atan2(math.sin(th2 - th), math.cos(th2 - th)))) > 5.0
        if far and n2 >= 0.9 * n:
            res['ambiguous'] = True
            res['why'] = f'second pose ({centre[0] + d2[0]:.2f}, {centre[1] + d2[1]:.2f}, {math.degrees(th2):.0f} deg) scores {n2} vs {n} inliers'
            break
    if n < MIN_INL:
        res['why'] = (res['why'] + '; ' if res['why'] else '') + f'only {n} inliers (map not in view?)'
    elif rms > 0.06:
        res['why'] = (res['why'] + '; ' if res['why'] else '') + f'rms {rms:.3f} m > 0.06'
    res["ok"] = n >= MIN_INL and rms <= 0.06 and not res['ambiguous']
    return res


def scans_to_base(scans, r_max=8.0):
    out = []
    for ranges, a0, ainc, rmin, rmax in scans:
        out.append(scan_match.scan_to_points(ranges, a0, ainc, (0.0, 0.0, 0.0), LIDAR_X, r_min=max(0.15, rmin),
                                             r_max=min(r_max, rmax), self_mask=lidar_self_mask))
    return np.vstack(out) if out else np.zeros((0, 2))


def report(res):
    if res['pose'] is None:
        print(f'RELOCALIZE FAILED: {res["why"]}')
        return 1
    x, y, th = res['pose']
    yd = math.degrees(math.atan2(math.sin(th), math.cos(th)))
    print(f'START_POSE x={x:.3f} y={y:.3f} yaw_deg={yd:.1f} inliers={res["inliers"]} rms={res["rms"]:.3f} ambiguous={res["ambiguous"]}')
    if res['why']:
        print(f'WARNING: {res["why"]}')
    print(f'launch args: start_x:={x:.3f} start_y:={y:.3f} start_yaw:={math.radians(yd):.4f}   (start_yaw is in RADIANS)')
    return 0 if res['ok'] else 2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', required=True)
    ap.add_argument('--scans', type=int, default=20)
    ap.add_argument('--search-m', type=float, default=2.0)
    ap.add_argument('--search-deg', type=float, default=45.0)
    ap.add_argument('--center', default='0,0,0', help='x,y,yaw_deg centre of the search (default: the mapped start)')
    ap.add_argument('--gate', type=float, default=0.15, help='inlier gate in m')
    ap.add_argument('--use-optional', action='store_true', help='also load optional_segments / optional_circles of the map file')
    ap.add_argument('--bag', default='')
    ap.add_argument('--bag-time', type=float, default=0.0, help='seconds after the first scan (offline test)')
    ap.add_argument('--timeout', type=float, default=30.0)
    a = ap.parse_args()
    global REFINE_GATE
    REFINE_GATE = a.gate
    segs, circ = scan_match.load_map(a.map, use_optional=a.use_optional)
    cx, cy, cyd = (float(v) for v in a.center.split(','))
    centre = (cx, cy, math.radians(cyd))
    scans = []
    if a.bag:
        sys.path.insert(0, __file__.rsplit('/', 1)[0])
        from map_from_bag import read_bag
        allscans, poses = read_bag(a.bag)
        t0 = allscans[0][0] + a.bag_time
        sel = [m for t, m in allscans if t >= t0][:a.scans]
        scans = [(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max) for m in sel]
    else:
        import time
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        rclpy.init()
        node = rclpy.create_node('relocalize')
        node.create_subscription(LaserScan, '/scan', lambda m: scans.append((list(m.ranges), m.angle_min, m.angle_increment, m.range_min, m.range_max)),
                                 qos_profile_sensor_data)
        t_end = time.time() + a.timeout
        while len(scans) < a.scans and time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
        rclpy.shutdown()
        if len(scans) < a.scans:
            print(f'RELOCALIZE FAILED: got {len(scans)} of {a.scans} /scan messages in {a.timeout:.0f} s (is the LiDAR running?)')
            return 1
    res = relocalize(scans_to_base(scans), segs, circ, centre, a.search_m, a.search_deg)
    return report(res)


if __name__ == '__main__':
    sys.exit(main())
