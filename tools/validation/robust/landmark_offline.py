#!/usr/bin/env python3
"""Offline check of the LiDAR landmark match on the recorded scans of a run (scans.npz): how often does scan_match.match() give a fix on the competition
landmark map, and is it right? The scan points are placed with the GT pose PLUS a known offset (the 'estimate error'); a right fix is -offset.
  python3 landmark_offline.py RUN_DIR [--optional]
Match settings = the comp_mission.py zrl setup (search 0.8 m, gate 0.10 m, single post allowed with >= 3 inliers)."""
import math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', 'src', 'igvc_localization'))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
from igvc_localization import scan_match as sm

d = sys.argv[1]
LM = os.path.join(HERE, '..', '..', 'real', 'routes', 'competition_2026_landmarks.yaml')
segs, circ = sm.load_map(LM, '--optional' in sys.argv)
z = np.load(os.path.join(d, 'scans.npz'))
kw = dict(search_m=0.8, gate_m=0.10, pole_min_features=1, pole_min_inliers=3)
print(f'{len(z["t"])} scans; map: {len(segs)} faces, {len(circ)} posts')
for off in [(0.0, 0.0), (0.3, 0.3), (-0.4, 0.2), (0.2, -0.4)]:
    n_ok = n_in = n_right = 0
    errs = []
    for i in range(len(z['t'])):
        x, y, yaw = z['pose'][i]
        ex, ey = x + off[0], y + off[1]
        r = z['ranges'][i]
        pts = sm.scan_to_points(r, float(z['amin']), float(z['ainc']), (ex, ey, yaw), _G['lidar_x'], r_min=0.15, r_max=8.0)
        sensor = np.array([ex + _G['lidar_x'] * math.cos(yaw), ey + _G['lidar_x'] * math.sin(yaw)])
        m = sm.match(pts, segs, circ, sensor=sensor, **kw)
        if m['n_in'] > 0: n_in += 1
        if m['ok']:
            n_ok += 1
            e = np.hypot(*(m['delta'] + np.array(off)))        # remaining error after applying the fix
            errs.append(e); n_right += e < 0.1
    print(f'offset {off}: scans with inliers {n_in}, accepted fixes {n_ok}, right (< 0.1 m left) {n_right}, wrong {n_ok - n_right}' + (f', median remaining error {np.median(errs):.2f} m' if errs else ''))
