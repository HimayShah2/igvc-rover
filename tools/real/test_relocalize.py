"""Synthetic-room test for relocalize.py: python3 -m pytest tools/real/test_relocalize.py (needs igvc_localization on PYTHONPATH)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from relocalize import relocalize  # noqa: E402


def room_points(pose, lidar_x=0.28):
    """Scan of an L-shaped room (outward faces toward the inside), points in base_link."""
    walls = [(-3, -2, 5, -2), (5, -2, 5, 3), (5, 3, -3, 3), (-3, 3, -3, -2)]    # counter-clockwise: normal (dy, -dx) = outward... see below
    x, y, th = pose
    s = np.array([x + lidar_x * math.cos(th), y + lidar_x * math.sin(th)])
    pts = []
    for a in np.radians(np.arange(-80, 80, 0.5)):
        d = np.array([math.cos(th + a), math.sin(th + a)])
        best = 9.0
        for w in walls:
            p, q = np.array(w[:2], float), np.array(w[2:], float)
            e = q - p
            M = np.array([d, -e]).T
            if abs(np.linalg.det(M)) < 1e-9:
                continue
            t, u = np.linalg.solve(M, p - s)
            if t > 0.2 and 0 <= u <= 1:
                best = min(best, t)
        if best < 8:
            w_ = s + best * d
            c, sn = math.cos(-th), math.sin(-th)
            r = w_ - np.array([x, y])
            pts.append([c * r[0] - sn * r[1], sn * r[0] + c * r[1]])
    return np.array(pts)


def test_recovers_pose():
    # faces listed so the sensor (inside the room) is on the (dy, -dx) side
    segs = np.array([(5, -2, -3, -2), (5, 3, 5, -2), (-3, 3, 5, 3), (-3, -2, -3, 3)], float)
    true = (1.0, 0.5, math.radians(20))
    res = relocalize(room_points(true), segs, np.zeros((0, 3)), centre=(0, 0, 0), search_m=2.0, search_deg=45)
    x, y, th = res['pose']
    assert math.hypot(x - true[0], y - true[1]) < 0.1
    assert abs(math.degrees(th - true[2])) < 3.0
