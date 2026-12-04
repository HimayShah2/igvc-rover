"""Corridor (tunnel) mode: two parallel walls -> centre between them, drive straight; something in front -> stop; not a corridor -> None."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.local_planner_node import LocalPlannerNode  # noqa: E402


def _planner(points):
    p = object.__new__(LocalPlannerNode)       # no ROS: only the attributes _corridor_cmd reads
    p.scan_pts, p.scan_t = np.array(points, dtype=float), 0.0
    p.max_v, p.speed_limit = 0.6, 0.0
    p.HALF_L, p.HALF_W = 0.477, 0.3665
    return p


def _walls(y_left, y_right, yaw=0.0, x0=0.6, x1=2.5):
    xs = np.linspace(x0, x1, 25)
    pts = []
    for y in (y_left, y_right):
        for x in xs:                            # wall in the corridor frame, seen from a rover turned by yaw
            c, s = math.cos(-yaw), math.sin(-yaw)
            pts.append((c * x - s * y, s * x + c * y))
    return pts


def test_centred_straight():
    v, w, off, ang, width = _planner(_walls(0.61, -0.61))._corridor_cmd((3.0, 0.0))
    assert v > 0.2 and abs(w) < 1e-6 and abs(off) < 1e-6 and abs(width - 1.22) < 1e-6


def test_off_centre_steers_back():
    v, w, off, ang, width = _planner(_walls(0.81, -0.41))._corridor_cmd((3.0, 0.0))   # rover 0.1 m right of the centre
    assert off > 0.09 and w > 0.0


def test_turned_left_steers_right():
    r = _planner(_walls(0.61, -0.61, yaw=0.3))._corridor_cmd((3.0, -0.9))
    assert r is not None and r[1] < 0.0 and r[3] < 0.0


def test_obstacle_ahead_stops():
    pts = _walls(0.61, -0.61) + [(0.8, 0.0), (0.82, 0.05), (0.81, -0.05)]
    assert _planner(pts)._corridor_cmd((3.0, 0.0))[0] == 0.0


def test_one_wall_or_goal_aside_is_not_a_corridor():
    assert _planner(_walls(0.61, -0.61)[:25])._corridor_cmd((3.0, 0.0)) is None
    assert _planner(_walls(0.61, -0.61))._corridor_cmd((0.5, 2.0)) is None
