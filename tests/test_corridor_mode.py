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


# ---- S9 run 6 tunnel mouth: creeping while centred, hysteresis
def test_moderately_turned_but_centred_keeps_creeping():
    r = _planner(_walls(0.61, -0.61, yaw=0.42, x0=1.3, x1=3.0))._corridor_cmd((3.0, -1.2))
    assert r is not None and abs(r[3]) > 0.35 and r[0] == 0.08 and r[1] < 0.0


def test_far_turned_still_lines_up_on_the_spot():
    r = _planner(_walls(0.61, -0.61, yaw=0.55))._corridor_cmd((3.0, -1.5))
    assert r is not None and r[0] == 0.0


def _holder(hold_s=1.0):
    p = _planner([])
    p.cor_last = None
    p.get_parameter = lambda k: type('P', (), {'value': hold_s})()
    return p


def test_hold_keeps_the_last_corridor_command_then_releases():
    p = _holder()
    c = (0.3, 0.2, 0.04, 0.2, 1.22)
    assert p._corridor_hold(c, np.zeros((0, 3)), 10.0) == c
    h = p._corridor_hold(None, np.zeros((0, 3)), 10.4)          # one failed fit: held, slower, half the turn
    assert h is not None and h[0] == 0.1 and abs(h[1] - 0.1) < 1e-9
    assert p._corridor_hold(None, np.zeros((0, 3)), 11.5) is None   # walls gone for > hold_s: normal planner again


def test_hold_stops_for_something_in_front_and_does_nothing_without_history():
    p = _holder()
    assert p._corridor_hold(None, np.zeros((0, 3)), 1.0) is None
    p._corridor_hold((0.3, 0.0, 0.0, 0.0, 1.22), np.zeros((0, 3)), 2.0)
    blk = np.array([[0.8, 0.0, 0.04]])
    assert p._corridor_hold(None, blk, 2.2)[0] == 0.0


def test_wall_seen_at_a_slant_is_no_obstacle_ahead_creep_while_turning_away():
    for yaw in (-0.15, 0.15):
        v, w, off, ang, width = _planner(_walls(0.55, -0.55, yaw=yaw, x0=0.5))._corridor_cmd((3.0, 0.0))
        assert v == 0.05 and w * yaw < 0.0                   # slow creep, turning back towards the axis


def test_a_real_obstacle_ahead_still_stops_even_when_the_rover_is_slanted():
    pts = _walls(0.55, -0.55, yaw=-0.15, x0=0.5) + [(0.8, 0.0), (0.82, 0.05), (0.81, -0.05)]
    assert _planner(pts)._corridor_cmd((3.0, 0.0))[0] == 0.0


# ---- S9 run 11 tunnel mouth: the walls' front end faces (0.15 m thick walls) are in the fit window
def _mouth(x_mouth, thick=0.15, gap_half=0.61):
    pts = _walls(gap_half, -gap_half, x0=x_mouth, x1=2.5)
    for s in (1.0, -1.0):
        for d in np.linspace(0.0, thick, 6):
            pts.append((x_mouth, s * (gap_half + d)))
    return pts


def test_wall_front_faces_in_view_still_fit_a_corridor():
    for xm in (0.7, 1.0, 1.4):
        r = _planner(_mouth(xm))._corridor_cmd((3.0, 0.0))
        assert r is not None, xm
        assert abs(r[2]) < 0.03 and abs(r[4] - 1.22) < 0.08 and r[0] > 0.2      # width is only a 0.9-1.8 m gate


def test_cones_are_still_not_a_corridor():
    pts = [(x, s * y) for s in (1.0, -1.0) for x, y in ((0.8, 0.6), (1.3, 0.9), (1.8, 0.6), (2.3, 0.9)) for _ in range(3)]
    assert _planner(pts)._corridor_cmd((3.0, 0.0)) is None
