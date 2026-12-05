"""Hard lane edge: gap from the rover footprint to the nearer tape (lane centre as a circle arc from a world point)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.local_planner_node import lane_edge_gap  # noqa: E402

HL, HW, HALF = 0.477, 0.3665, 0.88


def test_centred_straight():
    g = lane_edge_gap(0.0, 0.0, 0.0, (0.0, 0.0, 0.0, 0.0), HALF, HL, HW)
    assert abs(g - (HALF - HW)) < 1e-9


def test_offset_and_yaw_reduce_the_gap():
    g = lane_edge_gap(np.array([0.0, 0.0]), np.array([0.4, 0.0]), np.array([0.0, 0.5]), (0.0, 0.0, 0.0, 0.0), HALF, HL, HW)
    assert g[0] < 0.2 and g[1] < HALF - HW
    assert lane_edge_gap(0.0, 0.6, 0.0, (0.0, 0.0, 0.0, 0.0), HALF, HL, HW) < 0.0      # body past the left tape


def test_left_curve_follows_the_lane():
    k = 1.0 / 2.5
    s_ = 1.5
    # a point on the curved centre line (exact circle arc, R 2.5), heading along it, is centred: full gap
    x, y = math.sin(k * s_) / k, (1.0 - math.cos(k * s_)) / k
    g = lane_edge_gap(x, y, k * s_, (0.0, 0.0, 0.0, k), HALF, HL, HW)
    assert g > HALF - HW - 0.01
    # the same point on a straight-lane model is off-centre
    assert lane_edge_gap(x, y, k * s_, (0.0, 0.0, 0.0, 0.0), HALF, HL, HW) < g - 0.2


def test_rotated_lane():
    a = math.radians(90)
    g = lane_edge_gap(0.3, 2.0, a, (0.0, 0.0, a, 0.0), HALF, HL, HW)
    assert abs(g - (HALF - HW - 0.3)) < 1e-9


def test_recovery_leg_must_stay_in_the_lane():
    from igvc_planning.local_planner_node import lane_leg_ok
    line = (0.0, 0.0, 0.0, 0.0)                     # straight lane along +x, 1.76 m wide
    st = np.arange(1, 16) * 0.1
    for ang, want in ((0.0, True), (math.radians(80), False), (math.radians(-80), False)):
        ok = lane_leg_ok(st * math.cos(ang), st * math.sin(ang), np.full(st.shape, ang), (0.0, 0.0, 0.0), line, HALF, HL, HW)
        assert bool(np.all(ok)) == want
    # rover already over the left tape: a leg back toward the centre is allowed, a leg further out is not
    pose = (0.0, 0.6, 0.0)
    c, s_ = math.cos(0.25), math.sin(0.25)
    back = lane_leg_ok(st * c, 0.6 - st * s_, np.full(st.shape, -0.25), pose, line, HALF, HL, HW)
    out = lane_leg_ok(st * c, 0.6 + st * s_, np.full(st.shape, 0.25), pose, line, HALF, HL, HW)
    assert bool(np.all(back)) and not bool(np.all(out))


def test_tight_bend_arc_is_exact():
    # R 1.5 left bend, point 2.4 m along the centre line: the old parabola put the centre line 0.5 m off here
    R = 1.5
    th = 1.6
    x, y = R * math.sin(th), R * (1.0 - math.cos(th))
    g = lane_edge_gap(x, y, th, (0.0, 0.0, 0.0, 1.0 / R), HALF, 0.0, 0.0)
    assert abs(g - HALF) < 1e-9
    # 0.3 m toward the inner tape (left) loses 0.3 m of gap
    g2 = lane_edge_gap(x - 0.3 * math.sin(th), y + 0.3 * math.cos(th), th, (0.0, 0.0, 0.0, 1.0 / R), HALF, 0.0, 0.0)
    assert abs(g2 - (HALF - 0.3)) < 1e-9
