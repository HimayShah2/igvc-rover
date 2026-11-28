"""Footprint-vs-polygon check of the local planner's arena boundary (pure functions, no ROS spin)."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.local_planner_node import footprint_polygon_gap, parse_boundary

HL, HW = 0.954 / 2.0, 0.733 / 2.0
BOX = np.array([[-1.0, -1.5], [15.0, -1.5], [15.0, 1.5], [-1.0, 1.5]])      # 16 x 3 m


def gap(x, y, th, poly=BOX):
    return float(footprint_polygon_gap(poly, [x], [y], [th], HL, HW)[0])


def test_parse_empty_is_off():
    assert parse_boundary([]) == (None, None)
    assert parse_boundary(None) == (None, None)


def test_parse_rejects_odd_and_short():
    assert parse_boundary([0, 0, 1, 1, 2])[1]
    assert parse_boundary([0, 0, 1, 1])[1]
    poly, err = parse_boundary([0, 0, 1, 0, 1, 1])
    assert err is None and poly.shape == (3, 2)


def test_centre_far_from_edges_is_inside_by_the_distance():
    # yaw 0: nearest edge is y = -1.5; footprint low side at y - HW
    assert math.isclose(gap(5.0, -0.5, 0.0), 1.0 - HW, abs_tol=1e-9)
    assert math.isclose(gap(0.0, 0.0, 0.0), 1.0 - HL, abs_tol=1e-9)                # x edge (0.523) is nearer than y (1.13)


def test_rotated_footprint_uses_corner_distance():
    th = math.pi / 2                                      # long axis along y: reaches y +- HL
    assert math.isclose(gap(5.0, 0.0, th), 1.5 - HL, abs_tol=1e-9)
    th = math.radians(30)
    ext = abs(math.sin(th)) * HL + abs(math.cos(th)) * HW
    assert math.isclose(gap(5.0, 0.0, th), 1.5 - ext, abs_tol=1e-9)


def test_touching_and_crossing_edge_are_not_positive():
    assert gap(5.0, -1.5 + HW, 0.0) < 1e-6                   # footprint side exactly on the edge
    assert gap(5.0, -1.4, 0.0) < 0.0                           # straddles the edge, centre inside
    assert gap(5.0, -1.5, 0.0) < 0.0


def test_outside_is_negative_even_when_far():
    assert gap(5.0, -3.0, 0.0) < 0.0
    assert gap(20.0, 0.0, 0.0) < 0.0
    assert gap(5.0, -3.0, 0.0) <= -(1.5 - HW) + 1e-9          # distance beyond the edge counts


def test_edge_through_a_thin_wedge_is_detected():
    # a long thin polygon whose edge crosses the footprint with no vertex or corner near it
    thin = np.array([[-5.0, -0.05], [5.0, -0.05], [5.0, 0.05], [-5.0, 0.05]])
    assert gap(0.0, 0.0, 0.0, thin) < 0.0


def test_non_convex_polygon_notch():
    ell = np.array([[0, 0], [10, 0], [10, 4], [4, 4], [4, 10], [0, 10]], dtype=float)   # L shape
    assert gap(2.0, 2.0, 0.0, ell) > 0.0
    assert gap(7.0, 7.0, 0.0, ell) < 0.0                      # in the notch
    assert gap(7.0, 2.0, 0.0, ell) > 0.0
    # footprint near the inner corner (4, 4): clear by the distance to it
    g = gap(6.0, 2.0, 0.0, ell)                               # rect x 5.523..6.477, y 1.634..2.366: edge y = 4 is 1.634 away
    assert math.isclose(g, 4.0 - (2.0 + HW), abs_tol=1e-9)


def test_vectorised_matches_scalar():
    rng = np.random.default_rng(1)
    x, y, th = rng.uniform(-2, 16, 50), rng.uniform(-3, 3, 50), rng.uniform(-3.2, 3.2, 50)
    vec = footprint_polygon_gap(BOX, x, y, th, HL, HW)
    for i in range(50):
        assert math.isclose(vec[i], gap(x[i], y[i], th[i]), abs_tol=1e-12)


def test_matches_brute_force_corner_sampling():
    # inside <=> all corners inside; for an axis-aligned box the gap is the min over the four sides of the corner distances
    rng = np.random.default_rng(2)
    for _ in range(200):
        x, y, th = rng.uniform(-0.5, 14.5), rng.uniform(-1.4, 1.4), rng.uniform(-3.2, 3.2)
        c, s = math.cos(th), math.sin(th)
        corners = [(x + c * lx - s * ly, y + s * lx + c * ly) for lx in (-HL, HL) for ly in (-HW, HW)]
        want = min(min(px + 1.0, 15.0 - px, py + 1.5, 1.5 - py) for px, py in corners)
        if want > 1e-6:
            assert math.isclose(gap(x, y, th), want, abs_tol=1e-9)
        else:
            assert gap(x, y, th) <= 0.0                       # crossing: only the sign is defined
