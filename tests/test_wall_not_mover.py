"""A detection on a long straight wall is not a mover; a barrel, a box or a person beside a wall still is."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.mover_model import on_straight_wall  # noqa: E402

RNG = np.random.default_rng(5)


def wall(y, x0, x1, step=0.03):
    xs = np.arange(x0, x1, step)
    return np.stack([xs, np.full_like(xs, y)], 1) + RNG.normal(0, 0.008, (len(xs), 2))


def arc(cx, cy, r, a0=-1.2, a1=1.2, k=12):
    """near side (towards the origin) of a cylinder"""
    b = np.arctan2(-cy, -cx)
    a = b + np.linspace(a0, a1, k)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)


def test_tunnel_wall_piece_is_a_wall():
    P = np.concatenate([wall(0.61, 0.3, 3.0), wall(-0.61, 0.3, 3.0)])
    assert on_straight_wall(P, 1.5, 0.61)
    assert on_straight_wall(P, 2.4, -0.61)


def test_barrel_is_not_a_wall():
    P = arc(2.0, 0.0, 0.25)
    assert not on_straight_wall(P, 2.0 - 0.15, 0.0)


def test_box_face_alone_is_not_a_wall():
    P = wall(0.0, 1.8, 2.3)[:, ::-1] + np.array([2.0, -2.05])     # a 0.5 m box face across the view at x 2.0
    assert not on_straight_wall(P, 2.0, 0.0)


def test_person_beside_a_wall_is_not_a_wall():
    P = np.concatenate([wall(1.2, 0.3, 4.0), arc(2.0, 0.6, 0.2)])
    assert not on_straight_wall(P, 2.0 - 0.12, 0.6)


# --- sparse scans: 178 beams over 160 deg (0.9 deg, 80 % of the RPLIDAR C1 resolution) ---
import math  # noqa: E402
from igvc_planning.mover_model import ray_state  # noqa: E402

A0, N = -1.39626, 178
INC = 2 * 1.39626 / (N - 1)
ANG = A0 + INC * np.arange(N)


def _wall_ranges(wy):
    s = np.sin(ANG)
    r = np.where(s > 0.02, wy / np.maximum(s, 1e-9), np.inf)
    return np.where(r > 12.0, np.inf, r)


def _wall_points(wy):
    r = _wall_ranges(wy)
    ok = np.isfinite(r)
    return np.stack([r[ok] * np.cos(ANG[ok]), r[ok] * np.sin(ANG[ok])], axis=1)


def test_far_shallow_wall_is_a_wall():
    P = _wall_points(0.62)                      # tunnel wall 0.62 m beside the LiDAR, seen 3-3.6 m ahead
    for cx in (3.0, 3.6):
        assert on_straight_wall(P, cx, 0.62)


def test_spot_on_sparse_wall_is_never_through():
    r = _wall_ranges(0.62)
    for x in (2.0, 3.0, 3.6, 4.5, 6.0):
        assert ray_state(r, A0, INC, math.atan2(0.62, x), math.hypot(x, 0.62)) == 'hit'


def test_spot_a_person_left_is_through_and_spot_behind_wall_is_blocked():
    r = _wall_ranges(0.62)
    assert ray_state(r, A0, INC, math.atan2(0.32, 3.0), math.hypot(3.0, 0.32)) == 'through'
    assert ray_state(r, A0, INC, math.atan2(0.9, 3.0), math.hypot(3.0, 0.9)) == 'blocked'
    assert ray_state(r, A0, INC, 1.6, 2.0) == 'unseen'
