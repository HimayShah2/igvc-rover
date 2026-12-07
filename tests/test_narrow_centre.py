"""Sensor-measured centring and guard for narrow surfaces (igvc_planning/narrow_centre.py): pure logic, no ROS."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.narrow_centre import (BackoffGuard, LineShift, guard_hit, measure_offset, shift_from_measure,  # noqa: E402
                                         shift_line)


def curbs(left_q, right_q, u0=0.3, u1=1.8, n=12):
    """Synthetic curb returns in a frame where the line runs along +x: left edge at y = left_q, right edge at y = -right_q."""
    u = np.linspace(u0, u1, n)
    return np.vstack([np.stack([u, np.full(n, left_q)], 1), np.stack([u, np.full(n, -right_q)], 1)])


def test_centred_rover_measures_zero():
    off, nl, nr, width = measure_offset(curbs(0.6, 0.6), 0.0, 0.6)
    assert abs(off) < 1e-9 and nl == nr == 12 and abs(width - 1.2) < 1e-9


def test_rover_right_of_centre_sees_centre_on_the_left():
    # rover 0.29 m right of the centre: the left curb is 0.89 m away, the right one 0.31 m
    off, *_ = measure_offset(curbs(0.89, 0.31), 0.0, 0.6)
    assert abs(off - 0.29) < 1e-9
    assert abs(shift_from_measure(map_cross=0.0, offset=off) - 0.29) < 1e-9     # the map line is 0.29 m too far right: shift it left


def test_line_direction_is_respected():
    th = math.radians(20.0)
    P = curbs(0.7, 0.5)
    c, s = math.cos(th), math.sin(th)
    R = np.stack([P[:, 0] * c - P[:, 1] * s, P[:, 0] * s + P[:, 1] * c], 1)       # rover yawed -20 deg to the line
    off, *_ = measure_offset(R, th, 0.6)
    assert abs(off - 0.1) < 1e-9


def test_single_side_uses_expected_half_gap_and_can_be_disabled():
    P = curbs(0.6, 0.6)[:12]                                                       # left curb only
    off, nl, nr, _ = measure_offset(P, 0.0, 0.6)
    assert abs(off) < 1e-9 and nr == 0
    assert measure_offset(P, 0.0, 0.6, single_side=False) is None
    assert measure_offset(P[:6], 0.0, 0.6) is None                                 # too few returns for a one-sided fit (tunnel wall start)
    off, *_ = measure_offset(curbs(0.9, 0.6)[:12], 0.0, 0.6)
    assert abs(off - 0.3) < 1e-9


def test_wrong_gap_or_a_post_is_no_measurement():
    assert measure_offset(curbs(0.95, 0.9), 0.0, 0.6) is None                      # 1.85 m gap: not the bridge
    post = np.array([[0.8, 0.6], [0.81, 0.6], [0.82, 0.61], [0.83, 0.6], [0.8, 0.62]])
    assert measure_offset(post, 0.0, 0.6) is None                                 # no spread along the line: a post
    assert measure_offset(np.zeros((0, 2)), 0.0, 0.6) is None
    way_ahead = curbs(0.6, 0.6, u0=2.5, u1=3.5)
    assert measure_offset(way_ahead, 0.0, 0.6) is None


def test_fallback_to_map_line():
    ls = LineShift(alpha=0.5, hold_s=2.0, max_shift=0.4)
    assert ls.update(0.0, None) == (0.0, 'map')
    s, st = ls.update(1.0, 0.29)
    assert st == 'measured' and abs(s - 0.29) < 1e-9
    s, st = ls.update(1.2, 0.20)
    assert abs(s - 0.245) < 1e-9
    s, st = ls.update(2.5, None)
    assert st == 'held' and abs(s - 0.245) < 1e-9
    assert ls.update(4.0, None) == (0.0, 'map')                                    # lost for > hold_s: the map line again
    assert ls.update(5.0, 0.9)[0] == 0.4                                           # clamped


def test_shift_line_moves_sideways():
    a, b = shift_line((0.0, 0.0), (2.0, 0.0), 0.3)
    assert a == (0.0, 0.3) and b == (2.0, 0.3)
    a, b = shift_line((0.0, 0.0), (0.0, 2.0), 0.3)
    assert abs(a[0] + 0.3) < 1e-12 and abs(b[0] + 0.3) < 1e-12                       # left of +y is -x


def test_guard_hit_in_footprint_only():
    hw, fx = 0.3665, 0.477
    assert guard_hit(np.array([[fx + 0.1, 0.0]]), hw, fx, 0.03, 0.6) - 0.1 < 1e-9
    assert guard_hit(np.array([[fx + 0.1, 0.5]]), hw, fx, 0.03, 0.6) is None      # a curb beside the body is not ahead
    assert guard_hit(np.array([[fx + 0.9, 0.0]]), hw, fx, 0.03, 0.6) is None
    assert guard_hit(np.zeros((0, 2)), hw, fx, 0.03, 0.6) is None


def test_backoff_retry_then_hold():
    g = BackoffGuard(stop_m=0.15, back_m=0.2, back_v=0.1, max_retries=2, settle_s=1.0, exhaust_hold_s=5.0)
    t = 0.0
    assert g.step(t, None) == ('go', None)
    assert g.step(t, 0.05) == ('back', -0.1)
    acts = []
    for _ in range(40):
        t += 0.1
        acts.append(g.step(t, 0.05)[0])
    assert acts[0] == 'back' and 'retry' in acts                                   # backs 0.2 m (2 s), then settles
    assert g.retries == 2 or g.exhausted or g.retries == 1
    # keep hitting: after max_retries the guard holds the stop and never goes forward
    seen = set()
    for _ in range(200):
        t += 0.1
        seen.add(g.step(t, 0.05)[0])
        if g.exhausted:
            break
    assert g.exhausted
    for _ in range(30):
        t += 0.1
        assert g.step(t, 0.05)[0] == 'stop'
    g.reset()
    assert g.step(t, None) == ('go', None)
