"""LiDAR static-landmark position fix (igvc_localization/scan_match.py): translation only, constrained directions only."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_localization import scan_match as sm  # noqa: E402

MAP = os.path.join(os.path.dirname(__file__), 'data', 'sim_arena_landmark_map.yaml')   # SIM arena map kept as a TEST fixture only; the real config/landmark_map.yaml is an empty template
SEGS, CIRC = sm.load_map(MAP)
RNG = np.random.default_rng(3)


def tunnel_points(x0=25.0, x1=28.5, n=60, noise=0.01):
    """True scan points on the two inner tunnel faces (y = -1.99 and -3.21), as seen from inside."""
    xs = np.linspace(x0, x1, n)
    pts = np.concatenate([np.stack([xs, np.full(n, -1.99)], 1), np.stack([xs, np.full(n, -3.21)], 1)])
    return pts + RNG.normal(0, noise, pts.shape)


def pole_points(cx, cy, r, sensor, k=4):
    """Points on the near side of a pole, seen from sensor."""
    b = np.arctan2(sensor[1] - cy, sensor[0] - cx)
    a = b + np.linspace(-0.6, 0.6, k)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)


def test_tunnel_fixes_lateral_only():
    true_pts = tunnel_points()
    err = np.array([0.7, 0.35])                     # estimate is 0.7 m ahead and 0.35 m left of the truth
    pts = true_pts + err                            # the scan placed with the wrong pose
    sensor = np.array([24.5, -2.6]) + err
    r = sm.match(pts, SEGS, CIRC, sensor=sensor)
    assert r['ok'], r['reason']
    assert abs(r['delta'][1] + 0.35) < 0.03         # lateral error removed
    assert abs(r['delta'][0]) < 0.05                # along the tunnel: not constrained, not touched


def test_tunnel_does_not_lock_on_outer_face():
    pts = tunnel_points() + np.array([0.0, -0.17])   # 0.17 m off: the outer face of the left wall is 0.15 m away
    r = sm.match(pts, SEGS, CIRC, sensor=np.array([24.5, -2.77]))
    assert r['ok'], r['reason']
    assert abs(r['delta'][1] - 0.17) < 0.03


def test_parking_pylons_fix_both_axes():
    sensor_true = np.array([39.5, -5.0])
    pts = np.concatenate([np.repeat(pole_points(cx, cy, 0.04, sensor_true, 3), 1, axis=0)
                          for cx, cy, _ in CIRC if cx > 40 and cy < -4])
    err = np.array([-0.5, 0.4])
    r = sm.match(pts + err, SEGS, CIRC, sensor=sensor_true + err)          # node defaults: pole mode
    assert r['ok'], r['reason']
    assert np.allclose(r['delta'], -err, atol=0.04)


def test_large_ramp_foot_error_is_caught_by_coarse_search():
    err = np.array([0.0, 1.5])                       # e00: 1.7 m lateral error at the ramp foot, tunnel walls next
    pts = tunnel_points() + err
    r = sm.match(pts, SEGS, CIRC, sensor=np.array([24.5, -2.6]) + err)
    assert r['ok'], r['reason']
    assert abs(r['delta'][1] + 1.5) < 0.05


def test_no_landmarks_no_fix():
    pts = RNG.uniform([10, -2], [12, 2], (80, 2))     # cones / clutter only
    r = sm.match(pts, SEGS, CIRC, sensor=np.array([9.0, 0.0]))
    assert not r['ok']


def test_scan_to_points_frame():
    pts = sm.scan_to_points([1.0, 1.0], -np.pi / 2, np.pi / 2, (2.0, 3.0, np.pi / 2), lidar_x=0.425)
    assert np.allclose(pts, [[3.0, 3.425], [2.0, 4.425]], atol=1e-9)    # right of the lidar, then straight ahead (heading +y)


def test_pole_mode_rejects_a_large_noisy_alias():
    """S9 e00 2026-12-03: 8 clutter points lined up with three distant posts at +1.73 m (rms 0.06) while the estimate was right to 0.04 m.
    The posts are the trio at x 45.5 / 48.5; the scan was placed with the pose 1.73 m off and carries 4.5 cm of noise."""
    sensor_true = np.array([43.0, 0.0])
    rng = np.random.default_rng(11)
    trio = [(45.5, 0.66), (45.5, -0.66), (48.5, 0.66)]
    pts = np.concatenate([pole_points(cx, cy, 0.04, sensor_true, 3) for cx, cy in trio])
    pts = pts + np.array([-1.73, 0.0]) + rng.normal(0, 0.045, pts.shape)
    r = sm.match(pts, SEGS, CIRC, sensor=sensor_true + np.array([-1.73, 0.0]), pole_min_features=3)
    loose = sm.match(pts, SEGS, CIRC, sensor=sensor_true + np.array([-1.73, 0.0]), pole_max_rms=1.0, pole_max_offset_m=9.0)
    assert loose['ok'] and np.hypot(*loose['delta']) > 0.8, 'the case must be a fix the old gates accepted'
    assert not r['ok'], r


def test_few_wall_points_get_the_strict_limits_too():
    """S9 e00 2026-12-03 17:15: a 6-point fix mostly on WALL faces (not posts) was accepted with rms 0.058 and offset +1.71 m.
    Every fix on fewer than min_inliers points gets the strict rms / offset limits, whatever features the points lie on."""
    rng = np.random.default_rng(2)
    sensor = np.array([27.0, 3.0])
    pts = np.array([[29.25, 4.05], [29.25, 4.12], [29.25, 4.18], [29.6, 4.0], [30.0, 4.0], [30.4, 4.0], [28.0, 4.1]])
    pts = pts + np.array([-1.0, 0.0]) + rng.normal(0, 0.045, pts.shape)
    loose = sm.match(pts, SEGS, CIRC, sensor=sensor + np.array([-1.0, 0.0]), pole_max_rms=1.0, pole_max_offset_m=9.0)
    assert loose['ok'], 'the case must be a fix the loose limits accept'
    r = sm.match(pts, SEGS, CIRC, sensor=sensor + np.array([-1.0, 0.0]))
    assert not r['ok'] and 'few-point' in r['reason'], r


# ---- fix gate and degeneracy (2026-12-07, PoC maps 3 and 6) ----
from igvc_localization.fix_gate import FixGate  # noqa: E402


def test_gate_small_fix_accepted():
    g = FixGate()
    ok, a, _ = g.evaluate(0.0, (0.1, -0.05), 0.5)
    assert ok and abs(a[0] - 0.05) < 1e-9


def test_gate_jump_rejected_and_alias_sequence_rejected():
    g = FixGate()
    # the map 3 sequence: offsets shrink each scan (-2.21, -1.31, -0.77), no two agree
    for t, d in enumerate([(-2.21, -0.08), (-1.31, -0.03), (-0.77, -0.11)]):
        ok, a, why = g.evaluate(t * 0.5, d, 0.5)
        assert not ok and a == (0.0, 0.0), why


def test_gate_consistent_sequence_accepted_gradually():
    g = FixGate()
    res = [g.evaluate(t * 0.5, (-1.2 + 0.02 * t, 0.0), 0.5) for t in range(3)]
    assert [r[0] for r in res] == [False, False, True]
    assert abs(res[2][1][0]) <= 0.25 + 1e-9 and res[2][1][0] < 0          # stepped, not snapped
    ok, a, _ = g.evaluate(1.6, (-1.2 + 0.25, 0.0), 0.5)                  # the remaining offset after one step
    assert ok and a[0] < 0


def test_degenerate_weak_one_wall_big_offset_rejected_strong_accepted():
    sensor = np.array([24.5, -2.6])
    big = np.array([0.0, 0.9])
    strong = tunnel_points()                                 # 120 wall points: eig well above 40
    weak = tunnel_points(n=6)[::2]                           # a few points on the walls only
    r = sm.match(strong + big, SEGS, CIRC, sensor=sensor + big)
    assert r['ok'], r['reason']                              # a long wall may correct big
    r = sm.match(strong + 0.3, SEGS, CIRC, sensor=sensor + 0.3)
    assert r['ok'], r['reason']                              # small: always
    r = sm.match(weak + big, SEGS, CIRC, sensor=sensor + big, min_inliers=3, min_eig=1.0, one_axis_min_eig=40.0)
    assert not r['ok'] and ('degenerate' in r['reason'] or 'ambiguous' in r['reason']), r
