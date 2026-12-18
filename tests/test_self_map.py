"""Self-mapping LiDAR landmarks (igvc_localization/self_map.py): synthetic corridor with posts, rover driving with injected
odometry drift. Pure functions, no ROS."""
import math
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_localization import scan_match as sm  # noqa: E402
from igvc_localization.fix_gate import FixGate  # noqa: E402
from igvc_localization.self_map import SelfMap, extract_features  # noqa: E402

LIDAR_X = 0.28
N_BEAMS, A0, AINC = 360, -math.pi, 2 * math.pi / 360
MATCH_KW = dict(search_m=1.0, gate_m=0.15, min_inliers=15, max_rms=0.06, min_eig=8.0, pole_min_features=3, pole_min_inliers=6,
                pole_min_eig=1.5, ambig_ratio=0.8, one_axis_max_offset_m=0.6, one_axis_min_eig=40.0)


def corridor(length=40.0, half_w=1.0, posts=()):
    """True world: two walls (as raycast segments) and posts [(x, y, r)]."""
    walls = [((-5.0, half_w), (length, half_w)), ((-5.0, -half_w), (length, -half_w))]
    return walls, list(posts)


def raycast(world, x, y, yaw, rng, noise=0.01, r_max=8.0):
    walls, posts = world
    ox, oy = x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw)
    out = np.full(N_BEAMS, np.inf)
    for i in range(N_BEAMS):
        a = yaw + A0 + i * AINC
        dx, dy = math.cos(a), math.sin(a)
        best = r_max
        for (x0, y0), (x1, y1) in walls:
            ex, ey = x1 - x0, y1 - y0
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((x0 - ox) * ey - (y0 - oy) * ex) / den
            u = ((x0 - ox) * dy - (y0 - oy) * dx) / den
            if 0.0 < t < best and 0.0 <= u <= 1.0:
                best = t
        for cx, cy, r in posts:
            fx, fy = ox - cx, oy - cy
            b = fx * dx + fy * dy
            c = fx * fx + fy * fy - r * r
            disc = b * b - c
            if disc >= 0.0:
                t = -b - math.sqrt(disc)
                if 0.15 < t < best:
                    best = t
        if best < r_max:
            out[i] = best + rng.normal(0.0, noise)
    return out


def drive(world, steps=150, step_m=0.2, scale_err=0.03, lat_err=0.01, use_map=True, seed=1, params=None, start_x=0.0, smap=None,
          fix_gain=0.5, turn_at=None, bias_x=0.0):
    """Rover drives +x along y=0 with a true heading (IMU). The odometry estimate drifts: forward scale error and a lateral creep.
    Returns (history of (true_x, true_y, est_x, est_y), SelfMap)."""
    rng = np.random.default_rng(seed)
    smap = smap or SelfMap(**(params or {}))
    gate = FixGate(max_jump_m=0.35, confirm_k=3, confirm_tol_m=0.25, max_step_m=0.25)
    tx, ty = start_x, 0.0
    ex, ey = start_x, 0.0
    hist = []
    n_fix = 0
    for k in range(steps):
        yaw = 0.0 if (turn_at is None or k < turn_at) else math.pi       # out, then back (the IMU heading is exact)
        sgn = math.cos(yaw)
        tx += sgn * step_m
        ex += sgn * step_m * (1.0 + scale_err) + bias_x
        ey += step_m * lat_err
        smap.add_travel(step_m)
        ranges = raycast(world, tx, ty, yaw, rng)
        pts = sm.scan_to_points(ranges, A0, AINC, (ex, ey, yaw), LIDAR_X)
        sensor = np.array([ex + LIDAR_X * sgn, ey])
        if use_map:
            r, acc, (dx, dy), _ = smap.step(0.5 * k, pts, sensor, yaw, ranges, A0, AINC, True, gate, fix_gain, MATCH_KW)
            if r is not None and r['ok'] and acc:
                ex, ey = ex + dx, ey + dy
                n_fix += 1
        hist.append((tx, ty, ex, ey))
    smap.n_fix = n_fix
    return np.array(hist), smap


POSTS = [(x, 0.6 if int(x / 1.5) % 2 == 0 else -0.6, 0.1) for x in np.arange(1.5, 40.0, 1.5)]      # 0.1 m radius posts / pylons every 1.5 m, alternating sides


def test_extract_wall_and_post():
    rng = np.random.default_rng(0)
    world = corridor(posts=[(1.5, 0.6, 0.05)])
    ranges = raycast(world, 0.0, 0.0, 0.0, rng)
    pts = sm.scan_to_points(ranges, A0, AINC, (0.0, 0.0, 0.0), LIDAR_X)
    sensor = np.array([LIDAR_X, 0.0])
    segs, circs = extract_features(pts, sensor)
    assert len(segs) >= 2
    for a, b in segs:                                   # outward normal (dy, -dx) faces the sensor, wall at y = +-1
        assert (sensor - a) @ np.array([(b - a)[1], -(b - a)[0]]) > 0
        assert abs(abs(a[1]) - 1.0) < 0.03 and abs(abs(b[1]) - 1.0) < 0.03
    assert any(np.hypot(c[0] - 1.5, c[1] - 0.6) < 0.1 for c, _ in circs)


def test_extract_corner_splits_into_two_segments():
    t = np.linspace(0, 1.5, 40)
    P = np.concatenate([np.stack([t, np.full(40, 1.0)], 1), np.stack([np.full(40, 1.5), 1.0 - t], 1)])
    segs, _ = extract_features(P, np.array([0.5, 0.0]))
    assert len(segs) == 2


def test_learned_map_converges_to_truth():
    world = corridor(posts=POSTS)
    _, smap = drive(world, steps=60, scale_err=0.0, lat_err=0.0)       # perfect odometry: the map should be the truth
    segs, circ = smap.confirmed_arrays()
    assert len(segs) >= 2 and len(circ) >= 3
    for s in segs:
        assert abs(abs(s[1]) - 1.0) < 0.03 and abs(abs(s[3]) - 1.0) < 0.03
    truth = np.array([[p[0], p[1]] for p in POSTS])
    errs = [np.hypot(*(truth - c[:2]).T).min() for c in circ]
    assert max(errs) < 0.12, errs


def pylon_field(n=45, seed=11):
    """Open yard: pylons (r 0.12) scattered irregularly on both sides of the driving line y = 0; no walls."""
    rg = np.random.default_rng(seed)
    pyl = []
    while len(pyl) < n:
        x, y = rg.uniform(-2, 16), rg.uniform(-5, 5)
        if abs(y) > 0.7 and all(math.hypot(x - a, y - b) > 1.0 for a, b, _ in pyl):
            pyl.append((float(x), float(y), 0.12))
    return [], pyl


def _err(h):
    return np.hypot(h[:, 2] - h[:, 0], h[:, 3] - h[:, 1])


def test_pylon_field_corrections_reduce_drift_both_axes():
    """Out 10 m and back with an odometry bias of 0.5 cm per step in x and a lateral creep: re-observing pylons first mapped
    early in the run bounds the error in BOTH axes."""
    world = pylon_field()
    kw = dict(steps=100, turn_at=50, scale_err=0.0, bias_x=0.005, lat_err=0.004)
    h_off, _ = drive(world, use_map=False, **kw)
    h_on, smap = drive(world, **kw)
    assert _err(h_off)[-1] > 0.45                              # uncorrected: 0.5 m x drift + 0.4 m creep after 20 m
    assert smap.n_fix > 20
    assert _err(h_on).max() < 0.12 and _err(h_on)[-1] < 0.25 * _err(h_off)[-1]
    # the learned map matches the truth (it was built with a small, bounded drift)
    _, circ = smap.confirmed_arrays()
    truth = np.array([[a, b] for a, b, _ in world[1]])
    errs = [np.hypot(*(truth - c[:2]).T).min() for c in circ]
    assert len(circ) >= 25 and np.percentile(errs, 90) < 0.12, (len(circ), errs)


def test_corridor_with_periodic_posts_never_makes_it_worse():
    """Walls + posts every 1.5 m: the existing ambiguity gate refuses most along-track fixes (the wall points score the same
    at every shift), so x stays as drifted; the lateral error is held by the walls. A correction must never ADD error."""
    world = corridor(posts=POSTS)
    kw = dict(steps=120, turn_at=60, scale_err=0.0, bias_x=0.005, lat_err=0.002)
    h_off, _ = drive(world, use_map=False, **kw)
    h_on, _ = drive(world, **kw)
    assert abs(h_on[-1, 3] - h_on[-1, 1]) < 0.5 * abs(h_off[-1, 3] - h_off[-1, 1])
    assert abs(h_on[-1, 2] - h_on[-1, 0]) <= abs(h_off[-1, 2] - h_off[-1, 0]) + 0.02
    assert _err(h_on).max() <= _err(h_off).max() + 0.02


def test_featureless_corridor_drive_holds_lateral_leaves_along_track():
    world = corridor(posts=[])
    kw = dict(steps=120, turn_at=None, scale_err=0.0, bias_x=0.003, lat_err=0.01)
    h_off, _ = drive(world, use_map=False, **kw)
    h_on, smap = drive(world, **kw)
    assert abs(h_off[-1, 3] - h_off[-1, 1]) > 0.2              # the lateral creep is real
    assert abs(h_on[-1, 3] - h_on[-1, 1]) < 0.05               # walls hold y
    assert abs((h_on[-1, 2] - h_on[-1, 0]) - (h_off[-1, 2] - h_off[-1, 0])) < 0.05     # x: untouched (nothing constrains it)


def test_featureless_corridor_corrects_lateral_not_along():
    world = corridor(posts=[])                                # walls only: nothing constrains x
    start_err = 0.0
    smap = SelfMap()
    # Phase 1: build the wall map with perfect odometry.
    drive(world, steps=40, scale_err=0.0, lat_err=0.0, smap=smap)
    assert len(smap.confirmed_arrays()[0]) >= 2
    # Phase 2: the estimate is wrong by 0.3 m in y and 0.5 m in x; one scan must fix y only.
    rng = np.random.default_rng(5)
    tx = 9.0
    ranges = raycast(world, tx, 0.0, 0.0, rng)
    ex, ey = tx + 0.5, 0.3
    pts = sm.scan_to_points(ranges, A0, AINC, (ex, ey, 0.0), LIDAR_X)
    gate = FixGate()
    r, acc, (dx, dy), _ = smap.step(100.0, pts, np.array([ex + LIDAR_X, ey]), 0.0, ranges, A0, AINC, True, gate, 1.0, MATCH_KW)
    assert r['ok'] and acc, r['reason']
    assert abs(r['delta'][1] + 0.3) < 0.03                    # lateral error removed
    assert abs(r['delta'][0]) < 0.05                          # along the corridor: not touched
    assert abs(ex + r['delta'][0] - tx) > 0.4 + start_err     # the along-track error is still there


def test_no_self_confirmation_in_same_scan():
    """The first scan can build features but cannot match anything; a feature is not matched before it is confirmed."""
    world = corridor(posts=POSTS)
    smap = SelfMap()
    rng = np.random.default_rng(2)
    ranges = raycast(world, 0.0, 0.0, 0.0, rng)
    pts = sm.scan_to_points(ranges, A0, AINC, (0.0, 0.0, 0.0), LIDAR_X)
    r, acc, _, _ = smap.step(0.0, pts, np.array([LIDAR_X, 0.0]), 0.0, ranges, A0, AINC, True, FixGate(), 0.5, MATCH_KW)
    assert r is None                                          # empty confirmed map: nothing to match against
    assert len(smap.feats) > 0 and smap.counts()[:2] == (0, 0)
    for _ in range(20):                                       # standing still: many sightings, but no spread
        smap.step(1.0, pts, np.array([LIDAR_X, 0.0]), 0.0, ranges, A0, AINC, True, FixGate(), 0.5, MATCH_KW)
    assert smap.counts()[:2] == (0, 0)


def test_no_building_after_drift_budget():
    world = corridor(posts=POSTS)
    smap = SelfMap(build_max_travel_m=0.5)
    smap.add_travel(10.0)                                     # drifted far since the last verified pose
    rng = np.random.default_rng(2)
    ranges = raycast(world, 0.0, 0.0, 0.0, rng)
    pts = sm.scan_to_points(ranges, A0, AINC, (0.0, 0.0, 0.0), LIDAR_X)
    smap.step(0.0, pts, np.array([LIDAR_X, 0.0]), 0.0, ranges, A0, AINC, True, FixGate(), 0.5, MATCH_KW)
    assert len(smap.feats) == 0
    smap2 = SelfMap()
    smap2.step(0.0, pts, np.array([LIDAR_X, 0.0]), 0.0, ranges, A0, AINC, False, FixGate(), 0.5, MATCH_KW)   # slipping: build_ok False
    assert len(smap2.feats) == 0


def test_moved_object_is_dropped():
    """A confirmed pylon is carried away between the way out and the way back: it is dropped, the others stay."""
    world = pylon_field()
    smap = SelfMap()
    drive(world, steps=35, scale_err=0.0, lat_err=0.0, smap=smap)                 # out: 0 -> 7 m
    cand = [p for p in world[1] if 2.5 < p[0] < 4.5 and 1.0 < abs(p[1]) < 3.0]
    assert cand
    gone = cand[0]
    near = lambda f, p: f['kind'] == 'c' and math.hypot(f['c'][0] - p[0], f['c'][1] - p[1]) < 0.15       # noqa: E731
    assert any(near(f, gone) and smap.confirmed(f) for f in smap.feats)
    n_before = smap.counts()[1]
    world2 = ([], [p for p in world[1] if p != gone])
    drive(world2, steps=35, scale_err=0.0, lat_err=0.0, smap=smap, start_x=7.0, turn_at=0)   # back, heading pi
    assert not any(near(f, gone) for f in smap.feats)
    assert smap.counts()[1] >= n_before - 4                                        # only the moved one (and a few edge cases) went


def test_map_cap():
    smap = SelfMap(max_features=5)
    for i in range(12):
        smap.feats.append(dict(kind='c', c=np.array([float(i), 0.0]), r=0.06, n=1 + i, obs=[], miss=0, fixed=False))
    smap._update(np.zeros((0, 2)), np.zeros(2), 0.0, np.full(10, np.inf), -1.0, 0.2, False, False)
    assert len(smap.feats) == 5 and min(f['n'] for f in smap.feats) == 8        # the weakest went first


def test_save_roundtrip_in_landmark_map_format(tmp_path):
    world = corridor(posts=POSTS)
    _, smap = drive(world, steps=60, scale_err=0.0, lat_err=0.0)
    path = smap.save(str(tmp_path / 'maps'))
    assert os.path.basename(path).startswith('landmarks_') and path.endswith('.yaml')
    data = yaml.safe_load(open(path))
    assert set(data) == {'segments', 'circles'}
    segs, circ = sm.load_map(path)                            # the existing loader reads it
    assert segs.shape[1] == 4 and circ.shape[1] == 3 and len(segs) >= 2 and len(circ) >= 3
    assert SelfMap().save(str(tmp_path / 'none')) == ''       # nothing confirmed: no file


def test_seed_features_are_fixed():
    smap = SelfMap()
    smap.seed(np.array([[0.0, 1.0, 5.0, 1.0]]), np.array([[2.0, 0.0, 0.1]]))
    s, c = smap.confirmed_arrays()
    assert len(s) == 1 and len(c) == 1
    assert smap.learned_dict() == dict(segments=[], circles=[])    # seeded features are not re-saved
