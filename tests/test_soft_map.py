"""Soft venue map (competition map 2026): the cost is bounded / monotonic / never a veto, the tilt gate, and every route waypoint reachable with the map on."""
import collections
import math
import os
import sys

import numpy as np
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_planning')]
from igvc_planning.soft_map import dist_to_segments, lidar_tilt_blocked, load_soft_map, segments_intersect, soft_map_penalty  # noqa: E402

MAP = os.path.join(ROOT, 'tools', 'real', 'routes', 'competition_2026_map.yaml')
ROUTE = os.path.join(ROOT, 'tools', 'real', 'routes', 'competition_2026_route.yaml')
HALF_W = 0.3665          # planner footprint half width (0.733 m)
ORIGIN = (1.5, 1.5)
STATIC_BOX = (8.0 - 1.5, 1.5 - 1.5, 0.3)   # centre x, y (route frame), half size 0.3 m (drawing 0.6 x 0.6)


def route():
    return [(float(w[0]), float(w[1]), str(w[2])) for w in yaml.safe_load(open(ROUTE))['waypoints']]


def test_penalty_zero_far_bounded_and_monotonic():
    segs = np.array([[0.0, 0.0, 4.0, 0.0]])
    rng = 0.3
    vals = []
    for y in (2.0, 1.0, 0.7, 0.6, 0.5, 0.45, 0.4, 0.3, 0.0, -0.2):
        vals.append(soft_map_penalty(np.array([2.0]), np.array([y]), segs, HALF_W, rng))
    assert vals[0] == 0.0 and vals[1] == 0.0                 # far from the wall: no cost
    assert all(0.0 <= v <= 1.0 for v in vals)                # bounded
    assert all(b >= a - 1e-12 for a, b in zip(vals[:-2], vals[1:-1]))   # monotonic as the body approaches the wall
    assert vals[-2] == 1.0                                   # touching = the maximum, still finite: it is a cost, not a veto


def test_penalty_empty_or_off_is_zero():
    assert soft_map_penalty([1.0], [1.0], None, HALF_W, 0.3) == 0.0
    assert soft_map_penalty([1.0], [1.0], np.zeros((0, 4)), HALF_W, 0.3) == 0.0
    assert soft_map_penalty([1.0], [1.0], np.array([[0, 0, 1, 0.0]]), HALF_W, 0.0) == 0.0


def test_planner_weight_is_below_the_lidar_clearance_term():
    src = open(os.path.join(ROOT, 'src', 'igvc_planning', 'igvc_planning', 'local_planner_node.py')).read()
    assert "declare_parameter('soft_map_w', 0.25)" in src      # the LiDAR near-clearance term in the score is 0.7 (+ far_clear_w)
    assert 'soft_map_penalty' in src and 'bad = bad' in src
    # the soft term is a score subtraction only: it must not appear in a cut ('bad') expression
    for line in src.splitlines():
        if 'soft_map_penalty' in line and not line.startswith('from'):
            assert 'bad' not in line and 'score -=' in line


def test_tilt_gate():
    lim = math.radians(2.5)
    assert not lidar_tilt_blocked(math.radians(2.4), 0.0, lim)
    assert lidar_tilt_blocked(math.radians(2.6), 0.0, lim)
    assert lidar_tilt_blocked(-math.radians(3.0), 0.0, lim)       # nose UP too (the old range gate is nose-down only)
    assert lidar_tilt_blocked(0.0, math.radians(3.0), lim)        # roll (uneven blocks rock the rover sideways)
    assert not lidar_tilt_blocked(1.0, 1.0, 0.0)                  # limit 0 = gate off


def test_map_loads_in_the_route_frame_and_has_no_static_box():
    m = load_soft_map(MAP)
    b = np.array(m['boundary']).reshape(-1, 2)
    assert b[:, 0].min() == -ORIGIN[0] and b[:, 0].max() == 12.0 - ORIGIN[0] and b[:, 1].max() == 8.0 - ORIGIN[1]
    cx, cy, h = STATIC_BOX
    d = dist_to_segments(np.array([cx]), np.array([cy]), m['segments'])[0]
    assert d > 1.0, f'a soft segment {d:.2f} m from the static box: the box must be found by LiDAR / ultrasonics, and its detour lane stays open'
    # the detour lane beside the box (0.5 m above and below it) has no soft wall within the body width on either side
    for x in np.arange(cx - 0.9, cx + 0.95, 0.1):
        for y in (cy + h + 0.5, cy - h - 0.5):      # both sides of the box
            assert dist_to_segments(np.array([x]), np.array([y]), m['segments'])[0] > HALF_W + 0.2, (x, y)


def test_route_legs_cross_no_soft_wall_and_stay_inside_the_field():
    m = load_soft_map(MAP)
    pts = [(0.0, 0.0)] + [(x, y) for x, y, _ in route()]
    b = np.array(m['boundary']).reshape(-1, 2)
    for x, y in pts:
        assert b[:, 0].min() + 0.5 < x < b[:, 0].max() - 0.5 and b[:, 1].min() + 0.5 < y < b[:, 1].max() - 0.5, (x, y)
    for a, c in zip(pts[:-1], pts[1:]):
        for s in m['segments']:
            assert not segments_intersect(a, c, (s[0], s[1]), (s[2], s[3])), f'route leg {a}->{c} crosses soft wall {list(s)}: add an opening'


def test_every_waypoint_reachable_with_the_soft_map_on():
    """Grid search (0.1 m cells) for a rover of half width HALF_W + 0.05: soft walls are treated as IMPOSSIBLE here (the worst case, harsher than the
    real soft cost), the static box and the outside of the field also. Every waypoint must still be reachable from the start in order."""
    m = load_soft_map(MAP)
    b = np.array(m['boundary']).reshape(-1, 2)
    res, infl = 0.1, HALF_W + 0.05
    xs = np.arange(b[:, 0].min(), b[:, 0].max() + 1e-9, res)
    ys = np.arange(b[:, 1].min(), b[:, 1].max() + 1e-9, res)
    X, Y = np.meshgrid(xs, ys, indexing='ij')
    dist = dist_to_segments(X.ravel(), Y.ravel(), m['segments']).reshape(X.shape)
    cx, cy, h = STATIC_BOX
    box = (np.abs(X - cx) < h + infl) & (np.abs(Y - cy) < h + infl)
    free = (dist > infl) & ~box
    # the start is INSIDE the start box and the finish inside the park box, both next to their own walls: only the cell grid matters
    def cell(p):
        return (int(round((p[0] - xs[0]) / res)), int(round((p[1] - ys[0]) / res)))
    pts = [(0.0, 0.0)] + [(x, y) for x, y, _ in route()]
    for a, c in zip(pts[:-1], pts[1:]):
        s, t = cell(a), cell(c)
        assert free[s] and free[t], f'waypoint {a if not free[s] else c} sits in a blocked cell (inside a soft wall margin)'
        seen, q = {s}, collections.deque([s])
        while q and t not in seen:
            i, j = q.popleft()
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                n = (i + di, j + dj)
                if 0 <= n[0] < free.shape[0] and 0 <= n[1] < free.shape[1] and free[n] and n not in seen:
                    seen.add(n)
                    q.append(n)
        assert t in seen, f'{c} is not reachable from {a} with the soft map treated as walls'


def test_empty_map_file_turns_soft_map_and_boundary_off():
    from igvc_planning.soft_map import load_optional_map
    for off in ('', '   ', None, 'none', 'OFF'):
        segs, bnd = load_optional_map(off)
        assert segs is None and bnd == []                  # no soft walls, no boundary: the planner runs on waypoints + LiDAR + ultrasonics
    segs, bnd = load_optional_map(MAP)
    assert segs is not None and len(segs) > 0 and len(bnd) == 8
    # with no soft map the score term is skipped: the penalty of segs=None is 0 and the node only applies it when soft_segs is not None
    src = open(os.path.join(ROOT, 'src', 'igvc_planning', 'igvc_planning', 'local_planner_node.py')).read()
    assert 'if self.soft_segs is not None and pose is not None' in src and 'self.soft_segs = None' in src


def test_start_offset_args_reach_the_pose_estimator():
    launch = open(os.path.join(ROOT, 'src', 'igvc_bringup', 'launch', 'rover_bringup.launch.py')).read()
    est = open(os.path.join(ROOT, 'src', 'igvc_localization', 'igvc_localization', 'pose_estimator_node.py')).read()
    for n in ('start_x', 'start_y', 'start_yaw'):
        assert f"'{n}'" in launch
    assert "declare_parameter('start_x', 0.0)" in est and "self.x = float(self.get_parameter('start_x').value)" in est


def test_scan_alive_counts_tilt_gated_scans():
    from igvc_planning.soft_map import scan_alive
    assert not scan_alive(10.0, None, None, 0.6)                    # never a scan
    assert scan_alive(10.0, 9.8, None, 0.6)
    assert not scan_alive(10.0, 9.0, None, 0.6)                     # last used scan too old
    assert scan_alive(10.0, 9.0, 9.9, 0.6)                          # but a tilt-gated scan arrived 0.1 s ago: LiDAR alive, keep driving (blind on the slope)
    assert not scan_alive(10.0, 9.0, 9.2, 0.6)                      # the LiDAR itself is silent
