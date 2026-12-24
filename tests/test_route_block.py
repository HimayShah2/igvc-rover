"""Block 5 (route_block.py): blocked-vs-gap decision with a mover exclusion, persistence/static gate, branch selection, grid fallback."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning import route_block as RB  # noqa: E402
from igvc_planning import grid_path  # noqa: E402

HALF = 0.88          # lane half width (1.76 m lane)
NEED = 2 * (RB.HALF_W + RB.MARGIN)     # 0.85 m with the 0.71 m footprint (robot_geometry.yaml): the gap the footprint + margin needs


def wall(x, y0, y1, step=0.2, r=0.12):
    """A barrier across the lane at x from y0 to y1, as LiDAR-like circles."""
    n = max(1, int(round(abs(y1 - y0) / step)))
    return [(x, y0 + (y1 - y0) * k / n, r) for k in range(n + 1)]


POLY = [(0.0, 0.0), (4.0, 0.0)]


def check(circles, half=HALF):
    return RB.corridor_check(POLY, circles, half)


def test_empty_lane_is_open():
    r = check([])
    assert r is not None and not r['blocked']


def test_full_barrier_is_blocked_and_located():
    r = check(wall(2.0, -1.0, 1.0))
    assert r['blocked']
    assert r['barrier'] is not None and abs(r['barrier'][0] - 2.0) < 0.3


@pytest.mark.parametrize('gap,blocked', [(0.60, True), (0.80, True), (1.00, False), (1.20, False)])
def test_gap_against_footprint_plus_margin(gap, blocked):
    """Barrier from the left lane edge leaving `gap` m (between the obstacle edge and the lane edge) on the right."""
    r_obs = 0.12
    edge = -HALF + gap               # obstacle surface on the right side of the barrier
    circ = wall(2.0, edge + r_obs, HALF + 0.2, r=r_obs)
    res = check(circ)
    assert res['blocked'] == blocked, (gap, NEED)


def test_chicane_with_staggered_gaps_stays_open():
    circ = wall(1.5, -HALF - 0.1, -0.2) + wall(3.0, 0.2, HALF + 0.1)        # 0.96 m gap on the left at x 1.5, on the right at x 3.0
    assert not check(circ)['blocked']


def test_obstacle_outside_the_corridor_does_not_block():
    assert not check(wall(2.0, 1.2, 3.0))['blocked']


def test_rover_cross_section_covered_is_unknown():
    assert check(wall(0.1, -1.0, 1.0)) is None


def test_corridor_ends_at_the_target_waypoint():
    wps = [(0.0, 0.0, 'A'), (3.0, 0.0, 'B'), (3.0, 3.0, 'C')]
    poly = RB.corridor_polyline((1.0, 0.1), wps, 1, lookahead_m=4.0)
    assert poly[0] == pytest.approx((1.0, 0.0)) and poly[-1] == pytest.approx((3.0, 0.0))
    # a wall beyond the corner (x 4, across y) is not on this leg
    assert not RB.corridor_check(poly, wall(4.0, -1.0, 1.0), HALF)['blocked']
    # lookahead cut
    poly = RB.corridor_polyline((0.0, 0.0), [(0.0, 0.0, 'A'), (10.0, 0.0, 'B')], 1, lookahead_m=4.0)
    assert poly[-1] == pytest.approx((4.0, 0.0))


def test_mover_exclusion_removes_tracked_obstacle():
    mover = [(2.0, 0.0, 0.3)]                       # a 0.6 m mover in the lane centre leaves 0.58 m each side: blocked
    assert check(mover)['blocked']
    kept = RB.exclude_movers(mover, [(2.05, 0.02)], 0.5)
    assert kept == [] and not check(kept)['blocked']
    assert RB.exclude_movers(mover, [(5.0, 3.0)], 0.5) == mover


def test_monitor_confirms_static_barrier_after_persistence():
    m = RB.BlockMonitor(persist_s=3.0, min_scans=5, static_m=0.4)
    res = dict(blocked=True, barrier=(2.0, 0.0), reach_s=1.5, length=4.0)
    states = [m.update(0.1 * k, res, True) for k in range(0, 35)]
    assert states[0] == 'suspect'
    assert 'confirmed' not in states[:29]
    assert states[-1] == 'confirmed'


def test_monitor_never_confirms_a_mover_crossing():
    """The barrier point moves with a mover at 0.4 m/s across the lane: the window restarts, no confirmation."""
    m = RB.BlockMonitor(persist_s=3.0, min_scans=5, static_m=0.4)
    for k in range(80):
        t = 0.1 * k
        y = -1.5 + 0.4 * t
        st = m.update(t, dict(blocked=True, barrier=(2.0, y), reach_s=1.5, length=4.0), True)
        assert st != 'confirmed'
    assert m.restarts >= 5


def test_monitor_clears_after_misses_and_ignores_unknown():
    m = RB.BlockMonitor(persist_s=1.0, min_scans=2, miss_max=2)
    b = dict(blocked=True, barrier=(2.0, 0.0), reach_s=1.0, length=4.0)
    o = dict(blocked=False, barrier=None, reach_s=4.0, length=4.0)
    m.update(0.0, b)
    assert m.update(0.1, None) == 'suspect'          # unknown keeps the window
    m.update(0.2, o); m.update(0.3, o)
    assert m.update(0.4, o) == 'clear'
    assert m.since is None


def test_memory_needs_two_hits_and_expires():
    mem = RB.BlockMemory(hold_s=1.0, min_hits=2)
    mem.add(0.0, [(2.0, 0.0, 0.1)])
    assert mem.circles(0.0) == []
    mem.add(0.1, [(2.05, 0.0, 0.1)])
    assert len(mem.circles(0.1)) == 1
    assert mem.circles(1.5) == []


ROUTE_WPS = [(2.0, 0.0, 'Main 1'), (5.0, 0.0, 'Main 2'), (10.0, 0.0, 'Main 3'), (11.2, 0.0, 'Task end dwell=2')]
ALTS = [dict(name='North bypass', alt_for='Main 2', waypoints=[[2.5, 2.5, 'Alt N1'], [6.0, 2.5, 'Alt N2'], [9.5, 2.5, 'Alt N3']]),
        dict(name='Long way', replaces=['Main 2'], rejoin='Task end dwell=2', waypoints=[[2.0, 6.0, 'Far 1'], [11.0, 6.0, 'Far 2']])]


def test_parse_alternates_default_rejoin_and_validation():
    alts = RB.parse_alternates(ALTS, [w[2] for w in ROUTE_WPS])
    assert alts[0].replaces == ['Main 2'] and alts[0].rejoin == 'Main 3'
    with pytest.raises(ValueError):
        RB.parse_alternates([dict(alt_for='Nope', waypoints=[[0, 0, 'x']])], [w[2] for w in ROUTE_WPS])
    with pytest.raises(ValueError):
        RB.parse_alternates([dict(alt_for='Main 2', rejoin='Main 1', waypoints=[[0, 0, 'x']])], [w[2] for w in ROUTE_WPS])
    with pytest.raises(ValueError):
        RB.parse_alternates([dict(alt_for='Main 2', waypoints=[[0, 0, 'Alt yaw=90']])], [w[2] for w in ROUTE_WPS])


def test_select_branch_takes_shortest_unused_and_splices():
    alts = RB.parse_alternates(ALTS, [w[2] for w in ROUTE_WPS])
    a = RB.select_branch(ROUTE_WPS, 1, alts, (4.0, 0.0))
    assert a.name == 'North bypass'
    new = RB.splice_branch(ROUTE_WPS, 1, a)
    assert [w[2] for w in new] == ['Main 1', 'Alt N1', 'Alt N2', 'Alt N3', 'Main 3', 'Task end dwell=2']
    b = RB.select_branch(ROUTE_WPS, 1, alts, (4.0, 0.0), used={'North bypass'})
    assert b.name == 'Long way'
    assert [w[2] for w in RB.splice_branch(ROUTE_WPS, 1, b)] == ['Main 1', 'Far 1', 'Far 2', 'Task end dwell=2']
    # the block is on the leg Main 2 -> Main 3 (Main 2 already reached): the same branch, inserted before the rejoin waypoint
    c = RB.select_branch(ROUTE_WPS, 2, alts, (4.7, 0.0))
    assert c.name == 'North bypass'
    assert [w[2] for w in RB.splice_branch(ROUTE_WPS, 2, c)] == ['Main 1', 'Main 2', 'Alt N1', 'Alt N2', 'Alt N3', 'Main 3', 'Task end dwell=2']
    assert RB.select_branch(ROUTE_WPS, 3, alts, (10.5, 0.0)) is None       # leg Main 3 -> Task end: no alternate covers it


def test_grid_route_goes_round_a_closed_lane_through_the_map():
    """No alternate: the widened grid finds the way over the venue map (north lane) round the barrier."""
    segs = [(-1, 1.0, 9.0, 1.0), (-1, -1.0, 12.0, -1.0), (-1, 3.5, 12, 3.5)]      # island wall top, lane bottom, map top
    circ = wall(6.0, -1.0, 1.0)
    route = RB.grid_route((4.0, 0.0), (10.5, 0.0), circ, segs)
    assert route is not None
    assert route[-1] == pytest.approx((10.5, 0.0), abs=0.15)
    assert max(p[1] for p in route) > 1.0                       # went round the island end
    assert RB.grid_route((4.0, 0.0), (10.5, 0.0), circ, segs + [(9.0, 1.0, 9.0, 3.5)]) is None   # sealed: no route


def test_plan_route_keeps_plan_behaviour():
    import numpy as np
    obs = np.array([[1.5, y] for y in np.arange(-1.0, 0.3, 0.05)])
    a = grid_path.plan(obs, (3.0, 0.0), 0.355, 0.07)
    r = grid_path.plan_route(obs, (3.0, 0.0), 0.355, 0.07, half_size=4.0)
    assert a is not None and r is not None
    pts, L = r
    assert pts[-1] == pytest.approx((3.05, 0.05), abs=0.11) and L == pytest.approx(a[1])


def test_monitor_point_set_gate_wide_barrier_view_changes_still_confirms():
    """A wide barrier: the frontier clusters change with the view (centroid jumps 0.5 m) but half of them stay put: confirmed."""
    m = RB.BlockMonitor(persist_s=3.0, min_scans=5, static_m=0.4)
    a = [(6.0, -0.8), (6.0, -0.4), (6.0, 0.0), (6.0, 0.4)]
    b = [(6.0, -0.4), (6.0, 0.0), (6.0, 0.4), (6.0, 0.8)]
    st = None
    for k in range(40):
        pts = a if k % 2 == 0 else b[2:]
        cx = sum(p[1] for p in pts) / len(pts)
        st = m.update(0.1 * k, dict(blocked=True, barrier=(6.0, cx), barrier_pts=pts, reach_s=1.0, length=4.0), True)
    assert st == 'confirmed'


def test_monitor_point_set_gate_rejects_a_crossing_mover():
    m = RB.BlockMonitor(persist_s=3.0, min_scans=5, static_m=0.4)
    for k in range(80):
        y = -1.5 + 0.04 * k
        pts = [(2.0, y - 0.1), (2.0, y + 0.1)]
        assert m.update(0.1 * k, dict(blocked=True, barrier=(2.0, y), barrier_pts=pts, reach_s=1.0, length=4.0), True) != 'confirmed'
