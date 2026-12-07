"""Narrow-surface mode (bridge / ramp): geometry of the line tracker and the zone tests."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.local_planner_node import narrow_line_cmd, parse_rects, rect_distance, segment_hits_rect  # noqa: E402

A, B = (13.4, -2.5), (19.5, -2.5)          # line along +x


def cmd(x, y, yaw, **kw):
    return narrow_line_cmd(x, y, yaw, A[0], A[1], B[0], B[1], **kw)


def test_on_line_straight():
    v, w, cross, herr = cmd(15.0, -2.5, 0.0)
    assert abs(w) < 1e-9 and abs(cross) < 1e-9 and abs(herr) < 1e-9 and 0.2 <= v <= 0.25


def test_offset_right_steers_left_and_back():
    v, w, cross, herr = cmd(15.0, -2.75, 0.0)           # 0.25 m right of the line (y lower), heading along the line
    assert cross == -0.25 + 0.0 and w > 0.0              # + w = left (REP 103)
    v2, w2, c2, _ = cmd(15.0, -2.25, 0.0)
    assert c2 > 0.0 and w2 < 0.0


def test_yaw_error_is_corrected_on_the_line():
    for yaw_deg in (-14.0, 29.0):                          # the two Gazebo failures
        v, w, cross, herr = cmd(15.0, -2.5, math.radians(yaw_deg))
        assert abs(herr - math.radians(yaw_deg)) < 1e-9
        assert w * yaw_deg < 0.0                           # turns against the error
        assert v <= 0.25


def test_speed_capped_and_never_reverse():
    for yaw in (0.0, 1.0, 2.0, 3.1, -3.1):
        v, w, _, _ = cmd(15.0, -2.6, yaw)
        assert 0.0 < v <= 0.25 and abs(w) <= 0.6


def test_closed_loop_converges_without_leaving_the_deck():
    x, y, yaw, v, w, dt = 12.0, -2.78, math.radians(-14.0), 0.0, 0.0, 0.02
    worst = 0.0
    for k in range(int(30 / dt)):
        if k % 5 == 0:
            vc, wc, _, _ = cmd(x, y, yaw)
        v += max(-0.05, min(0.05, vc - v)); w += max(-0.06, min(0.06, wc - w))
        yaw += w * dt; x += v * dt * math.cos(yaw); y += v * dt * math.sin(yaw)
        if x > 14.15:
            # footprint half width over the deck centre line: 0.3665 cos + 0.477 sin
            worst = max(worst, abs(y + 2.5) + 0.3665 * math.cos(yaw) + 0.477 * abs(math.sin(yaw)))
        if x > 19.0:
            break
    assert x > 19.0 and abs(y + 2.5) < 0.03
    assert worst < 0.6 + 0.02                                # 1.2 m deck: half width 0.6, entered 0.28 m off and 14 deg yawed


def test_zone_helpers():
    z = parse_rects([14.15, -3.1, 17.5, -1.9, 0.0, 0.0, 0.0, 0.0])
    assert z == [(14.15, -3.1, 17.5, -1.9)]
    assert parse_rects(None) == [] and parse_rects([]) == []
    assert rect_distance(15.0, -2.5, z[0]) == 0.0
    assert abs(rect_distance(13.15, -2.5, z[0]) - 1.0) < 1e-9
    assert segment_hits_rect(13.4, -2.5, 16.0, -2.5, z[0])
    assert not segment_hits_rect(10.0, 0.0, 12.0, 0.0, z[0])
    assert not segment_hits_rect(13.0, -2.5, 13.9, -2.5, z[0])           # stops short
    assert segment_hits_rect(13.0, -2.5, 13.9, -2.5, z[0], pad=0.3)


# ---- stop rule and release (tunnel mouth deadlock, S9 run 5)
import numpy as np  # noqa: E402
from igvc_planning.local_planner_node import LocalPlannerNode  # noqa: E402


class _Log:
    def info(self, *a, **k):
        pass


def _node():
    n = object.__new__(LocalPlannerNode)
    n.dt, n.steps, n.HALF_L, n.HALF_W, n.a_dec, n.margin, n.speed_limit = 0.15, 20, 0.477, 0.3665, 1.2, 0.07, 0.0
    par = dict(narrow_stop_margin=0.02, narrow_stop_release_s=4.0, narrow_entry_m=1.5, narrow_lookahead_m=0.6, narrow_v=0.25,
               narrow_centre_enabled=False)   # the line tracker alone; the measured centring is in test_narrow_centre.py

    class _P:
        def __init__(self, v):
            self.value = v
    n.get_parameter = lambda k: _P(par[k])
    n.get_logger = lambda: _Log()
    n.narrow = [(14.0, -3.0, 24.0, -2.0)]
    n.narrow_on, n.narrow_line, n.narrow_stop_t, n.prev_target = False, None, None, (13.0, -2.5)
    from igvc_planning.narrow_centre import LineShift
    n.nshift, n.scan_t, n.scan_pts = LineShift(), None, np.zeros((0, 2))
    from igvc_planning.sensor_use import SensorUse
    n.sensor_use = SensorUse()
    return n


def _wall(y, x0=0.5, x1=3.0):
    return np.array([[x, y, 0.05] for x in np.linspace(x0, x1, 30)])


def test_wall_parallel_beside_the_body_is_no_stop():
    n = _node()
    assert not n._narrow_blocked(0.25, 0.0, _wall(0.3665 + 0.20 + 0.05))      # 0.2 m free beside the footprint
    assert not n._narrow_blocked(0.25, 0.0, np.vstack([_wall(0.46 + 0.05 - 0.05), _wall(-0.46)]))   # tunnel walls 0.09 m beside, discs 0.05
    # the S9 point: ahead-left, 0.09 m beside the body edge (disc radius 0.05 leaves 0.04 m)
    assert not n._narrow_blocked(0.25, 0.0, np.array([[0.74, 0.46, 0.05]]))


def test_block_straight_ahead_stops():
    n = _node()
    assert n._narrow_blocked(0.25, 0.0, np.array([[0.65, 0.0, 0.1]]))
    assert not n._narrow_blocked(0.25, 0.0, np.array([[3.0, 0.0, 0.1]]))      # far: not yet


def test_stop_is_released_after_the_release_time_on_a_straight_line():
    n = _node()
    blk = np.array([[0.65, 0.0, 0.1]])
    out = [n._narrow_step(20.0, -2.5, 0.0, 26.0, -2.5, blk, t) for t in (0.0, 2.0, 4.0)]
    assert all(o[:2] == (0.0, 0.0) and not o[2] for o in out)               # held, not released
    assert n._narrow_step(20.0, -2.5, 0.0, 26.0, -2.5, blk, 4.5)[2] is True   # > 4 s: handed to the normal planner
    assert n._narrow_step(20.0, -2.5, 0.0, 26.0, -2.5, np.zeros((0, 3)), 5.0)[2] is False
    assert n.narrow_stop_t is None                                           # clear again: timer reset


def test_no_release_when_off_the_line():
    n = _node()
    blk = np.array([[0.65, 0.0, 0.1]])
    n._narrow_step(20.0, -2.0, 0.0, 26.0, -2.5, blk, 0.0)
    assert n._narrow_step(20.0, -2.0, 0.0, 26.0, -2.5, blk, 9.0)[2] is False  # 0.5 m off the line: stays stopped


def test_corridor_wins_over_narrow_mode():
    n = _node()
    assert n._narrow_step(20.0, -2.5, 0.0, 26.0, -2.5, np.zeros((0, 3)), 0.0, corridor=True) is None
    assert n._narrow_step(20.0, -2.5, 0.0, 26.0, -2.5, np.zeros((0, 3)), 0.1)[0] > 0.0


# ---- memory points inside the footprint are ghosts
from igvc_planning.local_planner_node import points_inside_footprint  # noqa: E402


def test_points_inside_footprint():
    wx = np.array([0.0, 0.3, 0.45, 0.0, 0.0, 2.0])
    wy = np.array([0.0, 0.2, 0.0, 0.34, 0.5, 0.0])
    m = points_inside_footprint(wx, wy, 0.0, 0.0, 0.0, 0.477, 0.3665, 0.05)
    assert m.tolist() == [True, True, False, False, False, False]     # 0.45 and 0.34 are within the 0.05 m skin: kept (real contact)
    # rotated 90 deg: the long axis points along +y
    m = points_inside_footprint(np.array([0.0, 0.0]), np.array([0.4, 0.0]), 0.0, 0.0, math.pi / 2, 0.477, 0.3665, 0.05)
    assert m.tolist() == [True, True]


def test_measured_centre_beats_the_map_line():
    """Map line says centred; the curbs say the rover is 0.29 m right of the opening (the PoC map 2 scrub): steer left, log the shift."""
    from igvc_planning.narrow_centre import LineShift
    n = _node()
    n.get_parameter_orig = n.get_parameter
    par = dict(narrow_stop_margin=0.02, narrow_stop_release_s=4.0, narrow_entry_m=1.5, narrow_lookahead_m=0.6, narrow_v=0.25,
               narrow_centre_enabled=True, narrow_half_gap_m=0.6, narrow_gap_tol_m=0.2, narrow_meas_ahead_m=2.0, narrow_meas_min_pts=4,
               narrow_shift_alpha=0.4, narrow_shift_hold_s=2.0, narrow_max_shift_m=0.4, narrow_enter_tol_m=0.08, narrow_enter_v=0.08)

    class _P:
        def __init__(self, v):
            self.value = v
    n.get_parameter = lambda k: _P(par[k])
    n.nshift = LineShift()
    u = np.linspace(0.6, 1.8, 12)
    n.scan_pts = np.vstack([np.stack([u, np.full(12, 0.89)], 1), np.stack([u, np.full(12, -0.31)], 1)])   # base_link, heading along the line
    n.scan_t = 10.0
    n.narrow = [(14.0, -3.0, 24.0, -2.0)]
    n.prev_target = (13.0, -2.5)
    v, w, rel = n._narrow_step(14.5, -2.50, 0.0, 19.0, -2.5, np.zeros((0, 2)), now=10.1)       # the estimate sits on the map line
    assert w > 0.05 and 0.1 < n.nshift.s <= 0.4
    n.narrow_on = False
    n.narrow_line = None
    n.prev_target = (13.0, -2.5)
    n.scan_pts = np.zeros((0, 2))                                                                # no measurement: the map line, as before
    n.nshift.reset()
    v2, w2, _ = n._narrow_step(14.5, -2.50, 0.0, 19.0, -2.5, np.zeros((0, 2)), now=30.0)
    assert abs(w2) < 1e-6 and n.nshift.s == 0.0
