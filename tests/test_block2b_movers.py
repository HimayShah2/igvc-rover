"""Block 2b (2026-12-23): more robust dynamic obstacle handling. One test group per point of the block:
1 slow movers (0.10-0.15 m/s), 2 turn (ego-motion) compensation, 3 the 230 deg LiDAR view, 4 crossing geometry along the planned arc,
5 several movers and occlusion, 6 a mover that stops / changes speed / reverses, 7 the blind-area hold-off, 8 rover dimensions from
robot_geometry.yaml. Scans come from tools/sim2d/scan2d.py (ray-cast at robot_geometry lidar_fov_deg)."""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tools', 'sim2d'))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_perception'))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_planning'))
import scan2d  # noqa: E402
from igvc_perception.mover_tracker import MoverTracker, TrackerParams, pose_at  # noqa: E402
from igvc_planning.mover_definition import MoverLimits, judge, motion_window  # noqa: E402
from igvc_planning.mover_model import Mover  # noqa: E402
from igvc_planning.mover_relevance import planned_path  # noqa: E402
from igvc_planning import crossing_wait as CW  # noqa: E402

DT = 0.1
HL, HW = scan2d.FOOT_L / 2.0, scan2d.FOOT_W / 2.0
PAD, MARGIN = 0.20, 0.07
FOV = scan2d.FOV


def seg(x0, y0, x1, y1):
    return ('seg', (x0, y0, x1, y1))


def cyl(x, y, r):
    return ('cyl', (x, y, r))


def lin(p0, p1, t, v):
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    f = min(v * t / L, 1.0)
    return p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1])


def arc(v, w, t):
    h = w * t
    return v / w * math.sin(h), -v / w * (math.cos(h) - 1.0), h


def track(T, pose_fn, world_fn, movers_fn=lambda t: [], seed=0, noise=0.02, dropout=0.0, pose_lag=0.0, tracker=None):
    """-> (frames [(t, [mover index or -1 per confirmed detection])], tracker)."""
    rng = np.random.default_rng(seed)
    tr = tracker or MoverTracker(TrackerParams(view_half_angle_rad=FOV - 0.2, lidar_x=scan2d.LIDAR_X))
    out = []
    for k in range(int(round(T / DT))):
        t = k * DT
        p = pose_fn(t)
        mv = movers_fn(t)
        dets = scan2d.scan(world_fn(t) + [cyl(*m) for m in mv], p, rng, noise)
        if dropout:
            dets = [d for d in dets if rng.random() > dropout]
        idx = tr.update(t, dets, pose_fn(max(t - pose_lag, 0.0)))
        c, s = math.cos(p[2]), math.sin(p[2])
        own = []
        for i in idx:
            ox, oy, _ = dets[i]
            wx, wy = p[0] + c * (ox + scan2d.LIDAR_X) - s * oy, p[1] + s * (ox + scan2d.LIDAR_X) + c * oy
            own.append(next((j for j, m in enumerate(mv) if math.hypot(wx - m[0], wy - m[1]) < m[2] + 0.35), -1))
        out.append((t, own))
    return out, tr


def found(frames, j, t0=0.0, t1=1e9):
    return any(j in f[1] for f in frames if t0 <= f[0] <= t1)


def false_any(frames):
    return any(-1 in f[1] for f in frames)


# --------------------------------------------------------------- 1 slow movers
def test_slow_mover_012_is_found_by_tracker_and_accepted_by_the_definition():
    fr, tr = track(12.0, lambda t: (0.0, 0.0, 0.0), lambda t: [], lambda t: [(*lin((3.0, 1.2), (3.0, -2.0), t, 0.12), 0.2)], seed=4)
    assert found(fr, 0), 'tracker missed a 0.12 m/s mover'
    hist = [(0.1 * k, 3.0, 1.2 - 0.012 * k) for k in range(41)]        # 4 s at 0.12 m/s
    v = judge(hist, 0.4, 0.0, 3.0, 0.0, True, 0.0, MoverLimits())
    assert v.ok and v.cls == 'crossing', v


def test_slow_definition_window_grows_only_when_needed():
    fast = [(0.1 * k, 3.0, 0.04 * k) for k in range(61)]                # 6 s at 0.4 m/s
    assert fast[-1][0] - motion_window(fast, 1.0, 0.3)[0][0] <= 2.5 + 1e-9     # the old 2.5 s window
    slow = [(0.1 * k, 3.0, 0.011 * k) for k in range(61)]
    w = motion_window(slow, 1.0, 0.3)
    assert w[-1][0] - w[0][0] > 2.5 and math.hypot(w[-1][2] - w[0][2], 0) >= 0.3
    assert not judge([(0.1 * k, 3.0, 0.008 * k) for k in range(61)], 0.4, 0.0, 3.0, 0.0, True, 0.0, MoverLimits()).ok   # 0.08 m/s


# --------------------------------------------------------------- 2 turn compensation
def test_gentle_and_curve_turns_past_walls_make_no_mover():
    walls = [seg(-2, 1.3, 14, 1.3), seg(-2, -1.3, 14, -1.3), seg(5.0, -0.6, 5.6, -0.6), seg(8.0, 0.2, 8.0, 0.8)]
    for w in (0.1, -0.1, 0.25):
        for sd in range(3):
            fr, _ = track(10.0, lambda t: arc(0.3, w, t), lambda t: walls, seed=10 + sd, noise=0.025, dropout=0.12, pose_lag=0.08)
            assert not false_any(fr), (w, sd)


def test_mover_crossing_the_arc_is_found_while_the_rover_turns():
    w, v = 0.25, 0.4
    px, py, ph = arc(v, w, 8.0)
    nx, ny = -math.sin(ph), math.cos(ph)
    a, b = (px + 2.0 * nx, py + 2.0 * ny), (px - 2.0 * nx, py - 2.0 * ny)
    fr, _ = track(7.0, lambda t: arc(v, w, t), lambda t: [], lambda t: [(*lin(a, b, t, 0.35), 0.2)], pose_lag=0.05)
    assert found(fr, 0), 'no detection while turning at 0.25 rad/s (the old 0.15 rad/s gate reset every track)'


def test_pose_at_extrapolates_a_stale_pose_during_a_turn():
    hist = [(0.1 * k, 0.0, 0.0, 0.3 * 0.1 * k) for k in range(11)]       # turning at 0.3 rad/s, last pose at t = 1.0
    x, y, a = pose_at(hist, 1.1)
    assert abs(a - 0.33) < 1e-6
    assert abs(pose_at(hist, 5.0)[2] - (0.3 + 0.3 * 0.3)) < 1e-6           # extrapolation capped at 0.3 s


# --------------------------------------------------------------- 3 230 deg view
def test_view_is_230_deg_from_robot_geometry_and_a_side_mover_is_found():
    assert abs(math.degrees(2.0 * FOV) - 230.0) < 1e-6
    fr, _ = track(8.0, lambda t: (0.0, 0.0, 0.0), lambda t: [], lambda t: [(*lin((-0.6, 1.6), (2.4, 1.6), t, 0.3), 0.2)])
    assert found(fr, 0, 0.0, 4.0), 'a mover at 70-110 deg bearing (outside the old 160 deg view) was not found'


def test_board_piece_dropping_in_and_out_is_not_a_mover():
    """Short boards (0.4-0.9 m) cut in 2 pieces with dropouts: the merged centroid jumps by a piece (size gate) and the far end of a
    wall chain is cut off near the range limit (wall-line memory)."""
    walls = [seg(-2, 1.3, 14, 1.3), seg(-2, -1.3, 14, -1.3), seg(7.3, -0.4, 7.3, 0.4), seg(4.0, 0.5, 4.8, 0.5)]
    for sd in range(6):
        fr, _ = track(10.0, lambda t: arc(0.3, 0.08, t), lambda t: walls, seed=40 + sd, noise=0.025, dropout=0.15, pose_lag=0.08)
        assert not false_any(fr), sd


# --------------------------------------------------------------- 4 crossing geometry along the arc
def test_pathref_straight_matches_the_heading_frame():
    ref = CW.PathRef(1.0, 2.0, 0.5)
    f0, l0 = CW.path_frame(np.array([3.0, 0.0]), np.array([4.0, 1.0]), 1.0, 2.0, 0.5)
    f1, l1 = CW.path_frame(np.array([3.0, 0.0]), np.array([4.0, 1.0]), 1.0, 2.0, 0.5, ref)
    assert np.allclose(f0, f1, atol=1e-6) and np.allclose(l0, l1, atol=1e-6)


def test_band_on_the_arc_is_watched_and_a_band_off_the_arc_is_not():
    """Rover on a left arc of radius 2.5 m. A crosser sits where the ARC goes (left of the straight heading line, outside its corridor):
    crossing_wait must take it with the planned path, and must not take one on the straight line the arc leaves."""
    v, w = 0.4, 0.16
    path = planned_path(0.0, 0.0, 0.0, v, w, None, 6.0)
    px, py = path[-1, 0], path[-1, 1]                 # 6 m along the arc
    on_arc = Mover(0.0, px, py, 0.3, 0.0, 0.25)       # moving across the arc there (the arc heads about +y)
    on_arc.hist = [(px - 1.0, py), (px, py)]
    assert abs(CW.path_frame(px, py, 0.0, 0.0, 0.0)[1]) > HW + 0.25 + PAD + 0.5      # far off the straight corridor
    cw = CW.CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    d = cw.step(0.0, 0.0, 0.0, 0.0, 0.4, [on_arc], path=path)
    assert cw.cur is on_arc and d.hold, 'crosser on the planned arc not watched'
    cw2 = CW.CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    cw2.step(0.0, 0.0, 0.0, 0.0, 0.4, [on_arc], path=None)
    assert cw2.cur is None, 'straight-line geometry used to miss it (this is the old behaviour)'


def test_dash_check_follows_the_arc():
    """A mover parked beside the straight line but clear of the arc: the arc dash is clear, the straight dash is not."""
    v, w = 0.4, 0.2
    path = planned_path(0.0, 0.0, 0.0, v, w, None, 6.0)
    ref = CW.PathRef(0.0, 0.0, 0.0, path)
    m = Mover(0.0, 2.6, -0.2, 0.0, 0.01, 0.25)        # on the straight line 2.6 m ahead; the arc is about 0.7 m left of it there
    m.hist = [(2.6, -0.2)]
    band = Mover(0.0, 1.6, 0.3, 0.0, 0.3, 0.25)      # the band being crossed, near the start
    band.hist = [(1.6, -1.0), (1.6, 1.5)]
    ok_arc, _ = CW.dash_clear(m, None, 0.0, 0.0, 0.0, 0.0, HL, HW, PAD, MARGIN, 0.6, 0.64, ref=ref, band_of=band)
    ok_str, _ = CW.dash_clear(m, None, 0.0, 0.0, 0.0, 0.0, HL, HW, PAD, MARGIN, 0.6, 0.64, band_of=band)
    assert ok_arc and not ok_str


# --------------------------------------------------------------- 5 several movers, occlusion
def test_two_movers_crossing_opposite_ways_are_both_found():
    fr, _ = track(10.0, lambda t: (0.0, 0.0, 0.0), lambda t: [],
                  lambda t: [(*lin((3.0, 2.0), (3.0, -2.0), t, 0.35), 0.2), (*lin((4.5, -2.0), (4.5, 2.0), t, 0.3), 0.2)])
    assert found(fr, 0) and found(fr, 1) and not false_any(fr)


def test_confirmed_track_is_held_through_an_occlusion():
    pole = [cyl(2.2, 0.0, 0.12)]
    mv = lambda t: [(*lin((4.0, 2.2), (4.0, -2.2), t, 0.4), 0.2)]
    fr, tr = track(11.0, lambda t: (0.0, 0.0, 0.0), lambda t: pole, mv)
    lx = scan2d.LIDAR_X
    hidden = [f[0] for f in fr if abs(math.atan2(mv(f[0])[0][1], 4.0 - lx)) < math.atan2(0.12 + 0.2, 2.2 - lx)]
    t_re = max(hidden) + DT
    assert found(fr, 0, 0.0, min(hidden)) and found(fr, 0, t_re, t_re + 0.3), 'not re-confirmed at once after the pole'


def test_dash_is_refused_when_another_mover_would_meet_it():
    cw = CW.CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    a = Mover(0.0, 6.0, -2.5, 0.0, -0.4, 0.25)        # the crossed one, just left the corridor going away
    a.hist = [(6.0, 2.0), (6.0, 0.0), (6.0, -2.5)]
    b = Mover(0.0, 7.2, 2.2, 0.0, -0.4, 0.25)         # a second one about to cross right behind the band
    b.hist = [(7.2, 3.0), (7.2, 2.2)]
    ok_a, _ = CW.dash_clear(a, None, 0.0, 4.0, 0.0, 0.0, HL, HW, PAD, MARGIN, 0.6, 0.64)
    ok_b, _ = CW.dash_clear(b, None, 0.0, 4.0, 0.0, 0.0, HL, HW, PAD, MARGIN, 0.6, 0.64, band_of=a)
    assert ok_a and not ok_b


# --------------------------------------------------------------- 6 stop / speed change / reverse
def feed(m, pts, t0=0.0):
    for k, (x, y) in enumerate(pts):
        m.update(t0 + 0.1 * (k + 1), x, y)
    return t0 + 0.1 * len(pts)


def test_mover_stop_restart_and_speed_change_are_seen():
    m = Mover(0.0, 3.0, 2.0, 0.0, -0.4, 0.2)
    t = feed(m, [(3.0, 2.0 - 0.04 * (k + 1)) for k in range(20)])
    assert not m.stopped
    t = feed(m, [(3.0, 1.2)] * 15, t)                  # stands still 1.5 s
    assert m.stopped and m.changed_t > 0.0
    px, py, _ = m.predict(t, np.array([2.0]))
    assert abs(py[0] - 1.2) < 1e-6, 'a stopped mover must be predicted where it stands'
    t1 = m.changed_t
    t = feed(m, [(3.0, 1.2 - 0.02 * (k + 1)) for k in range(25)], t)       # goes again at 0.2 m/s
    assert not m.stopped and m.changed_t > t1 and abs(m.speed - 0.2) < 0.08
    t2 = m.changed_t
    feed(m, [(3.0, 0.7 - 0.04 * (k + 1)) for k in range(25)], t)           # faster: 0.4 m/s
    assert m.changed_t > t2 and abs(m.speed - 0.4) < 0.1


def test_stale_patrol_is_learned_again_after_a_change():
    cw = CW.CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    m = Mover(0.0, 6.0, 2.0, 0.0, -0.4, 0.25)
    logs, t = [], 0.0
    L, v = 4.0, 0.4

    def y_of(t):
        q = (v * t) % (2 * L)
        return 2.0 - (q if q <= L else 2 * L - q)
    for k in range(600):                                # 60 s of a 4 m patrol at 0.4 m/s: the period is learned
        t = 0.1 * k
        m.update(t, 6.0, y_of(t), 0.0, -0.4 if (v * t) % (2 * L) <= L else 0.4)
        logs += cw.step(t, 4.0, 0.0, 0.0, 0.0, [m]).logs
    rec = cw.recs[m]
    assert rec.patrol is not None
    y_stop = y_of(t)
    for k in range(1, 21):                              # it stops for 2 s
        m.update(t + 0.1 * k, 6.0, y_stop)
        logs += cw.step(t + 0.1 * k, 4.0, 0.0, 0.0, 0.0, [m]).logs
    assert rec.patrol is None and any('patrol stale' in q for q in logs)


# --------------------------------------------------------------- 7 blind area
def test_blind_threat_beside_the_rover_holds_the_dash():
    m = Mover(0.0, -0.3, 1.6, 0.0, -0.4, 0.2)         # last seen beside the rover (bearing ~ 110 deg), heading into the path
    fov = math.radians(115.0)
    assert CW.blind_threat(m, 1.5, 0.0, 0.0, 0.0, None, HL, HW, PAD, fov, scan2d.LIDAR_X)
    assert not CW.blind_threat(m, 0.2, 0.0, 0.0, 0.0, None, HL, HW, PAD, fov, scan2d.LIDAR_X)     # seen just now
    away = Mover(0.0, -0.3, 1.6, 0.0, 0.4, 0.2)       # going away from the path
    assert not CW.blind_threat(away, 1.5, 0.0, 0.0, 0.0, None, HL, HW, PAD, fov, scan2d.LIDAR_X)
    ahead = Mover(0.0, 3.0, 1.6, 0.0, -0.4, 0.2)      # predicted in view ahead: the LiDAR would see it
    assert not CW.blind_threat(ahead, 1.5, 0.0, 0.0, 0.0, None, HL, HW, PAD, fov, scan2d.LIDAR_X)


# --------------------------------------------------------------- 8 dimensions from robot_geometry.yaml
def test_tools_take_the_rover_dimensions_from_robot_geometry():
    g = scan2d.geometry()
    assert (g['footprint_length'], g['footprint_width']) == (0.98, 0.71)
    assert (scan2d.FOOT_L, scan2d.FOOT_W, scan2d.LIDAR_X) == (g['footprint_length'], g['footprint_width'], g['lidar_x'])
    src = open(os.path.join(HERE, '..', 'tools', 'sim2d', 'course_sim.py')).read()
    assert '0.954' not in src.split('def ')[0] and "_G.get('footprint_length'" in src
    common = open(os.path.join(HERE, '..', 'tools', 'validation', 'robust', 'common.py')).read()
    assert 'ROVER_HX, ROVER_HY = _geo_half()' in common


# --------------------------------------------------------------- simulator: stop-and-go movers (mover_driver dwell / leg speed)
def test_mover_driver_dwell_and_leg_speed():
    sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_simulation'))
    from igvc_simulation.mover_driver import position_at
    assert position_at([(0, 0), (2, 0)], 0.5, 1.0, loop=False) == (0.5, 0.0)          # plain waypoints unchanged
    w = [(0.0, 0.0, 0.0, 0.5), (2.0, 0.0, 3.0, 0.25)]                                 # 4 s out at 0.5, stand 3 s, 8 s back at 0.25
    assert position_at(w, 0.4, 2.0) == (1.0, 0.0)
    assert position_at(w, 0.4, 5.5) == (2.0, 0.0)                                      # standing
    x, _ = position_at(w, 0.4, 11.0)
    assert abs(x - 1.0) < 1e-9                                                         # 4 s back at 0.25 m/s
    assert position_at(w, 0.4, 15.0 + 2.0) == (1.0, 0.0)                               # next cycle (15 s)


def test_curve_pass_needs_the_arc_and_the_straight_line_to_agree():
    """Gazebo curve case 2026-12-23: against a too-tight frozen command arc the mover looked as if it was leaving while it walked into
    the lane, and the rover dashed into it. The pass (t_exit) now needs the arc AND the heading line to agree."""
    path = planned_path(0.0, 0.0, 0.0, 0.4, 0.4, None, 6.0)            # R 1 m left arc
    m = Mover(0.0, 2.2, 1.2, 0.3, -0.3, 0.25)          # right of the arc and leaving it; left of the heading line and coming in
    m.hist = [(1.7, 1.7), (2.2, 1.2)]
    assert CW.path_frame(2.2, 1.2, 0.0, 0.0, 0.0, CW.PathRef(0.0, 0.0, 0.0, path))[1] < -(HW + 0.25 + PAD)
    cw = CW.CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    cw.step(0.0, 0.0, 0.0, 0.0, 0.0, [m], path=path)
    rec = cw.recs[m]
    cw.cur, rec.state, rec.side, rec.ref = m, 'WAIT', 0, CW.PathRef(0.0, 0.0, 0.0, path)
    m.t = 0.1
    cw.step(0.1, 0.0, 0.0, 0.0, 0.0, [m], path=path)
    assert rec.t_exit is None, 'a mover walking into the straight corridor was taken as leaving'
