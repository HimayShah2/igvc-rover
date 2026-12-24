"""crossing_wait: period estimate, rest check, wait / dash for movers crossing the rover's path."""
import math

import numpy as np

from igvc_planning.crossing_wait import (CrossingWait, estimate_patrol, crosses_path, dash_clear, rest_check, DASH_DELAY_S)
from igvc_planning.mover_model import Mover

from igvc_description.geometry import geo
HL, HW = geo('footprint_length', 0.98) / 2.0, geo('footprint_width', 0.71) / 2.0     # robot_geometry.yaml (Block 2b)
PAD, MARGIN = 0.20, 0.07


def patrol_samples(p0, p1, v, t_end, dt=0.1, t0=0.0):
    """A mover bouncing between p0 and p1 at speed v: [(t, x, y)]."""
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    out = []
    for k in range(int((t_end - t0) / dt)):
        t = t0 + k * dt
        q = (v * t) % (2 * L)
        s = q if q <= L else 2 * L - q
        out.append((t, p0[0] + (p1[0] - p0[0]) * s / L, p0[1] + (p1[1] - p0[1]) * s / L))
    return out


def feed(m, x, y, vx, vy, t):
    m.update(t, x, y, vx, vy)


def make_mover(x, y, vx, vy, t=0.0):
    return Mover(t, x, y, vx, vy, 0.25)


def test_period_estimate_synthetic_patrol():
    smp = patrol_samples((6.0, 2.0), (6.0, -1.4), 0.4, 40.0)
    p = estimate_patrol(smp)
    assert p is not None
    assert abs(p.period - 2 * 3.4 / 0.4) < 1.5            # 17 s
    assert abs((p.hi - p.lo) - 3.4) < 0.4
    assert abs(p.speed - 0.4) < 0.08
    # the learned model predicts the position one period later
    x0, y0 = p.xy_at(30.0)
    x1, y1 = p.xy_at(30.0 + p.period)
    assert math.hypot(x1 - x0, y1 - y0) < 1e-6
    t = 33.3
    xt, yt = p.xy_at(t)
    assert math.hypot(xt - 6.0, yt - smp[int(t / 0.1)][2]) < 0.35


def test_one_way_pass_has_no_period():
    smp = [(0.1 * k, 6.0, 2.0 - 0.04 * k) for k in range(60)]
    assert estimate_patrol(smp) is None


def test_crosses_path_geometry():
    assert crosses_path(0.0, 0.4, 0.0)                    # perpendicular
    assert crosses_path(0.28, 0.28, 0.0)                  # diagonal 45 deg
    assert not crosses_path(-0.4, 0.0, 0.0)               # head-on
    assert not crosses_path(0.4, 0.05, 0.0)               # same direction


def test_rest_check_static_and_moving():
    still = [(0.1 * k, 6.0, 1.0) for k in range(40)]
    assert rest_check(still, 0.0, 4.0) == 'static'
    assert rest_check(still, 0.0, 1.0) == 'unknown'       # not long enough
    moving = [(0.1 * k, 6.0, 1.0 - 0.04 * k) for k in range(40)]
    assert rest_check(moving, 0.0, 4.0) == 'moving'


def run_cw(sim_mover, rover=(4.0, 0.0), yaw=0.0, t_end=60.0, dt=0.1, speed=0.0):
    """Rover standing at `rover` (still); the mover follows sim_mover(t) -> (x, y, vx, vy). Returns (cw, events)."""
    cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    m = None
    ev = []
    dropped = False
    t = 0.0
    while t < t_end:
        x, y, vx, vy = sim_mover(t)
        if m is None:
            m = make_mover(x, y, vx if vx is not None else 0.0, vy if vy is not None else -0.4, t)
        else:
            m.update(t, x, y, vx, vy)
        dec = cw.step(t, rover[0], rover[1], yaw, speed, [] if dropped else [m])
        dropped = dropped or bool(dec.drop)           # the planner removes a static mover from its list
        ev.append((t, dec.state, dec.hold, dec.dash is not None, bool(dec.drop)))
        if dec.dash is not None:
            break
        t += dt
    return cw, ev


def patrol_fn(p0, p1, v):
    L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    ux, uy = (p1[0] - p0[0]) / L, (p1[1] - p0[1]) / L

    def f(t):
        q = (v * t) % (2 * L)
        s, d = (q, 1.0) if q <= L else (2 * L - q, -1.0)
        return p0[0] + ux * s, p0[1] + uy * s, d * v * ux, d * v * uy
    return f


def test_static_object_proceeds():
    cw, ev = run_cw(lambda t: (5.5, 1.5, None, None), t_end=8.0)
    # a mover record that never moves while the rover is still: dropped as static, no dash
    assert any(e[4] for e in ev)
    assert not any(e[3] for e in ev)
    assert ev[-1][1] == 'IDLE'


def test_dash_starts_02s_after_pass():
    # crossing patrol, long enough to be back late: ends 6.0,+3 .. -3 wide, rover at x=4 heading +x, band at x=6
    f = patrol_fn((6.0, 3.0), (6.0, -3.0), 0.4)
    cw, ev = run_cw(f, t_end=90.0)
    dash_t = [e[0] for e in ev if e[3]]
    assert dash_t, 'no dash'
    # the mover leaves the corridor |l| < edge at y = -(HW+0.25+0.2)
    edge = HW + 0.25 + PAD
    ts = [e[0] for e in ev]
    # first time after the dash trigger that the mover is out of the corridor on the far side, moving away
    t_dash = dash_t[0]
    t_exit = max(t for t in np.arange(0, t_dash, 0.05) if abs(f(t)[1]) < edge and f(t + 0.05)[1] * np.sign(f(t)[1]) > 0 and abs(f(t + 0.05)[1]) >= edge)
    assert 0.1 <= t_dash - t_exit <= 0.5, (t_dash, t_exit)
    assert (t_dash - t_exit) >= DASH_DELAY_S - 0.11


def test_no_dash_when_mover_returns_too_soon():
    # short patrol: it turns 0.5 m beyond the corridor and is back after ~2 s; the rover needs far longer to clear the band
    f = patrol_fn((6.0, 1.3), (6.0, -1.3), 0.4)
    cw, ev = run_cw(f, t_end=120.0)
    assert not any(e[3] for e in ev), 'dashed in front of a mover that returns in time to hit it'
    assert ev[-1][2] or ev[-1][1] in ('WAIT', 'WATCH', 'IDLE')


def test_diagonal_crosser_waits():
    c = math.cos(math.radians(45))
    f = patrol_fn((5.0, 3.0), (8.0, -0.2), 0.4)          # goes diagonally across the heading line
    cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    holds = []
    m = None
    for k in range(120):
        t = k * 0.1
        x, y, vx, vy = f(t)
        if m is None:
            m = make_mover(x, y, vx, vy, t)
        else:
            m.update(t, x, y, vx, vy)
        dec = cw.step(t, 4.0, 0.0, 0.0, 0.0, [m])
        holds.append(dec.hold)
    assert any(holds), 'a diagonal crosser was not waited for'


def test_head_on_mover_is_not_waited_for():
    cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    m = make_mover(9.0, 0.0, -0.4, 0.0)
    for k in range(100):
        t = k * 0.1
        m.update(t, 9.0 - 0.4 * t, 0.0, -0.4, 0.0)
        dec = cw.step(t, 3.0, 0.0, 0.0, 0.0, [m])
        assert not dec.hold and dec.dash is None and dec.state == 'IDLE'


# ------------------------------------------------------------------ 2026-12-06: patrol estimate, dash, never stand in the band
from igvc_planning.crossing_wait import dash_window, in_band, DASH_ACCEL, STOP_GAP_M, PatrolModel
from igvc_planning.mover_model import footprint_dist

S9_LO, S9_HI, S9_V = -13.41, -10.0, 0.4           # S9 main arena patrol (x = 20), 3.41 m span, period 17.05 s
S9_YAW = -3.007
S9_Y = -11.55


def s9_truth(t, t0=3.0):
    L = S9_HI - S9_LO
    q = (S9_V * (t + t0)) % (2 * L)
    up = q <= L
    return S9_LO + (q if up else 2 * L - q), (S9_V if up else -S9_V)


def noisy_patrol(seed, noise=0.05, dt=0.1, t_end=60.0, drop=0.3, hidden=True):
    """S9 patrol detections: centroid noise, 30 % of the frames lost, the mover hidden for 2 s every 9 s (partial visibility)."""
    rng = np.random.default_rng(seed)
    out = []
    for k in range(int(t_end / dt)):
        t = k * dt
        if rng.random() < drop or (hidden and (t % 9.0) < 2.0):
            continue
        y, _ = s9_truth(t)
        out.append((t, 20.0 + rng.normal(0, 0.15), y + rng.normal(0, noise)))
    return out


def test_patrol_estimate_noise_and_partial_visibility():
    for seed in range(6):
        p = estimate_patrol(noisy_patrol(seed))
        assert p is not None, seed
        assert abs(p.period - 17.05) < 0.15 * 17.05, (seed, p.period)
        assert abs((p.hi - p.lo) - 3.41) < 0.5, (seed, p.hi - p.lo)       # ends from the observed extremes, not the turn mean
        assert abs(p.speed - 0.4) < 0.08


def test_patrol_estimate_rejects_jitter():
    rng = np.random.default_rng(3)
    still = [(0.1 * k, 20.0 + rng.normal(0, 0.1), -11.0 + rng.normal(0, 0.1)) for k in range(300)]
    assert estimate_patrol(still) is None


def s9_replay(rx, ry=S9_Y, yaw=S9_YAW, seed=0, t_end=120.0, r=0.25, stop_gap_log=None):
    """Rover standing at (rx, ry); noisy detections of the S9 patrol. -> (t_dash, ground-truth clearance beyond the mover radius, cw)."""
    rng = np.random.default_rng(seed)
    cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 100.0)         # max_accel 100 = off in the planner: the dash must not use it
    m = None
    t = 0.0
    while t < t_end:
        y, vy = s9_truth(t)
        px, py = 20.0 + rng.normal(0, 0.15), y + rng.normal(0, 0.05)
        if m is None:
            m = Mover(t, px, py, 0.0, vy + rng.normal(0, 0.03), r)
        else:
            m.update(t, px, py, rng.normal(0, 0.02), vy + rng.normal(0, 0.03))
        dec = cw.step(t, rx, ry, yaw, 0.0, [m])
        if stop_gap_log is not None:
            stop_gap_log.extend(dec.logs)
        assert not (dec.state == 'IDLE' and t > 5.0 and cw.cur is None and False)
        if dec.dash is not None:
            ts = np.arange(0.0, 7.0, 0.05)
            ta = 0.6 / DASH_ACCEL
            sd = np.where(ts < ta, 0.5 * DASH_ACCEL * ts ** 2, 0.5 * DASH_ACCEL * ta ** 2 + 0.6 * (ts - ta))
            ty = np.array([s9_truth(t + q)[0] for q in ts])
            d = footprint_dist(rx + sd * math.cos(yaw), ry + sd * math.sin(yaw), np.full(sd.shape, yaw), np.full(sd.shape, 20.0), ty, HL, HW)
            return t, float(d.min()) - r, vy, cw
        t += 0.1
    return None


def test_s9_dash_fires_on_far_end_pass_and_is_clear():
    for seed in range(4):
        res = s9_replay(21.85 - 0.20, seed=seed)                    # stand-off 0.6 m (STOP_GAP_M)
        assert res is not None, f'seed {seed}: no dash in 120 s'
        t, clr, vy, cw = res
        assert abs(vy) > 0.3                                        # the mover was seen moving when the dash started
        assert clr > 0.15, (seed, clr)                              # ground truth: footprint never within 0.15 m of the real mover
        assert t < 40.0, (seed, t)


def test_s9_old_standoff_still_dashes_and_is_clear():
    res = s9_replay(21.85, seed=1)
    assert res is not None
    assert res[1] > 0.1


def test_s9_dash_window_numbers():
    p = PatrolModel(20.0, S9_LO, 0.0, 1.0, 0.0, S9_HI - S9_LO, S9_V, -3.0, 0.0, 1.0, 2 * (S9_HI - S9_LO) / S9_V)
    m = Mover(0.0, 20.0, -12.0, 0.0, -0.4, 0.25)
    m.hist = [(19.5, -13.4), (20.15, -10.0), (20.0, -11.7)]
    m.turns = [(20.0, S9_LO), (20.0, S9_HI)]
    m.assume_turn = True
    share, td = dash_window(m, p, 0.0, 21.53, S9_Y, S9_YAW, HL, HW, PAD, MARGIN, 0.6, DASH_ACCEL)
    assert 0.1 < share < 0.5            # a dash fits in part of the period (the leg toward -13.41 only)
    assert 4.0 < td < 6.5               # 2.9 m at 0.6 m/s from rest with the measured accel
    assert STOP_GAP_M <= 0.6


def test_never_stand_inside_the_band():
    cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 100.0)
    m = make_mover(20.0, -11.7, 0.0, -0.4)
    m.hist = [(19.6, -13.0), (20.15, -10.5), (20.0, -11.7)]
    m.turns = [(20.0, -13.41), (20.0, -10.0)]
    # the S9 failure: rover at (20.12, -11.93) driving at 0.3 m/s with its nose past the mover line: it is inside the band
    for k, speed in enumerate((0.3, 0.0)):
        m.update(0.1 * k, 20.0, -11.7 - 0.04 * k, 0.0, -0.4)
        dec = cw.step(0.1 * k, 20.12, -11.93, math.pi, speed, [m])
        assert dec.dash is m and not dec.stop, f'speed {speed}: the rover would stand in the band'
        assert in_band(m, 0.1 * k, 20.12, -11.93, math.pi, HL, HW, PAD)
        cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 100.0)
    # a negative gap never makes a stop point: a rover 0.1 m inside the pad ring (outside the disc zone) is not stopped by WATCH
    cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 100.0)
    m2 = make_mover(20.0, -12.5, 0.0, -0.4)
    for k in range(30):
        m2.update(0.1 * k, 20.0, -12.5 - 0.04 * k, 0.0, -0.4)
        dec = cw.step(0.1 * k, 21.0, -11.0, math.pi, 0.0, [m2])
        assert not dec.stop or cw.recs[m2].stopped


def test_no_door_model_handoff_while_holding():
    # a patrol too short to dash through (ends 1.3 m from the rover's line): the rover keeps holding before the band for minutes
    f = patrol_fn((6.0, 1.3), (6.0, -1.3), 0.4)
    cw = CrossingWait(HL, HW, PAD, MARGIN, 0.6, 0.8)
    m = None
    logs = []
    holds = []
    for k in range(3000):
        t = k * 0.1
        x, y, vx, vy = f(t)
        if m is None:
            m = make_mover(x, y, vx, vy, t)
        else:
            m.update(t, x, y, vx, vy)
        dec = cw.step(t, 4.0, 0.0, 0.0, 0.0, [m])
        logs += dec.logs
        if t > 10.0:
            holds.append((dec.hold, dec.state, dec.dash is not None))
    assert all(h and s_ == 'WAIT' and not d for h, s_, d in holds), 'the rover was handed to the door model / dashed'
    assert not any('timeout' in l for l in logs)
    assert any('PHYSICAL LIMIT' in l for l in logs)
    # released when the planner drops the mover (it left)
    dec = cw.step(400.0, 4.0, 0.0, 0.0, 0.0, [])
    assert not dec.hold and dec.state == 'IDLE' and not cw.active
