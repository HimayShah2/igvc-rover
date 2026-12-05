"""crossing_wait: period estimate, rest check, wait / dash for movers crossing the rover's path."""
import math

import numpy as np

from igvc_planning.crossing_wait import (CrossingWait, estimate_patrol, crosses_path, dash_clear, rest_check, DASH_DELAY_S)
from igvc_planning.mover_model import Mover

HL, HW, PAD, MARGIN = 0.477, 0.3665, 0.20, 0.07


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
    # the mover leaves the corridor |l| < edge at y = -(0.3665+0.25+0.2)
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
