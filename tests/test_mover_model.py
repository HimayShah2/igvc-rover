"""Mover band + door on the S9 e00 layout: a mover patrols x = 16.5, y in [-1.4, 2.0] at 0.4 m/s (radius 0.25)."""
import math
import numpy as np
from igvc_planning.mover_model import Mover, door_open, reflect, footprint_dist

from igvc_description.geometry import geo
HL, HW = geo('footprint_length', 0.98) / 2.0, geo('footprint_width', 0.71) / 2.0     # robot_geometry.yaml (Block 2b)
PAD, MARGIN, DT = 0.20, 0.07, 0.15


def patrol_y(t, y0=0.3, lo=-1.4, hi=2.0, v=0.4):
    return float(reflect(np.array([y0 + v * t]), lo, hi)[0])


def observed(t_end, y0=0.3, still=True):
    """Mover seen every 0.1 s from t = 0 to t_end (velocity measured: rover still)."""
    m = None
    for k in range(int(t_end / 0.1) + 1):
        t = 0.1 * k
        y = patrol_y(t, y0)
        vy = 0.4 if patrol_y(t + 0.05, y0) > patrol_y(t - 0.05, y0) else -0.4
        if m is None:
            m = Mover(t, 16.5, y, 0.0, vy, 0.25)
        else:
            m.update(t, 16.5, y, 0.0 if still else None, vy if still else None)
    return m


def crossing(v, x0=15.3, y=0.7, look=10.0):
    n = int(look / DT)
    k = np.arange(1, n + 1) * DT * v
    return x0 + k, np.full(n, y), np.zeros(n)


def test_reflect():
    assert abs(float(reflect(np.array([2.5]), -1.0, 2.0)[0]) - 1.5) < 1e-9
    assert float(reflect(np.array([5.0]), -1.0, math.inf)[0]) == 5.0
    assert abs(float(reflect(np.array([-2.0]), -1.0, math.inf)[0]) - 0.0) < 1e-9


def test_turn_points_learned():
    m = observed(20.0)
    lo, hi = m.extents()
    y = m.y
    uy = m.axis()[1]
    ends = sorted([y + lo * uy, y + hi * uy])
    assert abs(ends[0] + 1.4) < 0.15 and abs(ends[1] - 2.0) < 0.15


def test_door_opens_within_one_period_and_shuts_when_coming():
    x, y, th = crossing(0.5)
    opened = []
    for k in range(0, 170):                                 # one 17 s patrol period after 20 s of observation
        t = 20.0 + 0.1 * k
        m = observed(t)
        ok, tc, bc = door_open([m], t, x, y, th, DT, HL, HW, PAD, MARGIN)
        if ok:
            opened.append(t)
            # ground truth: the real mover never touches the footprint during the crossing
            tt = t + DT * np.arange(1, len(x) + 1)
            my = np.array([patrol_y(a) for a in tt])
            d = footprint_dist(x, y, th, np.full(len(x), 16.5), my, HL, HW) - 0.25
            assert d.min() > 0.15, (t, d.min())
    assert opened, 'door never opened in one patrol period'
    assert len(opened) < 150, 'door open almost always: the check is not looking at the mover'


def test_door_shut_near_turn_point_moving_away():
    # mover heading down, 0.5 m above its lower turn point (-1.4): it comes back within ~2.5 s
    t = 20.0
    while True:
        m = observed(t)
        if m.vy < 0 and abs(m.y + 0.9) < 0.05:
            break
        t += 0.1
    x, y, th = crossing(0.3, y=-0.6)                       # slow crossing close to the bottom end
    ok, _, _ = door_open([m], t, x, y, th, DT, HL, HW, PAD, MARGIN)
    assert not ok


def test_arc_outside_band_is_free():
    m = observed(20.0)
    n = int(10.0 / DT)
    x = 13.0 + np.arange(1, n + 1) * DT * 0.3
    x = np.minimum(x, 15.0)                                 # stops 1.5 m short of the patrol line
    ok, tc, bc = door_open([m], 20.0, x, np.full(n, 0.7), np.zeros(n), DT, HL, HW, PAD, MARGIN)
    assert ok and bc.min() > MARGIN


def test_turns_learned_from_positions_only():
    m = observed(20.0, still=False)                        # rover driving: no velocity re-measurement, turns from positions
    lo, hi = m.extents()
    uy = m.axis()[1]
    ends = sorted([m.y + lo * uy, m.y + hi * uy])
    assert abs(ends[0] + 1.4) < 0.4 and abs(ends[1] - 2.0) < 0.4
    assert m.vy * (patrol_y(20.05) - patrol_y(19.95)) > 0      # direction follows the real mover


def test_motion_from_history_while_driving():
    from igvc_planning.mover_model import motion_from_history
    # mover at 0.4 m/s along -x, 10 Hz, 1.5 s, centroid jitter 3 cm
    rng = np.random.default_rng(1)
    h = [(0.1 * i, 8.0 - 0.04 * i + rng.normal(0, 0.03), rng.normal(0, 0.03)) for i in range(16)]
    v = motion_from_history(h)
    assert v is not None and abs(v[0] + 0.4) < 0.08 and abs(v[1]) < 0.08
    # viewpoint drift of a static post: 0.25 m in 1.5 s -> not motion
    assert motion_from_history([(0.1 * i, 5.0 + 0.017 * i, 0.0) for i in range(16)]) is None
    # too short a history
    assert motion_from_history([(0.1 * i, 8.0 - 0.4 * i, 0.0) for i in range(5)]) is None
    # zig-zag (fragments jumping) -> not a straight motion
    assert motion_from_history([(0.1 * i, 5.0 + 0.04 * i, 0.3 * (-1) ** i) for i in range(16)]) is None
