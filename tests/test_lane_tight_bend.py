"""Lane read-out in R 1.5 U-bends (S1c uturns 2026-12-05): inner tape R 0.62 m, outer tape R 2.38 m, lane 1.76 m wide."""
import math

import numpy as np

from lane_synth import W, H          # first: puts the perception package on sys.path
from lane_geometry import GroundProjector
from lane_estimator import LaneEstimator

GP = GroundProjector(width=W, height=H)


def _est():
    e = LaneEstimator(GP, x_max=2.4, max_dir=0.7)
    return e


def _arc(xc, yc, r, x0=1.4, x1=2.4, n=300, sign=-1.0, noise=0.0, seed=0):
    """Edge pixels of the lower (sign -1) / upper (+1) half of a circle, for x in [x0, x1] (base frame, x forward, y left)."""
    x = np.linspace(x0, min(x1, xc + r - 1e-3), n)
    y = yc + sign * np.sqrt(r * r - (x - xc) ** 2)
    return x, y + np.random.default_rng(seed).normal(0.0, noise, n)


def test_circle_read_outer_tape_left_turn():
    # left U-bend, rover 0.3 m left of the centre line (inside): the turn centre is 1.2 m to its left, the right tape (R 2.38) is in view
    o = _est()._circle_read(_arc(0.0, 1.2, 2.38, x0=1.0), 1.76)
    assert o is not None
    assert abs(o['lat'] - 0.3) < 0.05 and abs(o['hdg']) < 0.05 and abs(o['kappa'] - 1 / 1.5) < 0.05, o
    assert o['side'] == 'R'


def test_circle_read_outer_tape_right_turn_mirrored():
    o = _est()._circle_read(_arc(0.0, -1.2, 2.38, x0=1.0, sign=+1.0), 1.76)
    assert o is not None
    assert abs(o['lat'] + 0.3) < 0.05 and abs(o['hdg']) < 0.05 and abs(o['kappa'] + 1 / 1.5) < 0.05, o
    assert o['side'] == 'L'


def test_circle_read_heading_error():
    # rover turned 0.2 rad towards the inside of a left bend (hdg + = points left of the lane)
    h = 0.2; c, s = math.cos(h), math.sin(h)
    xc0, yc0 = 0.0, 1.2
    x, y = _arc(xc0, yc0, 2.38, x0=1.0)
    # same world points seen from a rover rotated by h: rotate by -h
    xr, yr = c * x + s * y, -s * x + c * y
    o = _est()._circle_read((xr, yr), 1.76)
    assert o is not None and abs(o['hdg'] - h) < 0.05, o


def test_circle_read_refuses_a_short_piece_and_a_straight_line():
    e = _est()
    assert e._circle_read(_arc(0.0, 1.2, 2.38, x0=1.6, x1=2.1), 1.76) is None       # 0.5 m of R 2.4 (0.26 rad): radius not fixed
    x = np.linspace(1.0, 2.4, 200)
    assert e._circle_read((x, np.full_like(x, -0.9)), 1.76) is None                 # a straight tape is not a bend


def test_tight_bend_reads_the_outer_boundary_only(monkeypatch):
    # left bend: the inner (left) tape's parabola has slope -0.8 (garbage, rms 0.08), the outer one (right) is good: hdg must come from the outer
    e = _est()
    fits = {'L': dict(a=0.5, b=-0.8, c=0.01, rms=0.08, interp=True, bent=False, n_cur=100, prior_bad=False, sel=np.zeros((5, 2))),
            'R': dict(a=-1.1, b=0.13, c=0.22, rms=0.05, interp=True, bent=False, n_cur=160, prior_bad=False, sel=np.zeros((5, 2)))}
    calls = iter(['L', 'R'])
    monkeypatch.setattr(e, 'fit_side', lambda cur, prior, line: fits[next(calls)])
    out = dict(lat=0.0, hdg=0.0, conf=0.0, width=0.0, kappa=0.0, pair=False, left=None, right=None, sel={})
    e._curved_core(out, np.zeros((10, 10), np.uint8), {'L': None, 'R': None}, {}, 1.76)
    assert abs(out['hdg'] + math.atan(0.13)) < 1e-6, out['hdg']          # not -(−0.8+0.13)/2
    assert out['curved'] and set(out['sel']) == {'R'}


def test_two_good_boundaries_still_pair_on_a_gentle_curve(monkeypatch):
    e = _est()
    fits = {'L': dict(a=0.88, b=0.0, c=0.05, rms=0.04, interp=True, bent=False, n_cur=100, prior_bad=False, sel=np.zeros((5, 2))),
            'R': dict(a=-0.88, b=0.0, c=0.05, rms=0.04, interp=True, bent=False, n_cur=100, prior_bad=False, sel=np.zeros((5, 2)))}
    calls = iter(['L', 'R'])
    monkeypatch.setattr(e, 'fit_side', lambda cur, prior, line: fits[next(calls)])
    out = dict(lat=0.0, hdg=0.0, conf=0.0, width=0.0, kappa=0.0, pair=False, left=None, right=None, sel={})
    e._curved_core(out, np.zeros((10, 10), np.uint8), {'L': None, 'R': None}, {}, 1.76)
    assert out['pair'] and set(out['sel']) == {'L', 'R'}
