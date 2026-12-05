"""Lane estimator: any tape colour on any ground, found as a thin stripe by local contrast (synthetic frames, no simulator)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
from lane_synth import GROUNDS, H, TAPES, W, GroundProjector, render  # noqa: E402
from lane_estimator import LaneEstimator  # noqa: E402

GP = GroundProjector(width=W, height=H)


def est(**kw):
    kw.setdefault("stripe", 1)          # the stripe path is opt-in (off by default since the 2026-12-04 Gazebo U-bend check)
    return LaneEstimator(GP, x_max=2.4, max_dir=0.7, **kw)


@pytest.mark.parametrize('ground', sorted(GROUNDS))
@pytest.mark.parametrize('tape', sorted(TAPES))
def test_any_tape_on_any_ground(ground, tape):
    for lat, hdg in ((0.0, 0.0), (0.04, 0.03), (-0.04, -0.03)):
        e = est()
        o = e.estimate(render(GP, GROUNDS[ground], (TAPES[tape],) * 2, lat=lat, hdg=hdg))
        assert o['pair'] and o['conf'] >= 0.5, (lat, hdg, o['conf'])
        assert abs(o['lat'] - lat) < 0.15 and abs(o['hdg'] - hdg) < 0.10, (lat, hdg, o['lat'], o['hdg'])


def test_two_different_tape_colours():
    o = est().estimate(render(GP, GROUNDS['grey'], (TAPES['red'], TAPES['blue'])))
    assert o['pair'] and o['conf'] >= 0.45 and abs(o['lat']) < 0.15


def test_wide_patch_is_not_a_line():
    # a carpet-like patch the width of the lane, no tape at all: with stripe_only it must not give a lane
    img = render(GP, GROUNDS['grey'], (None, None), patches=[(0.0, 4.0, -0.88, 0.88, (70, 130, 60))])
    o = est(stripe_only=1).estimate(img)
    assert not o['pair'] and o['conf'] < 0.35


def test_wide_patch_beside_the_tape_does_not_disturb_it():
    patch = [(0.0, 4.0, 1.30, 2.5, (200, 30, 30))]
    for ground in ('green', 'dark'):
        o = est().estimate(render(GP, GROUNDS[ground], (TAPES['white'],) * 2, patches=patch))
        assert o['pair'] and o['conf'] >= 0.45 and abs(o['lat']) < 0.15 and abs(o['hdg']) < 0.10


def test_shadow_band_between_the_tapes_is_ignored():
    o = est().estimate(render(GP, GROUNDS['green'], (TAPES['yellow'],) * 2, shadow=True))
    assert o['pair'] and o['conf'] >= 0.45 and abs(o['lat']) < 0.15


def test_curved_line():
    k = 0.05                                              # 1/m, left curve, radius 20 m (a straight read-out is biased a little)
    o = est().estimate(render(GP, GROUNDS['green'], (TAPES['orange'],) * 2, centre=lambda x: 0.5 * k * x * x))
    assert o['pair'] and o['conf'] >= 0.45 and abs(o['lat']) < 0.15 and abs(o['hdg']) < 0.15
