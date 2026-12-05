"""A learned lane width must survive a long lane dropout (S1c uturns 2026-12-05: the width aged out in a U-bend and the
estimator learned the 1.2 m gap between two serpentine rows as the lane)."""
from lane_synth import GROUNDS, TAPES, W, H, render
from lane_geometry import GroundProjector
from lane_estimator import LaneEstimator

GP = GroundProjector(width=W, height=H)


def _learned(e):
    for _ in range(6):
        e.estimate(render(GP, GROUNDS['green'], (TAPES['yellow'],) * 2, half=0.88))
    assert abs(e.width - 1.76) < 0.15, e.width


def test_width_kept_through_a_long_dropout():
    e = LaneEstimator(GP, x_max=2.4, max_dir=0.7)
    _learned(e)
    blank = render(GP, GROUNDS['green'], (None, None))
    for _ in range(400):                       # 40 s at 10 Hz with no lane in view
        e.estimate(blank)
    o = e.estimate(render(GP, GROUNDS['green'], (TAPES['yellow'],) * 2, half=0.60))   # 1.2 m gap between two rows
    assert not (o['pair'] and abs(o['width'] - 1.2) < 0.15), o['width']
    assert abs(e.width - 1.76) < 0.15


def test_width_relearned_after_long_contrary_evidence():
    e = LaneEstimator(GP, x_max=2.4, max_dir=0.7)
    _learned(e)
    narrow = render(GP, GROUNDS['green'], (TAPES['yellow'],) * 2, half=0.60)
    for _ in range(200):                       # > width_ttl frames that only show a pair of another width: the lane changed
        o = e.estimate(narrow)
    assert o['pair'] and abs(o['width'] - 1.2) < 0.15, (o['pair'], o['width'])
