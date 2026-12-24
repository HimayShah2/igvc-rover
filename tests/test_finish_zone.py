"""Block 6 (finish_zone.py): footprint-inside-zone check and the stop logic."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning import finish_zone as FZ  # noqa: E402

ZONE = FZ.FinishZone.from_yaml(dict(rect=[-0.6, -3.3, 1.2, -1.7], target=[0.3, -2.5, 180]))
TIGHT = FZ.FinishZone.from_yaml(dict(rect=[-0.25, -2.95, 0.85, -2.05], target=[0.3, -2.5]))   # 1.1 x 0.9 m: fits the 0.98 x 0.71 footprint only aligned


def test_zone_from_rect_and_target():
    assert ZONE.target == (0.3, -2.5) and ZONE.target_yaw == pytest.approx(math.pi)
    assert FZ.edge_distance((0.3, -2.5), ZONE.corners) == pytest.approx(0.8)
    with pytest.raises(ValueError):
        FZ.FinishZone.from_yaml(dict(rect=[0, 0, 1, 1], target=[5, 5]))
    assert FZ.FinishZone.from_yaml(None) is None


def test_footprint_inside_axis_aligned_and_turned():
    assert FZ.footprint_inside((0.3, -2.5, math.pi), ZONE)
    m = FZ.footprint_margin((0.3, -2.5, math.pi), ZONE)
    assert m == pytest.approx(min(0.9 - FZ.FOOT_HALF_L, 0.8 - FZ.FOOT_HALF_W))
    assert FZ.footprint_inside((0.3, -2.5, math.pi / 2), ZONE)                                     # 0.98 m across the 1.6 m side: inside
    assert FZ.footprint_inside((0.3, -2.5, math.pi / 4), ZONE)                                     # half diagonal 0.61 m < 0.8 m
    assert FZ.footprint_inside((0.3, -2.5, math.pi), TIGHT)
    assert not FZ.footprint_inside((0.3, -2.5, math.pi / 4), TIGHT)                                # diagonal corners poke out
    assert not FZ.footprint_inside((1.0, -2.5, math.pi), ZONE)                                     # rear past the east edge
    assert not FZ.footprint_inside((0.3, -2.5, math.pi), ZONE, margin=0.5)


def test_rotated_zone_corners_any_order():
    c = [(1, 0), (0, 1), (-1, 0), (0, -1)]       # diamond, given clockwise
    z = FZ.FinishZone(c[::-1])
    assert FZ.edge_distance((0, 0), z.corners) == pytest.approx(math.sqrt(0.5))
    assert FZ.edge_distance((2, 0), z.corners) < 0


def test_stop_logic_drives_slows_stops():
    s = FZ.FinishStop(ZONE, slow_radius_m=1.5, stop_tol_m=0.10, margin_m=0.05, timeout_s=40)
    assert s.update(0.0, (5.0, -2.5, math.pi))[0] == 'drive'
    assert s.update(1.0, (1.5, -2.5, math.pi))[0] == 'slow'
    assert s.update(2.0, (0.6, -2.5, math.pi))[0] == 'slow'          # target 0.3 m ahead: not yet
    d, info = s.update(3.0, (0.38, -2.5, math.pi))
    assert d == 'stop' and info['foot_margin'] >= 0.05


def test_no_stop_with_footprint_outside_even_at_target():
    s = FZ.FinishStop(TIGHT, timeout_s=5.0)
    assert s.update(0.0, (0.3, -2.5, math.pi / 4))[0] == 'slow'      # at the target but turned 45 deg: corners outside
    assert s.update(6.0, (0.3, -2.5, math.pi / 4))[0] == 'stop_outside'


def test_overshoot_inside_stops():
    s = FZ.FinishStop(ZONE)
    assert s.update(0.0, (0.1, -2.5, math.pi))[0] == 'stop'          # target 0.2 m behind, footprint inside


def test_expected_stop_error_grows_with_distance():
    a = FZ.expected_stop_error(0.0)
    b = FZ.expected_stop_error(30.0, drift_frac=0.03)
    assert a == pytest.approx(math.hypot(0.05, 0.10))
    assert b == pytest.approx(math.sqrt(0.9 ** 2 + 0.05 ** 2 + 0.1 ** 2))
