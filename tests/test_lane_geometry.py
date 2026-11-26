import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception', 'igvc_perception'))
from lane_geometry import GroundProjector


def test_round_trip_ground_pixel():
    p = GroundProjector()
    for x, y in [(1.0, 0.0), (2.0, 0.88), (3.0, -0.88), (4.0, 1.5), (0.9, -0.3)]:
        u, v, ok = p.ground_to_pixel(x, y)
        assert ok, (x, y)
        gx, gy = p.pixel_to_ground(float(u), float(v))
        assert abs(gx - x) < 1e-6 and abs(gy - y) < 1e-6


def test_left_is_left_and_far_is_up():
    p = GroundProjector()
    ul, _, _ = p.ground_to_pixel(2.0, 0.5)
    ur, _, _ = p.ground_to_pixel(2.0, -0.5)
    assert ul < ur                      # +y (left) is the smaller u
    _, vn, _ = p.ground_to_pixel(1.0, 0.0)
    _, vf, _ = p.ground_to_pixel(3.0, 0.0)
    assert vf < vn                      # farther ground is higher in the image


def test_horizon_above_ground_rays_return_none():
    p = GroundProjector()
    assert p.pixel_to_ground(320, 100) is None        # above the horizon row


def test_lower_pitch_sees_closer_ground():
    near = GroundProjector(pitch=0.4).pixel_to_ground(320, 479)
    far = GroundProjector(pitch=0.08).pixel_to_ground(320, 479)
    assert near[0] < far[0]


def test_tracker_holds_decays_and_rejects_single_jump():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception', 'igvc_perception'))
    import importlib.util
    spec = importlib.util.spec_from_file_location('lane_node_mod', os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception', 'igvc_perception', 'lane_estimator_node.py'))
    try:
        mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    except ImportError:
        import pytest; pytest.skip('rclpy not sourced')
    T = mod.LaneTracker(hold_s=1.0)
    assert T.update(0.0, 0.2, 0.0, 0.9, True)[2] >= 0.89           # first pair accepted
    lat, hdg, c = T.update(0.3, 0.0, 0.0, 0.0, False)               # nothing seen: held, decaying
    assert abs(lat - 0.2) < 1e-6 and 0.0 < c < 0.9
    assert T.update(1.5, 0.0, 0.0, 0.0, False)[2] == 0.0            # stale: dropped
    T.update(2.0, 0.0, 0.0, 0.9, True)
    jump = T.update(2.1, 0.9, 0.0, 0.9, True)                       # a lone jump is not accepted yet
    assert abs(jump[0]) < 0.3
    assert abs(T.update(2.2, 0.9, 0.0, 0.9, True)[0] - 0.9) < 1e-6  # a second agreeing frame is
    s_ = T.update(2.3, 0.85, 0.0, 0.4, False)                       # lone boundary agreeing with fresh state: promoted
    assert s_[2] >= 0.6
