"""Class-agnostic sign / signal pole matcher (traffic_rules.match_pole; stop_pole.match_stop_pole wraps it). Bearing only, no size."""
import math

from igvc_planning.stop_pole import match_stop_pole as m
from igvc_planning.traffic_rules import match_pole

L = 0.28   # lidar_x; ranges below are hypot(x + L, y), window 1.2 .. 1.8 m


def test_stop_pole_present():
    assert m([(1.3, 0.1, 0.07)], 2.0, 0.1, lidar_x=L)


def test_stop_pole_absent():
    assert not m([], 2.0, 0.1, lidar_x=L)


def test_stop_pole_wrong_side():
    assert not m([(1.0, -0.8, 0.07)], 2.0, 1.0, lidar_x=L)


def test_stop_pole_too_far_and_too_near():
    assert not m([(2.5, 0.1, 0.07)], 2.0, 0.1, lidar_x=L)
    assert not m([(0.5, 0.1, 0.07)], 2.0, 0.1, lidar_x=L)


def test_stop_pole_too_wide_is_a_wall_not_a_pole():
    assert not m([(1.3, 0.1, 0.30)], 2.0, 0.1, lidar_x=L)


def test_stop_pole_read_scale_does_not_matter():
    """(x, y) and (10x, 10y) are the same image column: same answer (no pinhole range)."""
    for k in (0.1, 1.0, 10.0):
        assert m([(1.3, 0.3, 0.05)], 2.0 * k, 0.45 * k, lidar_x=L)


def test_signal_pole_returns_lidar_range_and_picks_closest_bearing():
    obs = [(1.7, 0.9, 0.05), (1.7, 0.05, 0.05)]
    r = match_pole(obs, 0.0, lidar_x=L, camera_x=0.24, min_m=1.0, max_m=2.5, bearing_tol_rad=0.6)
    assert abs(r - math.hypot(1.7 + L, 0.05)) < 1e-9


def test_signal_pole_bearing_seen_from_camera():
    # pole 0.3 m left, 0.5 m ahead of base_link; camera 0.24 m ahead: bearing from the camera is atan2(0.3, 0.26) = 0.86 rad
    r = match_pole([(0.5 - L, 0.3, 0.05)], 0.86, lidar_x=L, camera_x=0.24, min_m=0.3, max_m=2.0, bearing_tol_rad=0.05)
    assert r is not None
