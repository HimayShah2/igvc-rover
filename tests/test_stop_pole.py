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
    r = match_pole(obs, 0.0, lidar_x=L, camera_x=0.24, min_m=1.0, max_m=2.5, bearing_tol_rad=0.6, ambiguity_rad=0.01)
    assert abs(r - math.hypot(1.7 + L, 0.05)) < 1e-9


def test_signal_pole_bearing_seen_from_camera():
    # pole 0.3 m left, 0.5 m ahead of base_link; camera 0.24 m ahead: bearing from the camera is atan2(0.3, 0.26) = 0.86 rad
    r = match_pole([(0.5 - L, 0.3, 0.05)], 0.86, lidar_x=L, camera_x=0.24, min_m=0.3, max_m=2.0, bearing_tol_rad=0.05)
    assert r is not None


def _pole_at(rng_m, lat_m, lx=L):
    """LiDAR-frame (x, y, r) of a pole at base_link range rng_m and lateral lat_m."""
    return ((rng_m ** 2 - lat_m ** 2) ** 0.5 - lx, lat_m, 0.03)


def _bearing_from_cam(rng_m, lat_m, cam_x=0.24):
    return math.atan2(lat_m, (rng_m ** 2 - lat_m ** 2) ** 0.5 - cam_x)


def test_stop_far_read_is_not_given_to_a_near_speed_pole():
    """Sim 2026-12-23: STOP sign 7 m ahead (0.6 m right), speed-sign pole 2.4 m ahead on the same side. The read bearing points at the
    STOP pole: no action until the STOP pole itself is in the 1.2-1.8 m window."""
    from igvc_planning.traffic_rules import match_pole_why
    stop_pole, speed_pole = _pole_at(7.0, -0.6), _pole_at(2.4, -0.6)
    b = _bearing_from_cam(7.0, -0.6)
    rng, why = match_pole_why([stop_pole, speed_pole], b, lidar_x=L, camera_x=0.24, min_m=1.2, max_m=1.8, bearing_tol_rad=0.35)
    assert rng is None and 'outside' in why
    rng, _ = match_pole_why([_pole_at(1.7, -0.6)], _bearing_from_cam(1.7, -0.6), lidar_x=L, camera_x=0.24, min_m=1.2, max_m=1.8)
    assert rng is not None and abs(rng - 1.7) < 1e-6


def test_field_stop_read_at_024_rad_still_matches():
    """Field 2026-12-19: STOP at ~2 m read lat 0.5 m (bearing ~0.24 rad): inside the 0.35 rad tolerance, with a 0.1 rad camera error."""
    from igvc_planning.traffic_rules import match_pole_why
    rng, _ = match_pole_why([_pole_at(1.75, 0.5)], _bearing_from_cam(1.75, 0.5) + 0.1, lidar_x=L, camera_x=0.24, min_m=1.2, max_m=1.8)
    assert rng is not None


def test_two_poles_on_nearly_the_same_bearing_are_ambiguous():
    from igvc_planning.traffic_rules import match_pole_why
    a, b_ = _pole_at(1.5, -0.40), _pole_at(1.6, -0.45)
    rng, why = match_pole_why([a, b_], _bearing_from_cam(1.55, -0.42), lidar_x=L, camera_x=0.24, min_m=1.2, max_m=1.8)
    assert rng is None and 'ambiguous' in why


def test_parallax_camera_vs_lidar():
    """A pole 0.5 m ahead and 0.3 m left of base_link: seen from the camera (0.24 m ahead) at 49 deg, from the LiDAR (0.28 m) at 54 deg."""
    from igvc_planning.traffic_rules import match_pole_why
    rng, _ = match_pole_why([(0.5 - L, 0.3, 0.03)], math.atan2(0.3, 0.26), lidar_x=L, camera_x=0.24, min_m=0.3, max_m=2.0,
                            bearing_tol_rad=0.03, ambiguity_rad=0.01)
    assert rng is not None


def test_far_red_lamp_is_not_given_to_a_near_stop_pole():
    """Sim 2026-12-23: RED lamp 12 m ahead read at -3 deg, its mast beyond the LiDAR obstacle range; the STOP pole at 2.2 m is at -17 deg."""
    from igvc_planning.traffic_rules import match_pole_why
    rng, why = match_pole_why([_pole_at(2.2, -0.6)], math.radians(-3.0), lidar_x=L, camera_x=0.24, min_m=1.0, max_m=2.5, bearing_tol_rad=0.35)
    assert rng is None, why
