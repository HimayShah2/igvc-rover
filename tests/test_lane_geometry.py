import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception', 'igvc_perception'))
from lane_geometry import GroundProjector


def test_round_trip_ground_pixel():
    p = GroundProjector(width=640, height=480, hfov=1.48, pitch=0.08)
    for x, y in [(1.5, 0.0), (2.0, 0.88), (3.0, -0.88), (4.0, 1.5), (1.4, -0.3)]:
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


def test_tracker_coasts_with_pose():
    try:
        import igvc_perception.lane_estimator_node as mod
    except ImportError:
        import pytest; pytest.skip('rclpy not sourced')
    import math
    T = mod.LaneTracker()
    # lane along world +x through y=2; rover at (0, 2.3) pointing along it: 0.3 m LEFT of centre, heading error 0
    assert T.update(0.0, 0.3, 0.0, 0.9, True, (0.0, 2.3, 0.0))[2] >= 0.89
    lat, hdg, c = T.update(2.0, 0.0, 0.0, 0.0, False, (1.0, 2.1, 0.2))     # nothing seen; rover moved 1 m, drifted right, turned left
    assert abs(lat - 0.1) < 1e-6 and abs(hdg - 0.2) < 1e-6 and c > 0.5       # predicted from motion, still usable after 2 s and 1 m
    assert T.update(3.0, 0.0, 0.0, 0.0, False, (6.0, 2.0, 0.0))[2] == 0.0   # 6 m later: forgotten


def _node_mod():
    try:
        import igvc_perception.lane_estimator_node as mod
        return mod
    except ImportError:
        import pytest; pytest.skip('rclpy not sourced')


def test_tracker_coasts_along_an_arc():
    mod = _node_mod()
    R = 3.0                                          # lane centre: circle of radius 3 about (0, 3), turning left, start at origin heading +x
    T = mod.LaneTracker()
    T.update(0.0, 0.0, 0.0, 0.9, True, (0.0, 0.0, 0.0), kappa=1.0 / R)
    a = 1.0 / R                                       # 1 m along the arc, rover exactly on the centre line and tangent to it
    pose = (R * math.sin(a), R - R * math.cos(a), a)
    lat, hdg, c = T.update(1.0, 0.0, 0.0, 0.0, False, pose)
    assert abs(lat) < 1e-6 and abs(hdg) < 1e-6 and c > 0.5
    lat, hdg, _ = T.update(1.1, 0.0, 0.0, 0.0, False, (pose[0] - 0.2 * math.sin(a), pose[1] + 0.2 * math.cos(a), a))
    assert abs(lat - 0.2) < 1e-6                      # 0.2 m towards the inside (left) of a left curve is +0.2


def test_tracker_coasting_never_more_confident_than_its_measurement():
    mod = _node_mod()
    T = mod.LaneTracker()
    T.update(0.0, 0.1, 0.0, 0.55, True, (0.0, 0.1, 0.0))
    assert T.update(0.2, 0.0, 0.0, 0.0, False, (0.1, 0.1, 0.0))[2] <= 0.55


def test_boundary_memory_moves_points_with_the_rover():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception', 'igvc_perception'))
    from lane_estimator import BoundaryMemory
    m = BoundaryMemory()
    m.add({'L': np.array([[1.0, 0.9], [2.0, 0.9]])}, (0.0, 0.0, 0.0))
    p = m.prior((0.5, 0.0, 0.0))['L']
    assert np.allclose(p, [[0.5, 0.9], [1.5, 0.9]])
    p = m.prior((0.0, 0.0, math.pi / 2))['L']        # rover turned left 90 deg: what was ahead is now on the right
    assert np.allclose(p, [[0.9, -1.0], [0.9, -2.0]])
    assert m.prior((5.0, 0.0, 0.0)) == {}              # a jump (teleport) forgets everything


def test_curved_readout_interpolates_at_the_rover():
    try:
        import cv2  # noqa: F401
    except ImportError:
        import pytest; pytest.skip('cv2 missing')
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception', 'igvc_perception'))
    from lane_estimator import LaneEstimator
    est = LaneEstimator(GroundProjector(), x_max=2.4)
    R = 2.12                                         # inner (left) boundary of a 3 m left curve, rover on the centre line
    def boundary(x):                                 # circle about (0, 3) of radius R, the near branch
        return 3.0 - np.sqrt(R * R - x * x)
    xc = np.linspace(0.9, 1.9, 200); cur = (xc, boundary(xc))                 # what the camera sees now
    xp = np.linspace(-1.0, 0.9, 120); prior = np.stack([xp, boundary(xp)], axis=1)   # what it saw before, moved by odometry
    th = math.atan((boundary(1.9) - boundary(0.9)) / 1.0); rho = (boundary(1.4) - 1.4 * math.tan(th)) * math.cos(th)   # Hough chord
    f0 = est.fit_side(cur, None, (th, rho))
    f1 = est.fit_side(cur, prior, (th, rho))
    assert f0 is not None and not f0['interp'] and abs(f0['a'] - boundary(0.0)) > 0.1   # extrapolated chord is far off
    assert f1['interp'] and abs(f1['a'] - boundary(0.0)) < 0.02 and abs(f1['b']) < 0.05
