import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'igvc_simulation'))
from igvc_simulation.sim_flow_sensor_node import body_velocity  # noqa: E402


def test_forward():
    vx, vy, q = body_velocity((0, 0, 0), (0.02, 0, 0), 0.02, 0.12)
    assert abs(vx - 1.0) < 1e-9 and abs(vy) < 1e-9 and q == 0.8


def test_forward_rotated_heading():
    yaw = math.pi / 2
    vx, vy, _ = body_velocity((0, 0, yaw), (0, 0.01, yaw), 0.02, 0.12)
    assert abs(vx - 0.5) < 1e-9 and abs(vy) < 1e-9


def test_lateral_left_positive():
    vx, vy, _ = body_velocity((0, 0, 0), (0, 0.01, 0), 0.02, 0.12)
    assert abs(vx) < 1e-9 and abs(vy - 0.5) < 1e-9


def test_rotation_only_is_zero():
    vx, vy, q = body_velocity((1, 2, 0.0), (1, 2, 0.3), 0.02, 0.12)
    assert abs(vx) < 1e-9 and abs(vy) < 1e-9 and q > 0


def test_below_min_height_quality_zero():
    assert body_velocity((0, 0, 0), (0.02, 0, 0), 0.02, 0.05)[2] == 0.0


def test_bad_dt():
    assert body_velocity((0, 0, 0), (1, 0, 0), 0.0, 0.12) == (0.0, 0.0, 0.0)


def test_tof_height_and_validity():
    from igvc_simulation.sim_flow_sensor_node import tof_height, tof_valid
    assert abs(tof_height(0.12, 0.0) - 0.12) < 1e-12
    assert tof_height(0.12, math.radians(60)) > 0.23
    assert tof_valid(0.12, 0.0)
    assert not tof_valid(0.05, 0.0)                         # below the minimum range
    assert not tof_valid(7.0, 0.0)                          # beyond 6 m
    assert not tof_valid(0.12, math.radians(50))            # too tilted


def test_low_texture_zone_lowers_quality_and_blur():
    from igvc_simulation.sim_flow_sensor_node import in_zones, sensor_quality
    assert in_zones(1, 1, [0, 0, 2, 2]) and not in_zones(3, 1, [0, 0, 2, 2]) and not in_zones(1, 1, [])
    assert sensor_quality(0.4, 0.0, True, 0.5, 0.02, False) == 0.4
    assert sensor_quality(0.8, 0.5, True, 0.5, 0.02, False) < 0.8


def test_quality_zero_cases():
    from igvc_simulation.sim_flow_sensor_node import sensor_quality
    assert sensor_quality(0.8, 0.3, False, 0.5, 0.02, False) == 0.0     # ToF invalid
    assert sensor_quality(0.8, 0.3, True, 0.01, 0.02, False) == 0.0     # dropout draw
    assert sensor_quality(0.8, 0.3, True, 0.5, 0.02, True) == 0.0       # teleport jump


def test_scale_error_and_noise():
    import random
    from igvc_simulation.sim_flow_sensor_node import corrupt
    rng = random.Random(3)
    xs = [corrupt(1.0, 0.0, 0.8, 0.03, 0.02, rng)[0] for _ in range(4000)]
    m = sum(xs) / len(xs)
    assert abs(m - 1.03) < 0.003
    lo = [corrupt(1.0, 0.0, 0.2, 0.0, 0.02, rng)[0] for _ in range(4000)]
    sd = lambda a: (sum((u - sum(a) / len(a)) ** 2 for u in a) / len(a)) ** 0.5
    assert sd(lo) > 1.5 * sd(xs)                                       # lower quality: noisier
