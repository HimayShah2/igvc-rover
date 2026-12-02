"""Flow compensation shared by the real path (serial_bridge_node) and the sim sensor: tilt, gyro, mount offset, height filter, min range."""
import importlib.util
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
_spec = importlib.util.spec_from_file_location('micolink_flow', os.path.join(ROOT, 'src', 'igvc_control', 'igvc_control', 'micolink_flow.py'))
mf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mf)
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_simulation'))
from igvc_simulation.sim_flow_sensor_node import body_rates, raw_flow_rate  # noqa: E402


def pipe(**geo):
    return mf.FlowPipeline(mf.FlowConfig(), mf.FlowGeometry(**geo))


def sensor_report(vx, vy, h, wx=0.0, wy=0.0):
    """cm/s-at-1-m values a perfect sensor reports (scale 0)."""
    ax, ay = raw_flow_rate(vx, vy, h, wx, wy, 0.0)
    return ax * 100.0, ay * 100.0


def test_plain_conversion_matches_old_flow_to_vo():
    p = pipe()
    vx, vy, q = p.convert(50.0, -20.0, 0.12, 0.8, 0.0)
    assert abs(vx - 0.06) < 1e-9 and abs(vy + 0.024) < 1e-9 and q == 0.8


def test_tilt_height_on_a_slope():
    th = math.radians(12.0)
    assert abs(mf.tilt_height(0.12 / math.cos(th), 0.0, th) - 0.12) < 1e-9
    p = pipe()
    p.set_imu(0, 0, 0, 0.0, th)
    fx, fy = sensor_report(0.4, 0.0, 0.12)
    vx, _, _ = p.convert(fx, fy, 0.12 / math.cos(th), 0.8, 0.0)
    assert abs(vx - 0.4) < 1e-6                         # the raw slant range would give 0.4 / cos(12 deg)
    q = pipe(compensate_tilt=False)
    q.set_imu(0, 0, 0, 0.0, th)
    assert q.convert(fx, fy, 0.12 / math.cos(th), 0.8, 0.0)[0] > 0.4 * 1.01


def test_pitch_and_roll_rate_compensation():
    p = pipe()
    p.set_imu(0.5, -0.8, 0.0, 0.0, 0.0)                  # rolling 0.5 and pitching -0.8 rad/s while moving 0.3 / 0.1 m/s
    fx, fy = sensor_report(0.3, 0.1, 0.12, wx=0.5, wy=-0.8)
    vx, vy, _ = p.convert(fx, fy, 0.12, 0.8, 0.0)
    assert abs(vx - 0.3) < 1e-9 and abs(vy - 0.1) < 1e-9
    off = pipe(compensate_gyro=False)
    off.set_imu(0.5, -0.8, 0.0, 0.0, 0.0)
    assert abs(off.convert(fx, fy, 0.12, 0.8, 0.0)[0] - 0.3) > 0.05     # uncompensated: wrong by w * h = 0.1 m/s


def test_yaw_rate_with_the_sensor_off_the_rotation_centre():
    # turning on the spot at 1 rad/s, sensor 0.30 m ahead and 0.10 m left: the sensor point moves (-wz*y, wz*x) = (-0.10, 0.30)
    p = pipe(pos_x=0.30, pos_y=0.10)
    p.set_imu(0, 0, 1.0, 0, 0)
    fx, fy = sensor_report(-0.10, 0.30, 0.12)
    vx, vy, _ = p.convert(fx, fy, 0.12, 0.8, 0.0)
    assert abs(vx) < 1e-9 and abs(vy) < 1e-9
    q = pipe(pos_x=0.30, pos_y=0.10, compensate_offset=False)
    q.set_imu(0, 0, 1.0, 0, 0)
    assert abs(q.convert(fx, fy, 0.12, 0.8, 0.0)[1] - 0.30) < 1e-9


def test_raw_flow_is_the_inverse_of_the_compensation():
    ax, ay = raw_flow_rate(0.25, -0.07, 0.12, 0.3, 0.2, 0.0)
    assert all(abs(a - b) < 1e-9 for a, b in zip(mf.compensate_flow(ax, ay, 0.12, 0.3, 0.2, 0.0), (0.25, -0.07)))


def test_body_rates_pure_yaw_pitch_roll():
    for axis, idx in (('z', 2), ('y', 1), ('x', 0)):
        a = 0.05
        q1 = {'z': (math.cos(a / 2), 0, 0, math.sin(a / 2)), 'y': (math.cos(a / 2), 0, math.sin(a / 2), 0), 'x': (math.cos(a / 2), math.sin(a / 2), 0, 0)}[axis]
        w = body_rates((1, 0, 0, 0), q1, 0.02)
        assert abs(w[idx] - a / 0.02) < 1e-6 and all(abs(w[j]) < 1e-9 for j in range(3) if j != idx)


def test_height_median_removes_a_tof_spike():
    p = pipe()
    for i in range(5):
        p.height(0.12, i * 0.02)
    assert abs(p.height(0.40, 0.10) - 0.12) < 1e-9       # a single spike does not move the median
    assert abs(p.height(0.12, 0.12) - 0.12) < 1e-9


def test_below_min_range_is_lost_then_returns_without_a_jump():
    p = pipe()
    p.set_imu(0, 0, 0, 0, 0)
    fx, fy = sensor_report(0.4, 0.0, 0.12)
    assert abs(p.convert(fx, fy, 0.12, 0.8, 0.0)[0] - 0.4) < 1e-9
    held = p.convert(fx, fy, 0.05, 0.8, 0.1)             # 5 cm: below the 8 cm minimum, within the hold time: last good height
    assert abs(held[0] - 0.4) < 1e-9
    lost = p.convert(fx, fy, 0.05, 0.8, 0.9)             # no good height for 0.8 s: nothing usable
    assert lost == (0.0, 0.0, 0.0) and p.n_lost == 1
    back = p.convert(fx, fy, 0.12, 0.8, 1.0)
    assert abs(back[0] - 0.4) < 0.03                      # the median remembers the earlier heights: no jump


def test_quality_zero_is_lost():
    assert pipe().convert(30.0, 0.0, 0.12, 0.0, 0.0) == (0.0, 0.0, 0.0)
