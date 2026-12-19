"""IMU level at start (TiltZero, 2026-12-19): the mount shifts, a level rover read > 6 deg and the planner ignored every scan."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_planning.tilt_zero import TiltZero  # noqa: E402

D = math.radians


class Log:
    def __init__(self):
        self.infos, self.errors = [], []

    def info(self, m):
        self.infos.append(m)

    def error(self, m):
        self.errors.append(m)


def feed(tz, roll, pitch, n=120, dt=0.01, t0=0.0, moving=False):
    out = None
    for i in range(n):
        out = tz.update(t0 + i * dt, roll, pitch, moving)
    return out


def test_offset_capture_and_correction():
    log = Log()
    tz = TiltZero(1.0, 12.0, log)
    assert feed(tz, D(2.0), D(-5.0), n=50) == (0.0, 0.0)         # still collecting
    assert not tz.done
    r, p = feed(tz, D(2.0), D(-5.0), n=100, t0=0.5)
    assert tz.done and not tz.too_large
    assert abs(r) < 1e-9 and abs(p) < 1e-9
    assert tz.roll_off == pytest.approx(D(2.0)) and tz.pitch_off == pytest.approx(D(-5.0))
    r, p = tz.update(5.0, D(2.0 + 4.0), D(-5.0 - 3.0))            # a real ramp / rock is seen relative to the level
    assert r == pytest.approx(D(4.0)) and p == pytest.approx(D(-3.0))
    assert log.infos == ['IMU tilt zeroed at start: roll 2.0 deg, pitch -5.0 deg'] and not log.errors


def test_roll_near_pi_is_circular():
    tz = TiltZero(1.0, 12.0)
    samples = [math.pi - D(1.0), -math.pi + D(1.0)] * 60           # flipped mount, noise across the wrap
    for i, s in enumerate(samples):
        tz.update(i * 0.01, s, 0.0)
    assert tz.done and abs(abs(tz.roll_off) - math.pi) < 1e-3      # a plain mean would be 0
    r, _ = tz.update(3.0, -math.pi + D(3.0), 0.0)
    assert abs(r) < D(4.0)
    r, _ = tz.update(3.1, math.pi - D(2.0), 0.0)
    assert abs(r) < D(3.0)                                         # wrapped difference, never ~2 pi


def test_large_offset_is_flagged_but_applied():
    log = Log()
    tz = TiltZero(1.0, 12.0, log)
    r, p = feed(tz, 0.0, D(15.0))
    assert tz.too_large and len(log.errors) == 1 and 'level' in log.errors[0]
    assert tz.pitch_off == pytest.approx(D(15.0)) and abs(p) < 1e-9     # still applied


def test_window_ends_when_commanded_to_move():
    tz = TiltZero(1.0, 12.0)
    feed(tz, 0.0, D(3.0), n=20)
    assert not tz.done
    tz.update(0.3, 0.0, D(50.0), moving=True)                      # the moving sample is not averaged in
    assert tz.done and tz.pitch_off == pytest.approx(D(3.0))
    tz2 = TiltZero(1.0, 12.0)
    tz2.update(0.0, 0.0, D(9.0), moving=True)                      # moving before any sample: offset stays 0
    assert tz2.done and tz2.pitch_off == 0.0


def test_module_copies_identical():
    a = os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning', 'igvc_planning', 'tilt_zero.py')
    b = os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization', 'igvc_localization', 'tilt_zero.py')
    assert open(a).read() == open(b).read()


# ---- node level: local_planner_node with a constant 7 deg IMU pitch ---------------------------------------------------------------
def _planner(zero):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('igvc_msgs.msg')
    from igvc_planning.local_planner_node import LocalPlannerNode
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', f'tilt_zero_at_start:={"true" if zero else "false"}', '-p', 'scan_tilt_gate_deg:=6.0'])
    return rclpy, LocalPlannerNode()


def _run(zero):
    from sensor_msgs.msg import Imu, LaserScan
    rclpy, node = _planner(zero)
    old = os.environ.get('ROS_DOMAIN_ID')
    try:
        for i in range(130):
            m = Imu()
            m.header.stamp.sec, m.header.stamp.nanosec = 100 + (i // 100), (i % 100) * 10_000_000
            m.orientation.y, m.orientation.w = math.sin(D(7.0) / 2), math.cos(D(7.0) / 2)
            node.imu_cb(m)
        s = LaserScan()
        s.angle_min, s.angle_increment, s.range_min, s.range_max = -1.0, 0.01, 0.1, 8.0
        s.ranges = [2.0] * 200
        node.scan_gated_t = None
        node.scan_cb(s)
        return node.scan_tilted, node.scan_gated_t is not None, getattr(node, 'tilt_zero', None)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        if old is not None:
            os.environ['ROS_DOMAIN_ID'] = old


def test_planner_scan_not_ignored_with_tilt_zero():
    tilted, gated, tz = _run(True)
    assert tz is not None and tz.done and tz.pitch_off == pytest.approx(D(7.0), abs=1e-6)
    assert not tilted and not gated


def test_planner_scan_ignored_without_tilt_zero():
    tilted, gated, tz = _run(False)
    assert tz is None and tilted and gated
