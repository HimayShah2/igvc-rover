"""Pure parts of the drift test in tools/calibration/motor_calibration.py (no ROS graph, no motors)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'calibration'))
import motor_calibration as M  # noqa: E402


class Q:
    def __init__(self, yaw):
        self.x = self.y = 0.0
        self.z, self.w = math.sin(yaw / 2), math.cos(yaw / 2)


def test_quat_yaw_round_trip():
    for a in (-3.0, -1.0, 0.0, 0.5, 2.9):
        assert abs(M.quat_yaw(Q(a)) - a) < 1e-9


def test_hold_turns_against_the_error_and_clamps():
    assert M.hold_w(0.1, 2.0, 0.5) == -0.2           # drifted left (+yaw) -> steer right
    assert M.hold_w(-0.1, 2.0, 0.5) == 0.2
    assert M.hold_w(1.0, 2.0, 0.5) == -0.5


def test_imbalance_sign_and_size():
    # right side 5 % faster at 0.2 m/s on a 0.63 m track: yaw rate 0.05 * 0.2 / 0.63, turns left
    w = 0.05 * 0.2 / 0.63
    assert abs(M.imbalance_pct(w, 0.2, 0.63) - 5.0) < 1e-9


def test_integrate_flow_rotates_into_the_start_frame():
    # 2 s at 0.2 m/s body-forward, heading 90 deg left of the start for the whole run: all distance is sideways (+ left)
    yaw = [(t * 0.01, 0.0 if t == 0 else math.pi / 2) for t in range(0, 201)]
    flow = [(t * 0.04, 0.2, 0.0, 0.8) for t in range(1, 51)]
    fx, fy, n, n_all, vx, vy, q = M.integrate_flow(flow, yaw, 0.0, 2.0)
    assert n == n_all == 50 and abs(fx) < 1e-9 and abs(fy - 0.4) < 1e-9 and abs(vx - 0.2) < 1e-12


def test_integrate_flow_skips_low_quality():
    yaw = [(0.0, 0.0), (2.0, 0.0)]
    flow = [(t * 0.04, 0.2, 0.0, 0.8 if t % 2 else 0.0) for t in range(1, 51)]
    fx, fy, n, n_all, *_ = M.integrate_flow(flow, yaw, 0.0, 2.0)
    assert n_all == 50 and n == 25 and abs(fx - 0.2 * 1.96) < 1e-9     # good samples bridge the bad ones
