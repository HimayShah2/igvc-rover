"""Simulated grip current follows the Gazebo finger joint (igvc_simulation.grip_model)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_simulation'))
from igvc_simulation.grip_model import GripSensor, CURRENT_FREE_A, CURRENT_HOLD_A  # noqa: E402

MIN_A = 0.30     # task_state_machine_node grip_min_current_a


def run(positions, closed=True, dt=0.1):
    g = GripSensor()
    cur = None
    for k, p in enumerate(positions):
        cur = g.update(k * dt, closed, p)
    return cur


def test_grip_on_air_is_below_the_threshold():
    pos = [0.4 - 0.08 * k for k in range(12)] + [-0.4] * 20          # runs through to fully closed
    assert run(pos) < MIN_A


def test_grip_on_payload_stalls_short_of_closed():
    pos = [0.4 - 0.08 * k for k in range(4)] + [0.125] * 20          # blocked at 0.125 rad
    assert run(pos) >= MIN_A


def test_still_closing_reads_low_and_open_reads_low():
    assert run([0.4, 0.3, 0.2, 0.1, 0.0]) < MIN_A
    assert run([0.4] * 20, closed=False) == CURRENT_FREE_A


def test_without_joint_state_old_behaviour():
    assert run([None] * 5) == CURRENT_HOLD_A
