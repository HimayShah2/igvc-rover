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


def currents(positions, cmd=None, dt=0.1):
    g = GripSensor()
    return [g.update(k * dt, True, p, None if cmd is None else cmd[k]) for k, p in enumerate(positions)]


HELD = [0.4 - 0.08 * k for k in range(4)] + [0.125] * 10


def test_held_fingers_wobbling_under_motion_stay_hold():
    out = currents(HELD + [0.125 + (0.02 if k % 2 else -0.02) for k in range(30)])
    assert all(a == CURRENT_HOLD_A for a in out[-30:])


def test_real_drop_closes_fully_and_reads_free():
    out = currents(HELD + [0.0, -0.2, -0.38, -0.4, -0.4])
    assert out[len(HELD) - 1] == CURRENT_HOLD_A and out[-1] == CURRENT_FREE_A


def test_drop_with_the_command_held_short_of_closed_reads_free():
    """Contact can freeze the command above FINGER_FREE_CLOSED_RAD: fingers that reach the command are not blocked."""
    pos = HELD + [-0.1, -0.2, -0.2, -0.2, -0.2, -0.2, -0.2, -0.2]
    assert currents(pos, cmd=[-0.2] * len(pos))[-1] == CURRENT_FREE_A


def test_lag_at_open_after_the_close_command_is_not_a_grip():
    out = currents([0.4] * 10 + [0.2, 0.0, -0.2, -0.4, -0.4, -0.4])
    assert all(a == CURRENT_FREE_A for a in out)


def test_opening_releases_the_latch():
    g = GripSensor()
    for k, p in enumerate(HELD):
        g.update(k * 0.1, True, p)
    assert g.update(2.0, False, 0.125) == CURRENT_FREE_A
    assert g.update(2.1, True, 0.125) == CURRENT_FREE_A
