"""The rover never drives without a live IMU (2026-12-19: BNO085 failed to start, the rover drove the route blind on heading)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.imu_gate import ImuGate, imu_ok  # noqa: E402


def test_imu_ok_basic():
    assert not imu_ok(None, 10.0, 0.5)
    assert imu_ok(10.0, 10.4, 0.5)
    assert imu_ok(10.0, 10.5, 0.5)
    assert not imu_ok(10.0, 10.51, 0.5)


def test_gate_closed_until_first_message_then_open_at_once():
    g = ImuGate(0.5, 1.0)
    assert not g.update(None, 0.0) and not g.lost
    assert g.update(0.0, 0.1)


def test_gate_loss_and_hysteresis():
    g = ImuGate(0.5, 1.0)
    assert g.update(0.0, 0.1)
    assert not g.update(0.0, 0.7) and g.lost
    t = 1.0
    assert not g.update(t, t)                       # a message is back, but not for 1 s yet
    assert not g.update(t + 0.5, t + 0.5)
    assert g.update(t + 1.0, t + 1.0)               # fresh for 1.0 s: resume
    assert not g.lost


def test_gate_flapping_does_not_resume():
    g = ImuGate(0.5, 1.0)
    g.update(0.0, 0.0)
    g.update(0.0, 1.0)                              # lost
    assert not g.update(2.0, 2.0)
    assert not g.update(2.0, 2.7)                   # stale again: the good run restarts
    assert not g.update(3.0, 3.0)
    assert not g.update(3.5, 3.5)
    assert g.update(4.0, 4.0)


# ---- node level -----------------------------------------------------------------------------------------------------------------
@pytest.fixture()
def node():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('igvc_msgs.msg')
    from igvc_planning.task_state_machine_node import TaskStateMachineNode
    if not rclpy.ok():
        rclpy.init(args=[])
    n = TaskStateMachineNode()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_state_machine_waits_for_imu_then_starts(node):
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    from igvc_planning.task_state_machine_node import CompetitionState
    if node.state == CompetitionState.IDLE:
        node.state = CompetitionState.INIT
    node.current_pose = PoseStamped()
    for _ in range(5):
        node.fsm_tick()
    assert node.state == CompetitionState.INIT, 'must not leave INIT without an IMU'
    node.imu_cb(Imu())
    node.fsm_tick()
    assert node.state == CompetitionState.NAVIGATE


def test_require_imu_false_bypasses_gate(node):
    from rclpy.parameter import Parameter
    node.set_parameters([Parameter('require_imu', Parameter.Type.BOOL, False)])
    assert node._imu_gate_ok(0.0) is True


def test_imu_loss_pauses_and_resume_shifts_timers(node):
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    from igvc_planning.task_state_machine_node import CompetitionState
    node.current_pose = PoseStamped()
    node.state = CompetitionState.NAVIGATE
    node._near_t0 = 5.0
    node._imu_last_t = 100.0
    assert node._imu_gate_ok(100.1)
    assert not node._imu_gate_ok(101.0)             # stale: stopped
    assert node._imu_stopped_t0 == 101.0
    assert node.state == CompetitionState.NAVIGATE  # state is kept
    node._imu_last_t = 110.0
    assert not node._imu_gate_ok(110.0)             # hysteresis: not yet
    node._imu_last_t = 111.0
    assert node._imu_gate_ok(111.0)
    assert node._imu_stopped_t0 is None
    assert node._near_t0 == pytest.approx(5.0 + 10.0)   # shifted by the 10 s stop
