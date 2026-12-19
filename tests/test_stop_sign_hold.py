"""STOP sign: fixed 5 s hold that GREEN cannot shorten. RED/AMBER: held until a confirmed GREEN, safety limit 60 s."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_msgs.msg import QRDetection  # noqa: E402
from igvc_planning.task_state_machine_node import TaskStateMachineNode, CompetitionState  # noqa: E402


@pytest.fixture(scope='module')
def node():
    import rclpy
    if not rclpy.ok():
        rclpy.init(args=[])
    n = TaskStateMachineNode()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def read(n, tag, dist, times=2):
    for _ in range(times):            # sign_confirm_count consecutive reads
        m = QRDetection(); m.tag_id = tag; m.x = float(dist)
        n.qr_cb(m)


def reset(n):
    from sensor_msgs.msg import Imu
    n.imu_cb(Imu())                   # fake live IMU: the FSM does not run without one (require_imu)
    n.state = CompetitionState.NAVIGATE
    n.traffic_stop, n.traffic_stop_timer, n.stop_sign_hold, n.stop_cooldown = False, 0, False, 0
    n._last_sign_tag = None
    n._red_block_until = 0.0
    n._sign_stash = {}


def test_green_does_not_end_stop_sign_hold(node):
    reset(node)
    read(node, 'STOP_SIGN', 0.70)
    assert node.traffic_stop and node.stop_sign_hold and node.traffic_stop_timer == 50
    read(node, 'TRAFFIC_LIGHT_GREEN', 1.5)
    assert node.traffic_stop and node.traffic_stop_timer == 50


def test_green_ends_red_hold(node):
    reset(node)
    read(node, 'TRAFFIC_LIGHT_RED', 1.2)
    assert node.traffic_stop and not node.stop_sign_hold
    read(node, 'TRAFFIC_LIGHT_GREEN', 1.2)
    assert not node.traffic_stop


def test_red_hold_waits_for_green_up_to_60s(node):
    reset(node)
    read(node, 'TRAFFIC_LIGHT_RED', 1.2)
    assert node.traffic_stop and node.traffic_stop_timer == 600
    for _ in range(300):              # 30 s, RED still seen: the limit is not refreshed
        node.fsm_tick()
    read(node, 'TRAFFIC_LIGHT_RED', 1.2)
    assert node.traffic_stop and node.traffic_stop_timer == 300
    read(node, 'TRAFFIC_LIGHT_GREEN', 1.2)
    assert not node.traffic_stop


def test_red_hold_safety_limit_60s(node):
    reset(node)
    read(node, 'TRAFFIC_LIGHT_RED', 1.2)
    for _ in range(599):
        node.fsm_tick()
    assert node.traffic_stop
    node.fsm_tick()
    assert not node.traffic_stop


def test_stop_sign_hold_ends_after_5s(node):
    reset(node)
    read(node, 'STOP_SIGN', 0.70)
    for _ in range(50):
        node.fsm_tick()
    assert not node.traffic_stop and not node.stop_sign_hold and node.stop_cooldown > 0


def test_red_or_stop_ignored_while_driving_to_payload_station(node):
    """The red payload ahead read as a RED lamp held the rover at CP5 for minutes (S9 e00). The real signal/STOP are behind the rover on these legs."""
    reset(node)
    idx0 = node.current_waypoint_idx
    try:
        node.current_waypoint_idx = next(i for i, wp in enumerate(node.waypoints) if 'Payload' in str(wp[2]))
        read(node, 'TRAFFIC_LIGHT_RED', 1.2)
        read(node, 'STOP_SIGN', 0.70)
        assert not node.traffic_stop
        node.current_waypoint_idx = 0
        read(node, 'TRAFFIC_LIGHT_RED', 1.2)
        assert node.traffic_stop      # other legs still obey RED
    finally:
        node.current_waypoint_idx = idx0
        reset(node)
