"""Sign fixes: STOP range gate, RED pre-hold on the first read, GREEN confirm with sparse reads."""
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


def reset(n):
    n.state = CompetitionState.NAVIGATE
    n.traffic_stop, n.traffic_stop_timer, n.stop_sign_hold, n.stop_cooldown = False, 0, False, 0
    n._last_sign_tag, n._sign_streak, n._stop_seen = None, 0, None


def read1(n, tag, dist):
    m = QRDetection(); m.tag_id = tag; m.x = float(dist)
    n.qr_cb(m)


def test_stop_range_gate(node):
    reset(node)
    for _ in range(2):
        read1(node, 'STOP_SIGN', 0.80)       # camera range 0.80 m = ~1.46 m from base_link: not yet
    assert not node.traffic_stop
    read1(node, 'STOP_SIGN', 0.74)
    assert node.traffic_stop and node.stop_sign_hold


def test_green_confirm_sparse(node):
    reset(node)
    assert not node._confirm_sign_streak('TRAFFIC_LIGHT_GREEN')
    node._last_sign_time -= 3.0              # next GREEN read 3 s later
    assert node._confirm_sign_streak('TRAFFIC_LIGHT_GREEN')


def test_red_and_stop_keep_short_window(node):
    for tag in ('TRAFFIC_LIGHT_RED', 'STOP_SIGN', 'TRAFFIC_LIGHT_AMBER'):
        reset(node)
        assert not node._confirm_sign_streak(tag)
        node._last_sign_time -= 3.0
        assert not node._confirm_sign_streak(tag), tag


def test_red_first_read_parks_goal(node):
    reset(node)
    calls = []
    node._publish_hold_waypoint = lambda: calls.append(1)
    try:
        read1(node, 'TRAFFIC_LIGHT_RED', 1.2)
        assert calls and not node.traffic_stop        # not latched on one read
    finally:
        del node._publish_hold_waypoint
