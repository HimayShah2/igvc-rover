"""A GREEN light must not end a STOP sign hold early; it still ends a RED hold."""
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
    n.state = CompetitionState.NAVIGATE
    n.traffic_stop, n.traffic_stop_timer, n.stop_sign_hold, n.stop_cooldown = False, 0, False, 0
    n._last_sign_tag = None


def test_green_does_not_end_stop_sign_hold(node):
    reset(node)
    read(node, 'STOP_SIGN', 0.85)
    assert node.traffic_stop and node.stop_sign_hold and node.traffic_stop_timer == 30
    read(node, 'TRAFFIC_LIGHT_GREEN', 1.5)
    assert node.traffic_stop and node.traffic_stop_timer == 30


def test_green_ends_red_hold(node):
    reset(node)
    read(node, 'TRAFFIC_LIGHT_RED', 1.2)
    assert node.traffic_stop and not node.stop_sign_hold
    read(node, 'TRAFFIC_LIGHT_GREEN', 1.2)
    assert not node.traffic_stop
