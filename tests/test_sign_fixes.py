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


def _pose_at(n, x):
    from geometry_msgs.msg import PoseStamped
    p = PoseStamped(); p.pose.position.x = float(x); p.pose.orientation.w = 1.0
    n.current_pose = p


def test_stop_extrapolates_slow_rover(node):
    """A sign 1.25 m to the side leaves the view 1.8 m out; a 0.3 m/s rover needs ~4 s for the rest: still halts inside the window."""
    reset(node)
    now = node.get_clock().now().nanoseconds * 1e-9
    node._stop_seen = (now - 5.0, 1.8, 0.0, 0.0)        # last read 5 s ago at 1.8 m
    _pose_at(node, 0.5)
    node._stop_extrapolate()
    assert not node.traffic_stop                         # 1.3 m left: not yet
    _pose_at(node, 1.2)
    node._stop_extrapolate()
    assert node.traffic_stop and node.stop_sign_hold     # 0.6 m left: halt


def test_stop_extrapolation_drops_a_sign_left_behind(node):
    reset(node)
    now = node.get_clock().now().nanoseconds * 1e-9
    node._stop_seen = (now - 1.0, 1.8, 0.0, 0.0)
    _pose_at(node, 3.5)                                  # drove 3.5 m on a 1.8 m read: the sign is behind
    node._stop_extrapolate()
    assert node._stop_seen is None and not node.traffic_stop
