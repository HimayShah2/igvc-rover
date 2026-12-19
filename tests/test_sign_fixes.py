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
    from sensor_msgs.msg import Imu
    n.imu_cb(Imu())                   # fake live IMU: the FSM does not run without one (require_imu)
    n.state = CompetitionState.NAVIGATE
    n.traffic_stop, n.traffic_stop_timer, n.stop_sign_hold, n.stop_cooldown = False, 0, False, 0
    n._last_sign_tag, n._sign_streak, n._stop_seen = None, 0, None
    n._sign_stash = {}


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


def test_interleaved_sign_and_lamp_reads_still_confirm_and_halt(node):
    """The camera reports a STOP sign and a lamp in the same frame (STOP, GREEN, STOP, GREEN ...): one shared streak never reached 2."""
    reset(node)
    for _ in range(2):
        read1(node, 'STOP_SIGN', 0.70)
        read1(node, 'TRAFFIC_LIGHT_GREEN', 3.0)
    assert node.traffic_stop and node.stop_sign_hold


def test_second_stop_read_during_hold_does_not_halt_again(node):
    reset(node)
    for _ in range(2):
        read1(node, 'STOP_SIGN', 0.70)
    assert node.traffic_stop
    timer = node.traffic_stop_timer
    node.traffic_stop_timer = timer - 5            # the hold is running down
    for _ in range(4):
        read1(node, 'STOP_SIGN', 0.65)              # second sign / same sign re-seen
    assert node.traffic_stop_timer == timer - 5     # not restarted


def test_stop_extrapolation_window_grows_with_range():
    """PoC map 3: a STOP sign 3.1 m to the side leaves the view ~5 m out; at 0.3 m/s the 4.3 m take ~14 s, past the plain 8 s."""
    import re, pathlib
    src = pathlib.Path(__file__).resolve().parents[1].joinpath(
        'src/igvc_planning/igvc_planning/task_state_machine_node.py').read_text()
    assert re.search(r"age > ex_s \+ max\(0\.0, seen\[1\] - self\.max_stop_dist_m\) / 0\.2", src)
    ex_s, seen_range, max_stop = 8.0, 5.0, 0.74
    assert ex_s + max(0.0, seen_range - max_stop) / 0.2 > 14.0


def test_timed_out_red_hold_is_not_latched_again_by_the_same_false_read(node):
    """Map 1 tunnel regression: a false RED read on every frame latched the hold again and again (signal_hold_max_s only restarted)."""
    reset(node)
    node._red_block_until = 0.0
    for _ in range(2):
        read1(node, 'TRAFFIC_LIGHT_RED', 2.5)
    assert node.traffic_stop and not node.stop_sign_hold
    node.traffic_stop_timer = 1                    # the safety limit runs out on the next tick
    node.fsm_tick()
    assert not node.traffic_stop
    for _ in range(6):
        read1(node, 'TRAFFIC_LIGHT_RED', 2.5)      # the false lamp is still in view
    assert not node.traffic_stop
    node._red_block_until = 0.0                    # after the block time a real RED holds again
    for _ in range(2):
        read1(node, 'TRAFFIC_LIGHT_RED', 2.5)
    assert node.traffic_stop
