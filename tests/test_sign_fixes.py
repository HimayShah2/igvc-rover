"""Traffic FSM rules (Block 1): per-class confirmation, pole range windows, AMBER fix, RED pre-hold, cooldowns, route hints, no size range."""
import pytest

from traffic_fsm_util import make_node, close, pole, read, reset, CompetitionState


@pytest.fixture(scope='module')
def node():
    n = make_node()
    yield n
    close(n)


def test_signal_green_confirm_sparse(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    read(node, 'TRAFFIC_LIGHT_GREEN')
    assert node.traffic_stop                          # one GREEN read is not enough
    st = node._confirm.state['green']
    node._confirm.state['green'] = (st[0], st[1] - 3.0)  # next GREEN read 3 s later: still inside the 5 s GREEN window
    read(node, 'TRAFFIC_LIGHT_GREEN')
    assert not node.traffic_stop


def test_signal_red_keeps_short_window(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED')
    st = node._confirm.state['red']
    node._confirm.state['red'] = (st[0], st[1] - 3.0)
    read(node, 'TRAFFIC_LIGHT_RED')
    assert not node.traffic_stop


def test_signal_red_first_read_parks_goal_only_with_a_pole(node):
    reset(node)
    calls = []
    node._publish_hold_waypoint = lambda: calls.append(1)
    try:
        read(node, 'TRAFFIC_LIGHT_RED')
        assert not calls                              # no pole: nothing
        pole(node, 2.0)
        read(node, 'TRAFFIC_LIGHT_RED')
        assert calls and not node.traffic_stop        # parked goal, not latched on one read
    finally:
        del node._publish_hold_waypoint


def test_interleaved_stop_sign_and_lamp_reads_still_halt(node):
    """A STOP sign and a lamp in the same frame interleave the stream (STOP, GREEN, STOP, ...): classes confirm independently."""
    reset(node)
    pole(node, 1.5)
    for _ in range(2):
        read(node, 'TRAFFIC_LIGHT_GREEN')
        read(node, 'STOP_SIGN')
    assert node.traffic_stop and node.stop_sign_hold


def test_second_stop_read_during_hold_does_not_halt_again(node):
    reset(node)
    pole(node, 1.5)
    read(node, 'STOP_SIGN')
    timer = node.traffic_stop_timer
    node.traffic_stop_timer = timer - 5
    read(node, 'STOP_SIGN', times=4)
    assert node.traffic_stop_timer == timer - 5


def test_stop_and_red_signal_never_share_a_rule(node):
    """STOP_SIGN is never a RED signal: a STOP read never starts a RED hold and a RED read never starts a STOP hold."""
    reset(node)
    pole(node, 1.5)
    read(node, 'STOP_SIGN')
    assert node.stop_sign_hold and node.signal_hold is None
    reset(node)
    pole(node, 1.5)
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    assert node.signal_hold == 'RED' and not node.stop_sign_hold


def test_timed_out_red_hold_is_not_latched_again_by_the_same_false_read(node):
    """Map 1 tunnel regression: a false RED read on every frame latched the hold again and again."""
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    assert node.traffic_stop and not node.stop_sign_hold
    node.traffic_stop_timer = 1
    node.fsm_tick()
    assert not node.traffic_stop
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED', times=6)
    assert not node.traffic_stop
    node._red_block_until = 0.0
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    assert node.traffic_stop


# ------------------------------------------------------------------ AMBER (field 2026-12-19: one false AMBER held the rover 60 s)
def test_signal_amber_burst_then_silence_resumes_quickly(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_AMBER', times=3)
    assert node.amber_slow_timer == 0 and node._caps['amber'] == 0.0        # 3 reads: not confirmed (4 needed)
    read(node, 'TRAFFIC_LIGHT_AMBER')
    assert node.amber_slow_timer > 0 and node._caps['amber'] > 0.0           # confirmed: slow phase
    node._signal_last_t['amber'] -= 5.0                                      # then silence (the false read is gone)
    for _ in range(12):
        node.fsm_tick()
    assert not node.traffic_stop and node._caps['amber'] == 0.0              # no hold at all, cap lifted


def test_signal_amber_still_seen_holds_then_times_out_and_resumes(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_AMBER', times=4)
    for _ in range(10):
        node.fsm_tick()
        pole(node, 2.0)
        read(node, 'TRAFFIC_LIGHT_AMBER')
    assert node.traffic_stop and node.signal_hold == 'AMBER' and node.traffic_stop_timer <= 60
    for _ in range(61):
        node.fsm_tick()
        pole(node, 2.0)
        read(node, 'TRAFFIC_LIGHT_AMBER')                                    # even if AMBER stays in view
    assert not node.traffic_stop                                             # amber_hold_max_s 6 s, not 60 s
    read(node, 'TRAFFIC_LIGHT_AMBER', times=8)
    assert not node.traffic_stop and node.amber_slow_timer == 0              # amber cooldown


def test_signal_amber_hold_ends_when_amber_disappears(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_AMBER', times=4)
    for _ in range(10):
        node.fsm_tick()
    assert node.traffic_stop and node.signal_hold == 'AMBER'
    node._signal_last_t['amber'] -= 3.0
    node.fsm_tick()
    assert not node.traffic_stop


def test_signal_amber_then_red_becomes_red_hold(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_AMBER', times=4)
    for _ in range(10):
        node.fsm_tick()
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    assert node.signal_hold == 'RED' and node.traffic_stop_timer == 600


def test_signal_amber_out_of_range_does_nothing(node):
    reset(node)
    pole(node, 3.5)
    read(node, 'TRAFFIC_LIGHT_AMBER', times=10)
    assert node.amber_slow_timer == 0 and not node.traffic_stop


# ------------------------------------------------------------------ signs
def test_speed_sign_sets_cap_only_with_pole(node):
    reset(node)
    read(node, 'SPEED_LIMIT_30', times=3)
    assert node._caps['sign'] == 0.0
    pole(node, 2.0)
    read(node, 'SPEED_LIMIT_30', times=2)
    assert abs(node._caps['sign'] - 0.30) < 1e-6
    reset(node)


def test_turn_sign_is_a_route_hint_not_a_waypoint(node):
    reset(node)
    n0 = len(node.waypoints)
    pole(node, 1.5)
    read(node, 'ARROW_LEFT', times=3)
    assert node.route_hint is not None and node.route_hint[0] == 'turn_left'
    assert len(node.waypoints) == n0


def test_halting_reads_ignored_outside_navigate(node):
    reset(node)
    node.state = CompetitionState.PARKING
    pole(node, 1.5)
    read(node, 'STOP_SIGN', times=2)
    assert not node.traffic_stop
    reset(node)


def test_no_image_size_range_in_the_fsm():
    import pathlib
    src = pathlib.Path(__file__).resolve().parents[1].joinpath('src/igvc_planning/igvc_planning/task_state_machine_node.py').read_text()
    for gone in ('max_stop_dist_m', 'stop_extrapolate', 'max_signal_dist_m', '_in_action_range'):
        assert gone not in src, gone


def _pose_at(n, x):
    from geometry_msgs.msg import PoseStamped
    p = PoseStamped(); p.pose.position.x = float(x); p.pose.orientation.w = 1.0
    n.current_pose = p


def test_stop_sign_leaves_view_pole_tracked_by_lidar_halts(node):
    """Sim 2026-12-23: the rover turned and the STOP sign left the camera view at a pole range of 1.9 m (window 1.2-1.8 m). The read's
    pole is remembered in odom; the halt comes when the LiDAR sees that pole inside the window (no camera read, no image-size range)."""
    reset(node)
    _pose_at(node, 0.0)
    pole(node, 2.3, lat=-0.5)
    read(node, 'STOP_SIGN', x=1.0, y=-0.5 / 2.0, times=3)   # bearing of that pole from the camera, roughly; 3 reads on the same pole
    assert not node.traffic_stop and node._pending_pole['stop'][2] == 3
    _pose_at(node, 0.8)
    pole(node, 1.55, lat=-0.5)                           # same world point seen from 0.75 m further on
    node.fsm_tick()
    assert node.traffic_stop and node.stop_sign_hold


def test_tracked_stop_pole_not_seen_by_lidar_does_nothing(node):
    reset(node)
    _pose_at(node, 0.0)
    pole(node, 2.3, lat=-0.5)
    read(node, 'STOP_SIGN', x=1.0, y=-0.5 / 2.0, times=3)
    _pose_at(node, 0.8)
    pole(node, None)
    for _ in range(5):
        node.fsm_tick()
    assert not node.traffic_stop
    node.current_pose = None


def test_single_far_stop_read_on_a_near_pole_is_not_tracked(node):
    """Sim dim run 2026-12-23: one STOP read fitted the speed-sign pole; one read (or a pole far beyond the window) is not enough."""
    reset(node)
    _pose_at(node, 0.0)
    pole(node, 2.3, lat=-0.5)
    read(node, 'STOP_SIGN', x=1.0, y=-0.5 / 2.0)
    _pose_at(node, 0.75)
    pole(node, 1.55, lat=-0.5)
    node.fsm_tick()
    assert not node.traffic_stop
    reset(node)
    _pose_at(node, 0.0)
    pole(node, 3.0, lat=-0.5)                          # 1.2 m beyond the window: not remembered at all
    read(node, 'STOP_SIGN', x=1.0, y=-0.5 / 2.75, times=4)
    assert 'stop' not in node._pending_pole
    node.current_pose = None
