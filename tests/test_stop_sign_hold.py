"""STOP sign: fixed 5 s hold that GREEN cannot shortens; RED: held until a confirmed GREEN, safety limit 60 s. Every action needs a LiDAR pole."""
import pytest

from traffic_fsm_util import make_node, close, pole, read, reset


@pytest.fixture(scope='module')
def node():
    n = make_node()
    yield n
    close(n)


def test_stop_sign_with_pole_halts_and_green_does_not_end_it(node):
    reset(node)
    pole(node, 1.5)
    read(node, 'STOP_SIGN')
    assert node.traffic_stop and node.stop_sign_hold and node.traffic_stop_timer == 50
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_GREEN', times=2)
    assert node.traffic_stop and node.traffic_stop_timer == 50


def test_stop_sign_without_pole_does_nothing(node):
    reset(node)
    read(node, 'STOP_SIGN', x=0.5, times=5)        # very close by image size: size is not a range any more
    assert not node.traffic_stop


@pytest.mark.parametrize('rng', [0.9, 2.3])
def test_stop_sign_pole_outside_window_does_nothing(node, rng):
    reset(node)
    pole(node, rng)
    read(node, 'STOP_SIGN', times=3)
    assert not node.traffic_stop


def test_stop_sign_pole_on_other_bearing_does_nothing(node):
    reset(node)
    pole(node, 1.5, lat=-1.2)                       # pole right of the rover
    read(node, 'STOP_SIGN', x=1.0, y=0.6)           # sign read on the left
    assert not node.traffic_stop


def test_green_ends_red_hold(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    assert node.traffic_stop and not node.stop_sign_hold and node.signal_hold == 'RED'
    read(node, 'TRAFFIC_LIGHT_GREEN', times=2)
    assert not node.traffic_stop


def test_red_hold_waits_for_green_up_to_60s(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    assert node.traffic_stop and node.traffic_stop_timer == 600
    for _ in range(300):              # 30 s, RED still seen: the limit is not refreshed
        node.fsm_tick()
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    assert node.traffic_stop and node.traffic_stop_timer == 300
    read(node, 'TRAFFIC_LIGHT_GREEN', times=2)
    assert not node.traffic_stop


def test_red_hold_safety_limit_60s(node):
    reset(node)
    pole(node, 2.0)
    read(node, 'TRAFFIC_LIGHT_RED', times=2)
    for _ in range(599):
        node.fsm_tick()
    assert node.traffic_stop
    node.fsm_tick()
    assert not node.traffic_stop


def test_stop_sign_hold_ends_after_5s_then_10s_cooldown(node):
    reset(node)
    pole(node, 1.5)
    read(node, 'STOP_SIGN')
    for _ in range(50):
        node.fsm_tick()
    assert not node.traffic_stop and not node.stop_sign_hold and node.stop_cooldown == 100
    pole(node, 1.4)
    read(node, 'STOP_SIGN', times=3)                # the same sign, still in view: ignored during the cooldown
    assert not node.traffic_stop


def test_red_or_stop_ignored_while_driving_to_payload_station(node):
    """The red payload ahead read as a RED lamp held the rover at CP5 for minutes (S9 e00). The real signal/STOP are behind the rover on these legs."""
    reset(node)
    idx0 = node.current_waypoint_idx
    try:
        node.current_waypoint_idx = next(i for i, wp in enumerate(node.waypoints) if 'Payload' in str(wp[2]))
        pole(node, 1.5)
        read(node, 'TRAFFIC_LIGHT_RED', times=2)
        read(node, 'STOP_SIGN', times=2)
        assert not node.traffic_stop
        node.current_waypoint_idx = 0
        read(node, 'TRAFFIC_LIGHT_RED', times=2)
        assert node.traffic_stop      # other legs still obey RED
    finally:
        node.current_waypoint_idx = idx0
        reset(node)
