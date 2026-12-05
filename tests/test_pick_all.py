"""Pick-all payload loop: pure logic (PickLedger, deck footprint gate, wait rule)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning import grasp_plan as gp


def test_deck_footprint():
    assert gp.on_rover_deck((0.03, 0.16))                # the holding area itself
    assert gp.on_rover_deck((-0.3, 0.0))
    assert not gp.on_rover_deck((0.27, 0.0))             # a payload at the wanted pick distance is in front of the deck
    assert not gp.on_rover_deck((0.5, 0.3))              # beside the pick bay
    assert not gp.on_rover_deck((0.3, 0.30))


def test_ledger_rejects_picked_position_and_deck():
    led = gp.PickLedger(reject_radius_m=0.10, max_count=4)
    assert led.gate((35.0, 0.0), (0.27, 0.0)) == (True, '')          # nothing tried yet: first object unchanged
    assert led.gate((35.0, 0.0), (0.03, 0.16))[0]                    # deck gate is off until an object was tried
    line = led.add((35.0, 0.0), True)
    assert line == 'Payload object 1: odom (35.00, 0.00) secured'
    assert not led.gate((35.05, 0.03), (0.27, 0.0))[0]               # stale detection of the picked object
    assert not led.gate((36.0, 1.0), (0.03, 0.16))[0]                # the placed object on the deck
    assert led.gate((35.0, 0.4), (0.27, 0.4))[0]                     # a second object 0.4 m away


def test_failed_object_is_not_retried_and_counts():
    led = gp.PickLedger(max_count=2)
    assert 'NOT secured (grip current low)' in led.add((1.0, 1.0), False, 'grip current low')
    assert not led.gate((1.02, 1.0), (0.27, 0.0))[0]                 # one attempt per position
    assert led.may_try_more()
    led.add((1.4, 1.0), True)
    assert not led.may_try_more()                                    # payload_max_count reached
    assert led.secured == 1 and led.count == 2
    assert led.summary() == 'Payload objects: secured 1 of 2 tried'


def test_wait_for_more():
    assert gp.wait_for_more(0.0, 5.0) == 'WAIT'
    assert gp.wait_for_more(4.9, 5.0) == 'WAIT'
    assert gp.wait_for_more(5.0, 5.0) == 'LEAVE'


def test_three_objects_simulated_loop():
    """Detections arrive one object at a time; the loop picks all three, ignores the stale and the deck detections, then leaves."""
    led, picked = gp.PickLedger(max_count=4), []
    objs = [(10.0, 0.0), (10.0, 0.4), (10.0, -0.4)]
    for obj in objs:
        for tgt in [(10.0, 0.0), (36.0, 1.0)] + [obj]:               # stale pick, deck object, real target
            ok, _ = led.gate(tgt, (0.03, 0.16) if tgt == (36.0, 1.0) else (0.27, 0.0))
            if ok:
                led.add(tgt, True)
                picked.append(tgt)
                break
    assert picked == objs and led.secured == 3


def test_more_search_backs_up_then_stands():
    cmd, done = gp.more_search_command(0.0, 0.5)
    assert not done and cmd.linear.x < 0
    cmd, done = gp.more_search_command(-0.3, 0.5)
    assert not done
    cmd, done = gp.more_search_command(-0.5, 0.5)
    assert done and cmd.linear.x == 0.0


def test_yaw_rate_gate_drops_samples_while_turning():
    yr = gp.YawRate()
    for k in range(6):
        yr.update(k * 0.1, 0.0)
    assert not yr.turning(0.1)
    for k in range(6, 12):
        yr.update(k * 0.1, 0.25 * (k - 5) * 0.1)          # 0.25 rad/s
    assert yr.turning(0.1)
    import math
    yr2 = gp.YawRate()
    yr2.update(0.0, math.pi - 0.01); yr2.update(0.1, -math.pi + 0.01)   # wrap: 0.2 rad/s, not 62 rad/s
    assert abs(yr2.rate) < 0.2


def test_s9_run9_wait_and_back_speed_defaults():
    """S9 run 9 lost ~20 s standing after the only payload: the wait for a next one is 8 s, the back-up 0.12 m/s."""
    import re
    src = open(os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning', 'igvc_planning', 'task_state_machine_node.py')).read()
    assert float(re.search(r"declare_parameter\('payload_more_wait_s', ([\d.]+)\)", src).group(1)) == 8.0
    assert float(re.search(r"declare_parameter\('grasp_more_back_v', ([\d.]+)\)", src).group(1)) == 0.12
    cmd, done = gp.more_search_command(0.0, 0.5, 0.12)
    assert abs(cmd.linear.x + 0.12) < 1e-9 and not done
    assert gp.wait_for_more(7.9, 8.0) == 'WAIT' and gp.wait_for_more(8.0, 8.0) == 'LEAVE'
