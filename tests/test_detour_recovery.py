"""Blocked-nose recovery helpers: reverse first, one side, no flip-flop (PoC bench r3 map 2 barrel deadlock)."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.approach_limits import turn_speed_cap
from igvc_planning.detour_recovery import (SideLock, choose_side, pref_side, pref_value, nose_gap_ahead, rev_commit_tick, reverse_needed,
                                           side_commit_extend)

HL, HW = 0.477, 0.367


def test_nose_gap_from_the_barrel_log():
    assert abs(nose_gap_ahead([[0.60, 0.07, 0.1]], HL, HW) - 0.123) < 1e-3
    assert nose_gap_ahead([[2.0, 1.5, 0.1]], HL, HW) == float('inf')      # beside the strip
    assert nose_gap_ahead([[-0.6, 0.0, 0.1]], HL, HW) == float('inf')     # behind
    assert nose_gap_ahead([], HL, HW) == float('inf')


def test_blocked_nose_reverses_first():
    d, st = reverse_needed(0.12, 0.7, rear_free=1.5, max_rev=1.0)
    assert st == 'ok' and abs(d - 0.58) < 1e-6


def test_reverse_is_cut_to_the_free_rear_and_the_cap():
    assert reverse_needed(0.0, 1.5, rear_free=3.0, max_rev=1.0)[0] == 1.0
    d, st = reverse_needed(0.1, 0.7, rear_free=0.3, max_rev=1.0)
    assert st == 'ok' and abs(d - 0.3) < 1e-9


def test_no_room_behind_or_room_already_there():
    assert reverse_needed(0.1, 0.7, rear_free=0.05, max_rev=1.0)[1] == 'no_room'
    assert reverse_needed(0.9, 0.7, rear_free=1.0, max_rev=1.0)[1] == 'not_needed'


def test_reverse_runs_to_its_distance_not_to_the_first_free_arc():
    assert rev_commit_tick(0.05, 0.6, 0.5, 6.0, True) == 'go'          # the 0.05 m abort of the log
    assert rev_commit_tick(0.59, 0.6, 3.0, 6.0, True) == 'done'
    assert rev_commit_tick(0.2, 0.6, 3.0, 6.0, False) == 'rear_blocked'
    assert rev_commit_tick(0.2, 0.6, 7.0, 6.0, True) == 'timeout'


def test_side_is_the_larger_legal_gap():
    assert choose_side(0.12, 0.40) == -1.0
    assert choose_side(0.50, 0.40) == 1.0
    assert choose_side(0.30, 0.32, tie=-1.0) == -1.0                    # within min_diff: tie


def test_side_lock_does_not_flip_flop():
    lk = SideLock()
    assert lk.set(-1.0, 0.0, 8.0) == -1.0
    for t in np.arange(0.1, 8.0, 0.1):                                  # left / right asked every cycle: the first side stays
        assert lk.set(1.0 if int(t * 10) % 2 else -1.0, float(t), 8.0) == -1.0
        assert lk.get(float(t)) == -1.0
    assert lk.get(8.5) == 0.0                                           # only expiry frees it
    assert lk.set(1.0, 8.5, 8.0) == 1.0


def test_side_commit_outlives_its_timer_while_the_same_barrel_blocks():
    c = dict(side=-1.0, wx=2.95, wy=-4.6, until=14.0)
    c2 = side_commit_extend(c, (2.96, -4.62), 15.0, 14.0, 0.0, 120.0)
    assert c2 is not None and c2['side'] == -1.0 and c2['until'] > 15.0   # 14 s expiry of the log: kept
    assert side_commit_extend(c, (2.95, -2.0), 15.0, 14.0, 0.0, 120.0) is None   # another obstacle: new decision
    assert side_commit_extend(c, (2.95, -4.6), 130.0, 14.0, 0.0, 120.0) is None  # bounded: after max_total_s a new decision


def test_evasion_arcs_stay_available_at_the_turn_cap():
    # the turn cap keeps max_w arcs at turn_cap_v (0.2 m/s): the 0.1 and 0.2 m/s samples still exist, so a crawl turn is offered
    assert turn_speed_cap(1.4, 0.6, 1.4) >= 0.2 - 1e-9
    assert turn_speed_cap(1.4, 0.6, 1.4, 0.9, 0.2) > 0.1


# ---- node integration (the real planner node inside the 2D course sim, no Gazebo)
import pytest  # noqa: E402

pytest.importorskip('rclpy')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'sim2d'))
cs = pytest.importorskip('course_sim')


def _plan():
    sim = cs.Sim(0, 'warmup', 0.0, ['movers_enabled:=false'], False)
    sim.place(0.0)
    sim.plan.get_logger().set_level(40)
    return sim.plan


def _barrel(front_gap, d=0.0, plan=None):
    x0 = plan.HALF_L + front_gap + 0.25
    return np.array([[x0 - 0.25, d, 0.05], [x0, d - 0.2, 0.05], [x0, d + 0.2, 0.05]])


def test_node_blocked_nose_reverses_the_full_distance_then_holds_one_side():
    p = _plan()
    p.meas_speed = 0.0
    obs = _barrel(0.12, 0.0, p)
    t = 100.0
    rx = 0.0
    assert p._rev_commit_step(rx, 0.0, 0.0, obs, 5.0, t, False, False) is None      # standing still: needs rev_commit_still_s first
    t += 2.0
    cmd = p._rev_commit_step(rx, 0.0, 0.0, obs, 5.0, t, False, False)
    assert cmd is not None and cmd[0] < 0.0 and cmd[1] == 0.0                        # straight reverse, not an arc
    assert p.rev_commit is not None and p.rev_commit['dist'] > 0.4
    side = p.rev_commit['side']
    assert side in (-1.0, 1.0) and p.side_lock.get(t) == side
    dist = p.rev_commit['dist']
    for k in range(1, 60):                                                            # drive back; arc scoring is not consulted
        t += 0.1
        rx = -0.02 * k
        obs_k = obs.copy()
        obs_k[:, 0] -= rx                                                             # obstacle moves away in the rover frame
        cmd = p._rev_commit_step(rx, 0.0, 0.0, obs_k, 5.0, t, False, False)
        if cmd is None:
            break
        assert cmd[0] < 0.0
    assert p.rev_commit is None and abs(rx) >= dist - 0.03 and abs(rx) > 0.4        # not the 0.05 m abort of the log
    assert p.detour is not None and p.detour[0] * side > 0.0
    assert p.side_lock.get(t) == side                                                 # side still held for side_hold_s


def test_node_far_obstacle_or_moving_rover_does_not_reverse():
    p = _plan()
    p.meas_speed = 0.0
    obs = _barrel(1.5, 0.0, p)
    for t in (100.0, 103.0):
        assert p._rev_commit_step(0.0, 0.0, 0.0, obs, 5.0, t, False, False) is None
    p2 = _plan()
    p2.meas_speed = 0.3
    obs = _barrel(0.12, 0.0, p2)
    for t in (100.0, 103.0):
        assert p2._rev_commit_step(0.0, 0.0, 0.0, obs, 5.0, t, False, False) is None


def test_node_tries_are_bounded():
    p = _plan()
    p.meas_speed = 0.0
    obs = _barrel(0.12, 0.0, p)
    starts, t = 0, 100.0
    for _ in range(8):
        t += 2.0
        p.still_since = t - 5.0
        p.rev_commit = None
        if p._rev_commit_step(0.0, 0.0, 0.0, obs, 5.0, t, False, False) is not None:
            starts += 1
    assert starts == 3                                                                # rev_commit_max_tries


def test_side_preference_left_only_when_both_gaps_pass():
    need = 2 * HW + 0.14
    assert pref_value('left') == 1.0 and pref_value('right') == -1.0 and pref_value('none') == 0.0
    assert pref_side(1.0, 0.95, 1.40, need) == 1.0                       # both passable: left although the right is wider
    assert pref_side(1.0, 0.60, 1.40, need) is None                      # left too narrow: the caller takes the right
    assert choose_side(0.95, 1.40, pref=1.0, min_gap=need) == 1.0
    assert choose_side(0.60, 1.40, pref=1.0, min_gap=need) == -1.0
    assert choose_side(0.30, 0.32, tie=-1.0, pref=1.0, min_gap=need) == 1.0     # equal gaps: preference beats the tie
    assert choose_side(0.12, 0.40) == -1.0                               # default unchanged


def test_tie_side_no_hidden_left_default():
    from igvc_planning.detour_recovery import tie_side
    assert tie_side(prev=-1.0, away=1.0, centre=1.0) == -1.0      # the earlier choice wins
    assert tie_side(prev=0.0, away=1.0, centre=-1.0) == -1.0      # else the side nearer the lane centre
    assert tie_side(prev=0.0, away=-1.0, centre=0.0) == -1.0      # else away from the blocker
    assert tie_side() == 1.0                                       # only a perfectly symmetric scene with no history


def test_choose_side_equal_gaps_keep_the_previous_side():
    assert choose_side(0.30, 0.32, tie=1.0, prev=-1.0) == -1.0
    assert choose_side(0.30, 0.32, tie=-1.0, prev=1.0) == 1.0
    assert choose_side(0.30, 0.32, tie=0.0, prev=-1.0) == -1.0
    assert choose_side(0.30, 0.32, tie=0.0, prev=0.0) == 1.0       # symmetric, no history, no blocker offset
    assert choose_side(0.12, 0.40, prev=1.0) == -1.0               # a clear difference beats the history
    assert choose_side(0.30, 0.32, tie=-1.0, pref=1.0, min_gap=0.0) == 1.0   # 'left' preference still wins when set
