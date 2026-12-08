"""Blocked-nose recovery helpers: reverse first, one side, no flip-flop (PoC bench r3 map 2 barrel deadlock)."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.approach_limits import turn_speed_cap
from igvc_planning.detour_recovery import (SideLock, choose_side, nose_gap_ahead, rev_commit_tick, reverse_needed,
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
