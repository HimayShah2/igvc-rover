"""ModeArbiter: one owner of /cmd_vel per cycle; priorities, change-only logging, stall release."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.local_planner_node import ModeArbiter  # noqa: E402


def test_priority_order():
    a = ModeArbiter()
    assert a.select(0.0, {})[0] == 'NORMAL'
    assert a.select(0.1, {'RECOVERY': 'escape waypoint'})[0] == 'RECOVERY'
    assert a.select(0.2, {'RECOVERY': 'x', 'CORRIDOR': 'walls'})[0] == 'CORRIDOR'
    assert a.select(0.3, {'RECOVERY': 'x', 'CORRIDOR': 'walls', 'NARROW': 'zone'})[0] == 'NARROW'     # narrow > corridor > recovery
    assert a.select(0.4, {'HEADING': 'h', 'RECOVERY': 'x'})[0] == 'HEADING'
    assert a.note(0.5, 'SAFETY_STOP', 'no scan')[0] == 'SAFETY_STOP'


def test_log_message_only_on_change():
    a = ModeArbiter()
    m = a.select(0.0, {'CORRIDOR': 'both walls fitted'})[1]
    assert m == 'mode: NORMAL -> CORRIDOR (both walls fitted)'
    assert all(a.select(t, {'CORRIDOR': 'both walls fitted'})[1] is None for t in (0.1, 0.2, 5.0))
    assert a.select(6.0, {})[1] == 'mode: CORRIDOR -> NORMAL (nothing else wants control)'


def test_stall_release_after_release_time_and_reset_on_motion():
    a = ModeArbiter(4.0)
    a.select(0.0, {'CORRIDOR': 'w'})
    assert not a.stalled(0.0, 0.0) and not a.stalled(3.9, 0.0)
    assert a.stalled(4.2, 0.0)
    assert not a.stalled(4.3, 0.1)                 # moved: timer restarts
    assert not a.stalled(8.0, 0.0)
    assert a.stalled(12.5, 0.0)


def test_mode_change_restarts_the_stall_timer():
    a = ModeArbiter(4.0)
    a.select(0.0, {'NARROW': 'z'})
    a.stalled(0.0, 0.0)
    a.select(3.0, {'CORRIDOR': 'w'})
    assert not a.stalled(5.0, 0.0)                 # only 2 s since the corridor took over (timer starts at its first still cycle)
