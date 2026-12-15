"""Route waypoint inside the clearance zone of a live obstacle (box_dy08): slide, skip, or hold (never move NAV STOP / PARK)."""
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_planning'))

from igvc_planning.waypoint_clear import blocked, is_protected, resolve_waypoint  # noqa: E402

BOX = (6.5, 0.8, 0.3)     # box_dy08: 0.6 m box centre on the route frame, r 0.3
ROUTE = [(4.7, 1.1, 'Detour 1 up'), (6.0, 1.1, 'Detour 2 beside static box'), (7.4, 1.0, 'Detour 3 past box'), (7.7, 0.1, 'Back to y 1.6')]


def test_free_waypoint_is_ok():
    a, p, o = resolve_waypoint(ROUTE, 0, [BOX])
    assert a == 'ok' and p == (4.7, 1.1) and o is None


def test_blocked_waypoint_slides_to_nearest_free_route_point():
    assert blocked((6.0, 1.1), [BOX], 0.45) is not None
    a, p, o = resolve_waypoint(ROUTE, 1, [BOX])
    assert a == 'slide' and o == BOX
    assert blocked(p, [BOX], 0.45) is None                       # free
    assert math.hypot(p[0] - 6.0, p[1] - 1.1) <= 1.0 + 1e-9      # within reach
    # the point lies on a leg of the route
    on_in = abs((p[1] - 1.1)) < 1e-6 and 4.7 <= p[0] <= 6.0
    on_out = abs((p[1] - 1.1) * 1.4 - (p[0] - 6.0) * (-0.1)) < 1e-6
    assert on_in or on_out


def test_slide_is_nearest_not_first():
    a, p, _ = resolve_waypoint(ROUTE, 1, [BOX], step_m=0.05)
    # no free route point is closer than the returned one
    d = math.hypot(p[0] - 6.0, p[1] - 1.1)
    for k in range(1, int(d / 0.05)):
        q = (6.0 - 0.05 * k, 1.1)
        assert blocked(q, [BOX], 0.45) is not None


def test_via_point_skipped_when_nothing_free_in_reach():
    big = [(6.0, 1.1, 2.0)]
    a, p, o = resolve_waypoint(ROUTE, 1, big, max_slide_m=0.5)
    assert a == 'skip'


def test_last_waypoint_is_held_not_skipped():
    a, p, o = resolve_waypoint(ROUTE, 3, [(7.7, 0.1, 2.0)], max_slide_m=0.3)
    assert a == 'hold' and p == (7.7, 0.1)


def test_nav_stop_and_park_are_never_moved():
    for desc in ('Nav Stop dwell=4 depth=2.0', 'Parking Bay yaw=0 depth=2.5', 'Parking Approach yaw=0', 'Leg dwell=2'):
        assert is_protected(desc)
        wps = [(0.0, 0.0, 'Start'), (2.0, 0.0, desc), (4.0, 0.0, 'End')]
        a, p, o = resolve_waypoint(wps, 1, [(2.1, 0.0, 0.2)])
        assert a == 'hold' and p == (2.0, 0.0) and o is not None


def test_first_waypoint_uses_prev_xy():
    wps = [(2.0, 0.0, 'Leg 1')]
    a, p, _ = resolve_waypoint(wps, 0, [(2.0, 0.0, 0.1)], prev_xy=(0.0, 0.0))
    assert a == 'slide' and p[0] < 2.0 and blocked(p, [(2.0, 0.0, 0.1)], 0.45) is None


def test_no_obstacles_never_changes_anything():
    for i in range(len(ROUTE)):
        assert resolve_waypoint(ROUTE, i, [])[0] == 'ok'


def test_no_stuck_while_progress_is_made():
    from igvc_planning.waypoint_clear import StuckTracker
    t = StuckTracker(5.0, 0.15)
    d = 4.0
    for k in range(200):                       # 0.1 s ticks, 0.05 m per tick closer: never stuck
        assert not t.update(k * 0.1, 3, d)
        d -= 0.05 if d > 0.5 else 0.0
        if d <= 0.5:
            d = 4.0                            # (new leg of the same index would reset anyway)
            t.reset()


def test_stuck_after_stuck_time_and_reset_on_new_waypoint():
    from igvc_planning.waypoint_clear import StuckTracker
    t = StuckTracker(5.0, 0.15)
    res = [t.update(k * 0.1, 3, 2.0 - 0.01 * (k % 3)) for k in range(80)]    # dithering inside 0.15 m
    assert not any(res[:49]) and res[51] and res[-1]
    assert not t.update(8.1, 4, 2.0)                                          # a new waypoint starts a new window
    t.reset()
    assert not t.update(8.2, 4, 2.0)
    assert not StuckTracker(5.0, 0.15).update(100.0, 1, 1.0)


def test_pause_gap_resets_window():
    from igvc_planning.waypoint_clear import StuckTracker
    t = StuckTracker(5.0, 0.15)
    t.update(0.0, 1, 2.0)
    assert not t.update(9.0, 1, 2.0)           # 9 s gap = hold / pause, not a stall
