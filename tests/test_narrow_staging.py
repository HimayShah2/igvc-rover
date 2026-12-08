"""Staging before a narrow zone (narrow_staging.py): pure state machine, closed loop on a kinematic rover, and the planner trigger."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.narrow_staging import NarrowStaging, stage_geometry  # noqa: E402

ZONE = (14.15, -3.1, 17.5, -1.9)          # bridge deck: axis y = -2.5, +x


class Rover:
    """Kinematic rover; `centre_y` is the TRUE opening centre (odom frame can differ: pose error)."""

    def __init__(self, x, y, yaw, centre_y=-2.5):
        self.x, self.y, self.yaw, self.centre_y = x, y, yaw, centre_y

    def step(self, v, w, dt=0.1):
        self.yaw += w * dt
        self.x += v * dt * math.cos(self.yaw)
        self.y += v * dt * math.sin(self.yaw)

    def moff(self):
        return self.centre_y - self.y        # centre left of the rover (axis along +x, rover yaw ~ 0)


def run(st, r, goal_follow=True, meas=True, t_max=120.0, in_zone=False, hook=None):
    """Drive the state machine until ready / hold. Returns (final state, time, visited states)."""
    t, seen = 0.0, []
    while t < t_max:
        out = st.update(t, r.x, r.y, r.yaw, r.moff() if meas else None, in_zone)
        if st.state not in seen:
            seen.append(st.state)
        if st.state in ('ready', 'hold'):
            break
        if out.goal is not None:
            gx, gy = out.goal                       # stand-in for the normal planner: straight at the goal
            d = math.hypot(gx - r.x, gy - r.y)
            ang = math.atan2(gy - r.y, gx - r.x)
            e = math.atan2(math.sin(ang - r.yaw), math.cos(ang - r.yaw))
            r.step(0.3 if abs(e) < 0.3 else 0.0, max(-0.8, min(0.8, 2.0 * e)))
        else:
            r.step(out.v, out.w)
        if hook:
            hook(t, st, r)
        t += 0.1
    return st.state, t, seen


def test_geometry_entry_and_staging_point():
    ux, uy, ex, ey, sx, sy = stage_geometry(ZONE, 10.0, -2.0, 1.2)
    assert (ux, uy) == (1.0, 0.0) and abs(ex - 14.15) < 1e-9 and abs(ey + 2.5) < 1e-9 and abs(sx - 12.95) < 1e-9
    ux, uy, ex, ey, sx, sy = stage_geometry(ZONE, 18.0, -2.0, 1.2)       # coming from the far end
    assert ux == -1.0 and abs(ex - 17.5) < 1e-9 and abs(sx - 18.7) < 1e-9


def test_aligned_pass_turns_off_the_ramp_and_goes_ready():
    st = NarrowStaging()
    r = Rover(13.36, -2.46, math.radians(-125.0), centre_y=-2.46)       # the r3 map 1 case: 120 deg wrong, at the ramp foot
    st.begin(ZONE, r.x, r.y, 0.0)
    s, t, seen = run(st, r)
    assert s == 'ready' and 'turn' in seen and 'measure' in seen and 'align_turn' not in seen
    assert abs(r.yaw) < math.radians(5.0) and r.x < 14.15 - 0.5         # turned on flat ground, never near the ramp foot
    assert st.measured_ok and abs(st.shift - 0.04) < 0.02


def test_offset_needs_one_realign():
    st = NarrowStaging()
    r = Rover(12.95, -2.82, 0.0, centre_y=-2.50)                         # 0.32 m right of the bridge line
    st.begin(ZONE, r.x, r.y, 0.0)
    s, t, seen = run(st, r)
    assert s == 'ready' and 'align_turn' in seen and 'align_drive' in seen
    assert abs(r.y + 2.5) < 0.08 and abs(r.yaw) < math.radians(6.0)
    assert r.x < 14.15 - 0.4                                             # the S-move stayed on flat ground


def test_max_tries_then_goes_on_with_the_best_offset():
    st = NarrowStaging(max_tries=2)
    r = Rover(12.95, -2.82, 0.0)
    st.begin(ZONE, r.x, r.y, 0.0)
    r.moff = lambda: 0.3                                                 # the opening never gets closer
    s, t, seen = run(st, r)
    assert s == 'ready' and st.tries == 2 and 'after 2 re-aligns' in st.last_msg


def test_no_measurement_falls_back_to_the_map_line_in_time():
    st = NarrowStaging(measure_timeout_s=4.0)
    r = Rover(12.95, -2.5, 0.0)
    st.begin(ZONE, r.x, r.y, 0.0)
    s, t, seen = run(st, r, meas=False)
    assert s == 'ready' and not st.measured_ok and st.shift is None and 'no measurement' in st.last_msg
    assert t < 20.0                                                      # never holds forever


def test_guard_retry_goes_back_to_the_staging_point_then_remeasures():
    st = NarrowStaging()
    r = Rover(12.95, -2.5, 0.0)
    st.begin(ZONE, r.x, r.y, 0.0)
    run(st, r)
    assert st.state == 'ready'
    r.x, r.y = 14.6, -2.7                                                # on the ramp, stalled on the curb end
    assert st.retreat(100.0, 'guard hit') is True and st.state == 'retreat'
    t = 100.0
    while st.state == 'retreat' and t < 140.0:
        out = st.update(t, r.x, r.y, r.yaw, None, True)
        r.step(out.v, out.w)
        assert out.w == 0.0 and out.v <= 0.0                             # reverse straight
        t += 0.1
    assert r.x <= 12.95 + 0.15 and st.state == 'turn'                    # at the staging point, not 0.25 m back
    r.centre_y = -2.6
    seen = []
    while st.state not in ('ready', 'hold') and t < 200.0:
        out = st.update(t, r.x, r.y, r.yaw, r.moff(), False)
        r.step(out.v, out.w)
        if st.state not in seen:
            seen.append(st.state)
        t += 0.1
    assert st.state == 'ready' and 'measure' in seen


def test_retries_are_bounded_then_hold_and_one_more_round():
    st = NarrowStaging(max_retries=2, hold_s=15.0)
    r = Rover(12.95, -2.5, 0.0)
    st.begin(ZONE, r.x, r.y, 0.0)
    run(st, r)
    st.state = 'ready'
    assert st.retreat(10.0, 'a') and st.state == 'retreat'
    st.state = 'ready'
    assert st.retreat(20.0, 'b') and st.state == 'retreat'
    st.state = 'ready'
    assert st.retreat(30.0, 'c') is False and st.state == 'hold' and 'used up' in st.last_msg
    out = st.update(35.0, 12.95, -2.5, 0.0, None, False)
    assert (out.v, out.w) == (0.0, 0.0) and st.state == 'hold'            # holds
    st.update(50.0, 12.95, -2.5, 0.0, None, False)
    assert st.state == 'turn'                                            # hold over: one more bounded round


def test_blocked_rear_ends_the_retreat():
    st = NarrowStaging()
    st.begin(ZONE, 13.5, -2.5, 0.0)
    st.state, st.t_state = 'retreat', 0.0
    out = st.update(0.5, 14.6, -2.5, 0.0, None, True, rear_ok=False)
    assert (out.v, out.w) == (0.0, 0.0) and st.state == 'turn'


def test_past_the_staging_point_facing_the_bridge_reverses_instead_of_turning_around():
    st = NarrowStaging()
    st.begin(ZONE, 13.4, -2.5, 0.0)
    out = st.update(0.1, 13.4, -2.5, 0.1, None, False)
    assert st.state == 'retreat' and out.goal is None


def test_bad_state_test():
    st = NarrowStaging()
    assert st.bad_state(math.radians(30.0), 0.0) and st.bad_state(0.0, 0.3) and not st.bad_state(0.1, 0.1)


# ---- planner trigger (no ROS): never stage when inside / next to a zone already
from igvc_planning.local_planner_node import LocalPlannerNode  # noqa: E402


class _P:
    def __init__(self, v):
        self.value = v


class _Log:
    def info(self, *a, **k):
        pass


def _node(narrow):
    n = object.__new__(LocalPlannerNode)
    par = dict(narrow_stage_enabled=True, narrow_entry_m=1.5, narrow_stage_trigger_m=4.0, narrow_stage_dist_m=1.2, narrow_stage_tol_m=0.06,
               narrow_stage_measure_s=1.0, narrow_stage_measure_timeout_s=4.0, narrow_stage_max_tries=3, narrow_stage_retries=2,
               narrow_stage_hold_s=15.0, narrow_stage_meas_ahead_m=2.5, narrow_stage_retreat_max_m=3.0, narrow_stage_bad_yaw_deg=25.0,
               narrow_stage_bad_cross_m=0.22, narrow_half_gap_m=0.6, narrow_gap_tol_m=0.2, narrow_meas_min_pts=4)
    n.get_parameter = lambda k: _P(par[k])
    n.get_logger = lambda: _Log()
    n.narrow, n.paused, n.narrow_on, n.prev_target, n.goal_tol = narrow, False, False, (9.0, -2.5), 0.25
    n.stage, n.stage_latch, n.stage_near, n.nar_last = NarrowStaging(), None, False, (0.0, 0.0)
    n.scan_t, n.scan_pts = None, np.zeros((0, 2))
    return n


def test_planner_starts_staging_before_the_zone_not_inside_it():
    n = _node([ZONE, (17.3, -3.2, 23.2, -1.8)])
    out = n._stage_step(11.0, -2.3, 0.0, 13.4, -2.5, 0.0)                # before the bridge, goal CP3a next to the zone
    assert n.stage.state == 'goto' and out.goal is not None and abs(out.goal[0] - 12.95) < 1e-6
    n2 = _node([ZONE, (17.3, -3.2, 23.2, -1.8)])
    assert n2._stage_step(15.0, -2.5, 0.0, 16.0, -2.5, 0.0) is None and n2.stage.state == 'idle'   # on the deck
    assert n2._stage_step(17.4, -2.5, 0.0, 20.0, -2.5, 0.0) is None and n2.stage.state == 'idle'   # in the chained overlap
    n3 = _node([ZONE])
    n3.narrow_on = True
    assert n3._stage_step(13.0, -2.5, 0.0, 16.0, -2.5, 0.0) is None                                  # narrow mode already on
    n4 = _node([ZONE])
    assert n4._stage_step(2.0, 0.0, 0.0, 3.0, 0.0, 0.0) is None and not n4.stage_near               # far away
    n5 = _node([ZONE])
    n5.get_parameter = lambda k: _P(False if k == 'narrow_stage_enabled' else 1.5)
    assert n5._stage_step(11.0, -2.3, 0.0, 13.4, -2.5, 0.0) is None                                  # switched off


def test_staging_is_latched_per_crossing():
    n = _node([ZONE])
    n._stage_step(11.0, -2.5, 0.0, 13.4, -2.5, 0.0)
    n.stage.state = 'ready'
    assert n._stage_step(13.0, -2.5, 0.0, 16.0, -2.5, 1.0) is None and n.stage.state == 'ready'
    n.stage.reset()                                                      # e.g. after the retreat budget: the latch keeps it from restarting
    assert n._stage_step(12.0, -2.5, 0.0, 16.0, -2.5, 2.0) is None


def test_goto_never_waits_forever_and_arrives_before_the_planner_goal_tolerance():
    st = NarrowStaging(goto_timeout_s=30.0)
    st.begin(ZONE, 11.0, -2.5, 0.0)
    st.goto_tol_m = 0.15
    assert st.update(1.0, 12.95 - 0.12, -2.5, 0.0, None, False).goal is None and st.state == 'turn'   # arrived (planner goal_tol is 0.07)
    st2 = NarrowStaging(goto_timeout_s=30.0)
    st2.begin(ZONE, 11.0, -2.5, 0.0)
    assert st2.update(10.0, 11.0, -2.9, 0.0, None, False).goal is not None
    st2.update(31.0, 11.0, -2.9, 0.0, None, False)
    assert st2.state == 'turn' and 'timed out' in st2.last_msg
