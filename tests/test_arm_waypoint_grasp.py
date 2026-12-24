"""Fixed-pose waypoint grab (igvc_planning/arm_waypoint_grasp.py): fixed poses, slots, the stage FSM with the grip check by current or
by time, slip and re-grip (once by default), driven against the Mega ramp mirror (igvc_simulation/arm_ramp.py) as the arm.
What this does NOT prove: the Gazebo pick (s4b_vision_grasp.py), real servos, a real grip sensor."""
import math
import os
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
for pkg in ('igvc_planning', 'igvc_simulation', 'igvc_description'):
    sys.path.insert(0, os.path.join(ROOT, 'src', pkg))

awg = pytest.importorskip('igvc_planning.arm_waypoint_grasp')
from igvc_planning.grasp_plan import STOW, ARM_BASE_Z, geo  # noqa: E402
from igvc_simulation.arm_ramp import Ramp, defaults_from_geometry  # noqa: E402

TARGET = awg.nominal_target(0.29, 0.33, 0.12, ARM_BASE_Z)


def stages_for(slot):
    qs, bad = awg.fixed_poses(TARGET, slot)
    assert qs is not None, bad
    return awg.waypoint_stages(qs)


def test_nominal_target_and_default_slots_are_reachable_on_the_deck():
    assert TARGET == pytest.approx((0.29, 0.0, 0.04))
    assert awg.usable_slots(TARGET, awg.DEFAULT_SLOTS) == list(awg.DEFAULT_SLOTS)
    a, b = awg.DEFAULT_SLOTS
    assert math.hypot(a[0] - b[0], a[1] - b[1]) >= 0.07 + 0.01          # 7 cm payloads do not touch


def test_slots_from_flat():
    assert awg.slots_from_flat([0.0, 0.1, 0.02, -0.19]) == ((0.0, 0.1), (0.02, -0.19))
    assert awg.slots_from_flat([]) == awg.DEFAULT_SLOTS and awg.slots_from_flat([1.0]) == awg.DEFAULT_SLOTS


def test_poses_are_fixed_not_from_the_camera():
    q1, _ = awg.fixed_poses(TARGET, awg.DEFAULT_SLOTS[0])
    q2, _ = awg.fixed_poses(TARGET, awg.DEFAULT_SLOTS[0])
    assert q1 == q2 and q1['grasp'][0] == pytest.approx(0.0)


class Arm:
    """The Mega ramp mirror as the arm, with a grip current model."""

    def __init__(self, sensor=True, holds=True):
        self.r = Ramp(**defaults_from_geometry(geo))
        self.sensor, self.holds, self.drop_at = sensor, holds, None
        self.t = 0

    def fb(self):
        closing = bool(self.r.active[1])
        amps = 0.05
        if self.sensor and closing and self.holds and self.r.grip_fraction() > 0.5:
            amps = 0.9
        if self.drop_at is not None and self.t >= self.drop_at:
            amps = 0.05
        return awg.Feedback(self.r.joints_rad(), self.r.grip_closed_state(), amps if self.sensor else float('nan'), self.sensor,
                            self.r.grip_contact, self.r.moving(), True, self.r.frozen), int(amps * 20 + 0.5) if self.sensor else -1

    def tick(self, q, close):
        self.r.command(q, close)
        _, ca = self.fb()
        for _ in range(5):
            self.r.step(20, ca)
        self.t += 1


def run(runner, arm, max_ticks=3000):
    names = []
    for _ in range(max_ticks):
        fb, _ = arm.fb()
        q, close, status, name = runner.step(fb)
        if not names or names[-1] != name:
            names.append(name)
        if status != 'RUNNING':
            return status, names
        arm.tick(q, close)
    return 'TIMEOUT', names


def test_full_sequence_with_current_sensor():
    runner = awg.WaypointGraspRunner(stages_for(awg.DEFAULT_SLOTS[0]))
    status, names = run(runner, Arm(sensor=True))
    assert status == 'DONE' and runner.grip_mode == 'current' and runner.regrips == 0
    assert names == ['APPROACH', 'PRE', 'REACH', 'CLOSE', 'LIFT', 'TRANSIT', 'HOLD_PRE', 'PLACE', 'RELEASE', 'RETREAT', 'SWING', 'STOW']


def test_grip_check_by_time_without_sensor():
    runner = awg.WaypointGraspRunner(stages_for(awg.DEFAULT_SLOTS[1]))
    status, _ = run(runner, Arm(sensor=False))
    assert status == 'DONE' and runner.grip_mode == 'time'


def test_empty_grip_regrips_once_then_fails():
    runner = awg.WaypointGraspRunner(stages_for(awg.DEFAULT_SLOTS[0]), regrip_max=1)
    status, names = run(runner, Arm(sensor=True, holds=False))
    assert status.startswith('FAILED: grip check failed') and runner.regrips == 1
    assert names.count('CLOSE') == 2 and names.count('PRE') == 2


def test_slip_while_carrying_regrips():
    arm = Arm(sensor=True)
    runner = awg.WaypointGraspRunner(stages_for(awg.DEFAULT_SLOTS[0]), regrip_max=1)
    for _ in range(3000):                       # run until the lift starts, then the payload slips out
        fb, _ = arm.fb()
        q, close, status, name = runner.step(fb)
        if name == 'LIFT' and arm.drop_at is None:
            arm.drop_at = arm.t + 2
        if name == 'PRE' and arm.drop_at is not None and runner.regrips == 1:
            arm.drop_at = 10 ** 9               # the re-grip holds
            arm.t = 0
        arm.tick(q, close)
        if status != 'RUNNING':
            break
    assert runner.regrips == 1 and any('slip in LIFT' in e for e in runner.events) and status == 'DONE'


def test_regrip_zero_fails_at_once():
    runner = awg.WaypointGraspRunner(stages_for(awg.DEFAULT_SLOTS[0]), regrip_max=0)
    status, _ = run(runner, Arm(sensor=True, holds=False))
    assert status.startswith('FAILED') and runner.regrips == 0


def test_frozen_arm_does_not_time_out():
    st = stages_for(awg.DEFAULT_SLOTS[0])
    runner = awg.WaypointGraspRunner(st)
    fb = awg.Feedback(list(STOW), frozen=True)
    for _ in range(st[0].timeout + 50):
        _, _, status, _ = runner.step(fb)
    assert status == 'RUNNING'


def test_stage_timeouts_cover_the_ramp_time():
    st = stages_for(awg.DEFAULT_SLOTS[0])
    prev = list(STOW)
    for s in st:
        assert s.timeout >= awg.ramp_ticks(prev, s.q) + s.dwell
        prev = s.q


def test_area_full():
    assert awg.area_full(2, 2) and not awg.area_full(1, 2)


def test_rim_is_cleared_on_the_whole_carry_and_place_path():
    """Owner 2026-12-23: payload-area rim (ASSUMED 3 cm x 5 mm). Every default slot is reachable and the arm path clears the rim."""
    assert awg.RIM_ON and len(awg.rim_boxes()) == 6
    for slot in awg.DEFAULT_SLOTS:
        qs, bad = awg.fixed_poses(TARGET, slot)
        assert qs is not None, bad
        assert awg.path_rim_clearance(qs) >= 0.005


def test_old_edge_slot_does_not_fit_inside_the_rim():
    """(0.02, 0.19): the 7 cm payload edge reaches 0.225 m = the deck edge, inside the rim's outer wall: not a usable slot."""
    assert awg.usable_slots(TARGET, [(0.02, 0.19)]) == []


def test_station_gap_threshold():
    sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_perception'))
    lon = pytest.importorskip('igvc_perception.lidar_obstacle_node')
    assert lon.station_gap(0.25, 0.12, True) == 0.12 and lon.station_gap(0.25, 0.12, False) == 0.25
    assert lon.station_gap(0.25, 0.0, True) == 0.25


def slip_run(slip_stage, recovers=False, regrip_max=1):
    """Drop the grip current once in slip_stage. Returns (runner, status, trace of (name, q, close, arm_q))."""
    arm = Arm(sensor=True)
    runner = awg.WaypointGraspRunner(stages_for(awg.DEFAULT_SLOTS[0]), regrip_max=regrip_max)
    trace, status, dropped = [], 'RUNNING', False
    for _ in range(3000):
        fb, _ = arm.fb()
        q, close, status, name = runner.step(fb)
        trace.append((name, list(q), close, list(fb.q)))
        if name == slip_stage and not dropped:
            arm.drop_at, dropped = arm.t, True
        if (name == 'SET_OPEN') or (recovers and runner.slip_stage and name == 'PLACE'):
            arm.drop_at = None
        if status != 'RUNNING':
            break
        arm.tick(q, close)
    return runner, status, trace


def test_slip_in_lift_sets_back_closed_then_opens_at_the_grasp_pose():
    runner, status, trace = slip_run('LIFT')
    grasp = runner.stages[runner._index('REACH')].q
    names = [n for k, (n, *_) in enumerate(trace) if k == 0 or trace[k - 1][0] != n]
    assert status == 'DONE' and runner.regrips == 1
    i = names.index('SET_BACK')
    assert names[i - 1:i + 3] == ['LIFT', 'SET_BACK', 'SET_OPEN', 'PRE']
    for k in range(1, len(trace)):
        name, q, close, arm_q = trace[k]
        if not close and trace[k - 1][2]:                  # every open command: at the grasp pose or at the place pose
            assert name in ('SET_OPEN', 'RELEASE'), name
            want = grasp if name == 'SET_OPEN' else runner.stages[runner._index('PLACE')].q
            assert max(abs(a - b) for a, b in zip(arm_q, want)) <= runner.tol


def test_slip_in_lift_without_regrips_left_fails_closed():
    _, status, trace = slip_run('LIFT', regrip_max=0)
    assert status.startswith('FAILED: slip in LIFT') and trace[-1][2]


@pytest.mark.parametrize('stage', ['TRANSIT', 'HOLD_PRE', 'PLACE'])
def test_slip_while_swinging_stays_closed_and_reports_the_loss(stage):
    runner, status, trace = slip_run(stage)
    assert status.startswith('FAILED: payload lost') and runner.regrips == 0
    after = trace[[n for n, *_ in trace].index(stage):]
    assert all(close for name, _, close, _ in after if name in awg.CARRY_STAGES)
    assert [n for n, *_ in after].count('PRE') == 0 and after[-1][0] == 'STOW'


def test_slip_that_recovers_by_the_place_pose_is_done():
    runner, status, _ = slip_run('TRANSIT', recovers=True)
    assert status == 'DONE' and any('slip in TRANSIT' in e for e in runner.events)
