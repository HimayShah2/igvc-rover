"""Staging from the FIRST pick (TaskStateMachineNode._plan_staging, FIND after staging), run on a stand-in node: no ROS graph."""
import math
import os
import sys
import types

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
for pkg in ('igvc_planning', 'igvc_description'):
    sys.path.insert(0, os.path.join(ROOT, 'src', pkg))

tsm = pytest.importorskip('igvc_planning.task_state_machine_node')
from igvc_planning import grasp_plan as gp  # noqa: E402

Node = tsm.TaskStateMachineNode
TARGET, NEIGHBOUR, ROVER = (2.50, 0.30), (2.50, 0.00), (1.5, 0.0, 0.0)
PARAMS = {'grasp_stage_enable': True, 'grasp_stage_extra_m': 0.55, 'grasp_stage_margin_m': 0.06, 'grasp_stage_keep_radius_m': 1.2,
          'pedestal_radius_m': gp.PEDESTAL_R, 'grasp_arm_x_m': 0.29, 'grasp_stage_max': 2}


def fake(circles, params=PARAMS):
    mem = gp.ObstacleMemory()
    mem.add(0.0, circles)
    clock = types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=0))
    log = types.SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None)
    return types.SimpleNamespace(get_parameter=lambda n: types.SimpleNamespace(value=params[n]), current_pose=object(),
                                 ledger=gp.PickLedger(), obs_mem=mem, get_clock=lambda: clock, get_logger=lambda: log,
                                 _rover_xyyaw=lambda: ROVER, vg_recheck=False, vg_stage_n=0)


def test_first_pick_stages_around_the_neighbour_pedestal():
    status, goal = Node._plan_staging(fake([(*TARGET, gp.PEDESTAL_R), (*NEIGHBOUR, gp.PEDESTAL_R)]), TARGET)
    assert status == 'stage'
    sx, sy, th = goal
    standoff = 0.29 + gp.ARM_BASE_X
    for k in range(int(round((0.55) / 0.05)) + 1):             # final pose and the whole run from the staging point
        pose = gp.approach_pose(TARGET, th, standoff, extra=k * 0.05)
        assert not gp.footprint_hits(pose, (*NEIGHBOUR, gp.PEDESTAL_R), 0.06)
    assert (sx, sy) == pytest.approx(gp.approach_pose(TARGET, th, standoff, extra=0.55)[:2])
    print(f'\nheading {th:.3f} rad, staging ({sx:.3f}, {sy:.3f})')


def test_single_object_stays_direct():
    assert Node._plan_staging(fake([(*TARGET, gp.PEDESTAL_R)]), TARGET) == ('go', None)


@pytest.mark.parametrize('ticks, saved', [(20, True), (70, True), (20, False)])
def test_staged_first_object_stands_still(ticks, saved):
    """After staging the rover neither turns to the station heading nor backs up while it waits for a new lock."""
    sent = []
    n = fake([], params={'grasp_arm_x_m': 0.29, 'payload_arm_settle_s': 0.6, 'approach_min_samples': 4, 'grasp_relock_wait_s': 8.0,
                         'grasp_find_timeout_s': 36.0})
    n.__dict__.update(vg_ticks=ticks, vg_stage='FIND', vg_phase='BACK', vg_start=None, vg_staged=True, vg_saved=[1] if saved else None,
                      vg_stage_n=1, vg_target_obj=None, current_pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=types.SimpleNamespace(x=1.4, y=0.5))),
                      track=types.SimpleNamespace(estimate=lambda: None, count=0), cmd_pub=types.SimpleNamespace(publish=sent.append),
                      _arm_send=lambda *a: None, _arm_at=lambda q: True, _yaw_err_to=lambda w: 1.0, _station_yaw=lambda: 0.0,
                      _fwd_dist=lambda: 0.0)
    Node.execute_vision_grasp(n)
    assert n.vg_stage == 'FIND' and n.vg_phase == 'BACK'
    assert sent and all(c.linear.x == 0.0 and c.angular.z == 0.0 for c in sent)


# ------------------------------------------------------------------- recorded run8: staging planned for the box, the cylinder taken afterwards
BOX, CYL = (2.50, 0.30), (2.61, -0.04)
KEEP = [(2.46, 0.04, 0.05), (2.47, 0.32, 0.06)]                      # logged keep-out circles of the second plan
ARRIVED = (1.39, 0.56, -0.14)                                        # logged pose at the staging point
STANDOFF = 0.29 + gp.ARM_BASE_X                                      # the node's grasp_arm_x_m
LOGGED = (2.51, 0.32)                                                # target behind the logged second goal (1.45, 0.66, -0.31)


def test_no_second_staging_move_after_arrival():
    status, goal = gp.approach_plan((1.39, 0.55, -0.07), LOGGED, KEEP, STANDOFF, staged=False)
    assert status == 'stage' and goal == pytest.approx((1.45, 0.66, -0.31), abs=0.05)
    assert gp.at_stage_goal(ARRIVED, goal)                                 # the logged second goal: already reached
    assert gp.approach_plan((1.39, 0.55, -0.07), LOGGED, KEEP, STANDOFF, staged=True) == ('go', None)


def test_blocked_with_no_staging_move_left_is_never_driven():
    rover = (1.5, -0.6, 0.6)                                             # the straight line to the box runs over the cylinder's pedestal
    assert gp.approach_plan(rover, BOX, [(2.30, 0.10, 0.06)], STANDOFF, stage_left=False) == ('blocked', None)


def staged_node():
    sent = dict(PARAMS, payload_turn_gate_rps=1.0, payload_lidar_enabled=False, camera_x_m=0.24, camera_y_m=0.145, camera_z_m=0.40,
                payload_base_z_m=0.33, camera_focal_px=453.0)
    n = fake([], params=sent)
    n.__dict__.update(payload_hits=[], state=tsm.CompetitionState.PAYLOAD_GRASP, vg_stage='FIND', vg_enter_t=-10.0, track=gp.PayloadTrack(),
                      vg_est_z=0.0, vg_target_obj=gp.StageTarget(BOX), _grasp_location_gate=lambda: (True, ''),
                      yaw_rate=types.SimpleNamespace(turning=lambda r: False), _rover_xyyaw=lambda: ARRIVED,
                      pose_hist=types.SimpleNamespace(at=lambda t: ARRIVED))
    return n


def see(n, world):
    x, y = gp.world_to_arm(ARRIVED, world)
    msg = types.SimpleNamespace(point=types.SimpleNamespace(x=x, y=y, z=0.04),
                                header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=0, nanosec=0)))
    Node.payload_cb(n, msg)


def test_only_the_staged_object_feeds_the_track():
    n = staged_node()
    for _ in range(5):
        see(n, BOX)
    for _ in range(12):                                                   # more than PayloadTrack.reset_after: must not jump
        see(n, CYL)
    assert n.track.count == 5 and math.dist(n.track.estimate(), BOX) < 0.02
    assert n.vg_target_obj.other.count == 12
    assert not n.vg_target_obj.should_switch(n.track.count, 20.0, 8.0, 4)


def test_other_object_is_taken_only_after_the_wait():
    n = staged_node()
    for _ in range(6):
        see(n, CYL)
    t = n.vg_target_obj
    assert n.track.count == 0 and t.other_z == pytest.approx(0.04)
    assert not t.should_switch(0, 3.0, 8.0, 4)
    assert t.should_switch(0, 8.1, 8.0, 4) and math.dist(t.other.estimate(), CYL) < 0.02


def find_node(track, target):
    """Stand-in for execute_vision_grasp in FIND after a staging move (ticks past the relock wait)."""
    log = []
    n = fake(list(KEEP), params=dict(PARAMS, payload_arm_settle_s=0.6, approach_min_samples=4, grasp_relock_wait_s=8.0, grasp_stage_gate_m=0.18,
                                     grasp_arm_x_m=0.29))
    n.__dict__.update(vg_ticks=90, vg_stage='FIND', vg_phase='BACK', vg_start=(0.0, 0.0), vg_staged=True, vg_recheck=True, vg_switched=False,
                      vg_saved=[1], vg_stage_n=1, vg_target_obj=target, vg_est_z=0.0, track=track, cmd_pub=types.SimpleNamespace(publish=log.append),
                      _arm_send=lambda *a: None, _arm_at=lambda q: True, _rover_xyyaw=lambda: ARRIVED, _set_planner_pause=lambda p: None)
    n._plan_staging = lambda est: Node._plan_staging(n, est)
    return n


def track_at(xy, count=6):
    t = gp.PayloadTrack()
    for _ in range(count):
        t.add(0.0, xy, (1.5, 0.6), 0.01, 0.01)
    return t


def test_node_switches_to_the_other_object_and_plans_it():
    target = gp.StageTarget(LOGGED)
    target.other, target.other_z = track_at(CYL), 0.05
    n = find_node(gp.PayloadTrack(), target)
    Node.execute_vision_grasp(n)
    assert math.dist(n.vg_target_obj.xy, CYL) < 0.02 and n.vg_switched and n.vg_est_z == 0.05
    assert n.vg_stage in ('STAGE', 'APPROACH', 'RECOVER') and n.vg_saved is None
    if n.vg_stage == 'APPROACH':                                          # only when the footprint clears the box's pedestal
        th = math.atan2(CYL[1] - ARRIVED[1], CYL[0] - ARRIVED[0])
        assert gp.approach_clear(CYL, th, KEEP, STANDOFF, margin=gp.STAGE_RECHECK_MARGIN_M)


def test_node_blocked_approach_goes_to_recover():
    n = find_node(track_at(BOX), gp.StageTarget(BOX))
    n._rover_xyyaw = lambda: (1.5, -0.6, 0.6)
    n.obs_mem = gp.ObstacleMemory()
    n.obs_mem.add(0.0, [(2.30, 0.10, 0.06)])
    n.vg_stage_n = 2
    Node.execute_vision_grasp(n)
    assert n.vg_stage == 'RECOVER' and 'no clear approach' in n.vg_fail


def test_node_gate_follows_the_relock():
    n = find_node(track_at((2.56, 0.36)), gp.StageTarget(LOGGED))
    n.obs_mem = gp.ObstacleMemory()
    Node.execute_vision_grasp(n)
    assert n.vg_stage == 'APPROACH' and n.vg_target_obj.xy == pytest.approx((2.56, 0.36), abs=0.01)
