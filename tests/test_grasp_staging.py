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
          'pedestal_radius_m': gp.PEDESTAL_R, 'grasp_arm_x_m': 0.29}


def fake(circles, params=PARAMS):
    mem = gp.ObstacleMemory()
    mem.add(0.0, circles)
    clock = types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=0))
    log = types.SimpleNamespace(info=lambda *a, **k: None, warn=lambda *a, **k: None, error=lambda *a, **k: None)
    return types.SimpleNamespace(get_parameter=lambda n: types.SimpleNamespace(value=params[n]), current_pose=object(),
                                 ledger=gp.PickLedger(), obs_mem=mem, get_clock=lambda: clock, get_logger=lambda: log,
                                 _rover_xyyaw=lambda: ROVER)


def test_first_pick_stages_around_the_neighbour_pedestal():
    goal = Node._plan_staging(fake([(*TARGET, gp.PEDESTAL_R), (*NEIGHBOUR, gp.PEDESTAL_R)]), TARGET)
    assert goal is not None
    sx, sy, th = goal
    standoff = 0.29 + gp.ARM_BASE_X
    for k in range(int(round((0.55) / 0.05)) + 1):             # final pose and the whole run from the staging point
        pose = gp.approach_pose(TARGET, th, standoff, extra=k * 0.05)
        assert not gp.footprint_hits(pose, (*NEIGHBOUR, gp.PEDESTAL_R), 0.06)
    assert (sx, sy) == pytest.approx(gp.approach_pose(TARGET, th, standoff, extra=0.55)[:2])
    print(f'\nheading {th:.3f} rad, staging ({sx:.3f}, {sy:.3f})')


def test_single_object_stays_direct():
    assert Node._plan_staging(fake([(*TARGET, gp.PEDESTAL_R)]), TARGET) is None


@pytest.mark.parametrize('ticks, saved', [(20, True), (70, True), (20, False)])
def test_staged_first_object_stands_still(ticks, saved):
    """After staging the rover neither turns to the station heading nor backs up while it waits for a new lock."""
    sent = []
    n = fake([], params={'grasp_arm_x_m': 0.29, 'payload_arm_settle_s': 0.6, 'approach_min_samples': 4, 'grasp_relock_wait_s': 8.0,
                         'grasp_find_timeout_s': 36.0})
    n.__dict__.update(vg_ticks=ticks, vg_stage='FIND', vg_phase='BACK', vg_start=None, vg_staged=True, vg_saved=[1] if saved else None,
                      vg_stage_n=1, current_pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=types.SimpleNamespace(x=1.4, y=0.5))),
                      track=types.SimpleNamespace(estimate=lambda: None, count=0), cmd_pub=types.SimpleNamespace(publish=sent.append),
                      _arm_send=lambda *a: None, _arm_at=lambda q: True, _yaw_err_to=lambda w: 1.0, _station_yaw=lambda: 0.0,
                      _fwd_dist=lambda: 0.0)
    Node.execute_vision_grasp(n)
    assert n.vg_stage == 'FIND' and n.vg_phase == 'BACK'
    assert sent and all(c.linear.x == 0.0 and c.angular.z == 0.0 for c in sent)
