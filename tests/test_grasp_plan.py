"""One-shot pick and place planning: payload track, approach controller, IK mirror, holding area (ASSUMED), torque, reach runner."""
import math
import os
import sys
import types

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_control'))
from igvc_planning import grasp_plan as gp

ZERO = [0.0, 0.0, 0.0, 0.0]


# ---------------------------------------------------------------- frames and track
def test_frames_roundtrip():
    rover = (3.0, -2.0, 0.7)
    w = gp.arm_to_world(rover, (0.25, 0.04))
    a = gp.world_to_arm(rover, w)
    assert abs(a[0] - 0.25) < 1e-9 and abs(a[1] - 0.04) < 1e-9
    # rover at yaw 0: arm base 0.275 ahead
    assert gp.arm_to_world((1.0, 2.0, 0.0), (0.0, 0.0)) == pytest.approx((1.275, 2.0))


def test_range_sigma_grows_with_distance_squared():
    s1, s2 = gp.range_sigma_m(1.0, 350.5, 0.07), gp.range_sigma_m(2.0, 350.5, 0.07)
    assert s2 == pytest.approx(4 * s1, rel=0.01) and 0.2 < gp.range_sigma_m(2.5, 350.5, 0.07) < 0.3
    assert gp.range_sigma_m(0.3, 350.5, 0.07) == 0.01 or gp.range_sigma_m(0.3, 350.5, 0.07) >= 0.01


def feed(track, cam, truth, noise_along, noise_across, n, t0=0.0):
    dx, dy = truth[0] - cam[0], truth[1] - cam[1]
    d = math.hypot(dx, dy)
    ux, uy = dx / d, dy / d
    s_r = gp.range_sigma_m(d, 350.5, 0.07)
    for i, (a, b) in enumerate(zip(noise_along[:n], noise_across[:n])):
        pt = (truth[0] + ux * a * s_r - uy * b * d / 350.5, truth[1] + uy * a * s_r + ux * b * d / 350.5)
        track.add(t0 + i * 0.1, pt, cam, s_r, d / 350.5)


def test_track_far_samples_fix_bearing_close_samples_fix_range():
    tr = gp.PayloadTrack()
    truth = (35.0, 0.0)
    far = [1, -1, 0.5, -0.5, 1, -1, 0.3, -0.3]
    feed(tr, (32.4, 0.0), truth, far, [0.5, -0.5] * 4, 8)
    est = tr.estimate()
    assert abs(est[1]) < 0.02                          # bearing good already
    assert tr.sigma() > 0.05                           # range still poor (2.6 m, one row = 0.25 m)
    feed(tr, (34.3, 0.0), truth, [0.4, -0.4, 0.2, -0.2] * 3, [0.3, -0.3] * 6, 12, t0=1.0)
    est = tr.estimate()
    assert abs(est[0] - 35.0) < 0.03 and abs(est[1]) < 0.01 and tr.sigma() < 0.03


def test_track_outlier_ignored_then_reset_when_payload_moved():
    tr = gp.PayloadTrack(reset_after=4)
    cam, truth = (34.4, 0.0), (35.0, 0.0)
    feed(tr, cam, truth, [0.1, -0.1] * 4, [0.1, -0.1] * 4, 8)
    n0 = tr.count
    assert not tr.add(2.0, (36.5, 1.0), cam, 0.03, 0.002)          # one wild sample
    assert tr.count == n0
    for k in range(5):                                             # the payload really moved: a new estimate forms
        tr.add(3.0 + k, (35.8, 0.4), cam, 0.03, 0.002)
    assert abs(tr.estimate()[0] - 35.8) < 0.05


# ---------------------------------------------------------------- approach controller
def simulate_approach(payload_world, start, dt=0.1, v_max=0.12, lag=0.3, steps=1200):
    """Unicycle with first-order command lag. Returns (rover, steps used, max overshoot of the distance window)."""
    x, y, yaw = start
    v = w = 0.0
    done_ticks = 0
    for i in range(steps):
        tgt = gp.world_to_arm((x, y, yaw), payload_world)
        cv, cw, done = gp.approach_command(tgt, 0.27, v_max=v_max)
        v += (cv - v) * dt / lag
        w += (cw - w) * dt / lag
        x += v * dt * math.cos(yaw)
        y += v * dt * math.sin(yaw)
        yaw += w * dt
        done_ticks = done_ticks + 1 if done else 0
        if done_ticks >= 3:
            return (x, y, yaw), i, gp.world_to_arm((x, y, yaw), payload_world)
    return (x, y, yaw), steps, gp.world_to_arm((x, y, yaw), payload_world)


@pytest.mark.parametrize('start', [(33.0, 0.0, 0.0), (33.0, 0.4, 0.0), (33.5, -0.3, math.radians(20)), (34.3, 0.0, 0.0), (32.6, 0.0, math.radians(-30))])
def test_approach_converges_to_the_reach_window(start):
    rover, steps, tgt = simulate_approach((35.0, 0.0), start)
    assert steps < 1200
    assert 0.258 <= tgt[0] <= 0.282 and abs(tgt[1]) <= 0.035, tgt
    # and the rover never needs the payload to be seen again: IK for that target is solvable
    assert all(gp.ik_solve(tgt[0], tgt[1], tgt_z + dz, -1.1) is not None for tgt_z, dz in ((0.04, 0.04), (0.04, 0.14), (0.04, 0.15)))


def test_approach_command_cases():
    v, w, done = gp.approach_command((0.8, 0.0), 0.25)
    assert v > 0 and abs(w) < 1e-9 and not done                    # straight ahead: drive
    v, w, done = gp.approach_command((0.8, 0.5), 0.25)
    assert v == 0.0 and w > 0                                      # large bearing: turn on the spot, left
    assert gp.approach_command((0.25, 0.0), 0.25) == (0.0, 0.0, True)
    v, w, done = gp.approach_command((0.15, 0.0), 0.25)
    assert v < 0 and not done                                      # too close: back up slowly
    v, w, done = gp.approach_command((0.8, 0.0), 0.25, v_max=0.12)
    assert v <= 0.12 + 1e-9


# ---------------------------------------------------------------- IK mirror
def test_ik_mirror_matches_the_node():
    from igvc_control.arm_ik_solver_node import ArmIKSolverNode
    node = ArmIKSolverNode.__new__(ArmIKSolverNode)
    node.L1, node.L2, node.L3, node.h0 = 0.15, 0.14, 0.08, 0.12
    node.joint_min, node.joint_max = list(gp.JOINT_MIN), list(gp.JOINT_MAX)
    node.dof, node.w0 = gp.ARM_DOF, gp.WRIST_FIXED          # the real arm: 3-DOF, gripper fixed on the forearm
    for (x, y, z, phi) in [(0.25, 0.0, 0.08, -0.92), (0.25, 0.04, 0.18, -0.92), (0.03, 0.18, 0.108, -1.1), (0.48, 0.0, 0.04, -0.92),
                           (0.12, 0.0, 0.08, -0.92), (0.30, -0.05, 0.19, -0.92)]:
        req = types.SimpleNamespace(x=x, y=y, z=z, phi=phi)
        res = types.SimpleNamespace(success=False, joint_angles=[], message='')
        ArmIKSolverNode.solve_ik_callback(node, req, res)
        mine = gp.ik_solve(x, y, z, phi)
        assert (mine is not None) == res.success, (x, y, z, phi)
        if mine is not None:
            assert mine == pytest.approx(list(res.joint_angles), abs=1e-9)


# ---------------------------------------------------------------- holding area (ASSUMED) and reach
TARGETS = [(0.27, 0.0, 0.04), (0.24, 0.0, 0.04), (0.285, 0.0, 0.04), (0.27, 0.04, 0.04), (0.27, -0.04, 0.04), (0.25, 0.03, 0.04)]


@pytest.mark.parametrize('target', TARGETS)
def test_every_pose_reachable_for_targets_in_the_window(target):
    for name, pose in gp.reach_poses(target).items():
        q = gp.ik_solve(*pose)
        assert q is not None, (target, name, pose)


def test_holding_area_on_deck_and_reachable():
    h = gp.HOLDING_AREA
    assert gp.holding_on_deck(h['x'], h['y'])
    x, y, z, phi = gp.holding_pose(0.04)
    q = gp.ik_solve(x, y, z, phi)
    assert q is not None and abs(q[0]) < 1.57 - 0.1 and q[2] > -2.09 + 0.05      # >= 0.05 rad from the elbow limit
    # the held payload (grasp point 0.04 above its centre) rests 8 mm above the deck top (z = 0)
    assert z - 0.04 - 0.5 * h['height_m'] == pytest.approx(h['clear_m'])


def test_behind_the_arm_base_is_not_reachable():
    # any point behind the arm base needs |waist| > 90 deg, the waist limit is 1.57 rad
    for (x, y) in [(-0.05, 0.15), (-0.10, 0.10), (-0.15, 0.0), (-0.05, -0.15)]:
        assert abs(math.atan2(y, x)) > 1.57
        assert gp.ik_solve(x, y, 0.108, -1.1) is None


def test_torque_within_servo_limit():
    poses = gp.reach_poses((0.25, 0.0, 0.04))
    for name in ('pre_back', 'pre', 'grasp', 'lift', 'hold_pre', 'place'):
        q = gp.ik_solve(*poses[name])
        t = gp.gravity_torques(q, 0.15)
        assert max(t) <= gp.SERVO_LIMIT_NM, (name, t)
    # with the payload held, the hold poses are lighter than the lift pose; stow without payload is the lightest
    th = max(gp.gravity_torques(gp.ik_solve(*poses['place']), 0.15))
    tl = max(gp.gravity_torques(gp.ik_solve(*poses['lift']), 0.15))
    assert th < tl
    assert max(gp.gravity_torques(gp.STOW, 0.0)) < max(gp.gravity_torques(gp.STOW, 0.15))


# ---------------------------------------------------------------- reach runner on a model of the bridge (0.15 rad per 0.1 s per joint)
def run_sequence(target=(0.25, 0.0, 0.04), grip_a=0.85, start=ZERO, stall=False, max_ticks=2000):
    poses = gp.reach_poses(target)
    qs = {n: gp.ik_solve(*p) for n, p in poses.items()}
    runner = gp.ReachRunner(gp.build_stages(qs), grip_min_a=0.3)
    fb, closed = list(start), False
    trace = []
    status = 'RUNNING'
    cmd = list(start)
    for k in range(max_ticks):
        cmd, close, status, name = runner.step(fb, closed, grip_a if closed else 0.1)
        trace.append((name, list(fb), closed))
        if status != 'RUNNING':
            break
        for i in range(4):
            if stall and name == 'REACH':
                continue
            d = cmd[i] - fb[i]
            fb[i] += math.copysign(min(abs(d), 0.15), d)
        closed = close
    return runner, status, trace, qs


def test_runner_completes_pick_carry_release_and_stow():
    runner, status, trace, _ = run_sequence()
    assert status == 'DONE'
    names = []
    for n, _, _ in trace:
        if not names or names[-1] != n:
            names.append(n)
    assert names == ['APPROACH', 'PRE', 'REACH', 'CLOSE', 'LIFT', 'TRANSIT', 'HOLD_PRE', 'PLACE', 'RELEASE', 'RETREAT', 'SWING', 'STOW']
    last = trace[-1][1]
    assert max(abs(a - b) for a, b in zip(last, gp.STOW)) < 0.07 and len(trace) < 600          # reset pose, under 60 s
    # gripper is closed from CLOSE up to RELEASE and open before and after
    state = {n: c for n, _, c in trace}
    assert state['CLOSE'] or any(c for n, _, c in trace if n == 'CLOSE')
    assert not any(c for n, _, c in trace if n in ('APPROACH', 'PRE', 'REACH', 'RETREAT', 'SWING'))
    assert [c for n, _, c in trace if n == 'STOW'][-1]            # gripper closed at the reset (stow) pose: fingers stay out of the camera view


def test_runner_reports_real_failures_only():
    _, status, _, _ = run_sequence(grip_a=0.05)
    assert status.startswith('FAILED: grip')
    _, status, _, _ = run_sequence(stall=True)
    assert status.startswith('FAILED: arm stalled')
    _, status, _, _ = run_sequence()
    assert status == 'DONE'


def fk3(q):
    """Points on the arm in arm_base_link (x, y, z): elbow, wrist, grasp centre (fingertip 0.035 m beyond)."""
    pts = gp.arm_planar(q)
    out = []
    for r, z in pts[1:]:
        out.append((r * math.cos(q[0]), r * math.sin(q[0]), z))
    r, z = pts[-1]
    ang = q[1] + q[2] + q[3]
    out.append(((r + 0.035 * math.cos(ang)) * math.cos(q[0]), (r + 0.035 * math.cos(ang)) * math.sin(q[0]), z + 0.035 * math.sin(ang)))
    return out


def test_carry_path_clears_camera_deck_and_payload_stays_above_deck():
    """Joint-space path (bridge slew model) from LIFT to the end: no arm point inside the camera box, and the held payload's lowest
    point stays above the deck until the release. Camera box in arm_base_link: centre (0.05, 0, 0.05), 3 x 8 x 3 cm, +2 cm margin."""
    _, status, trace, _ = run_sequence()
    assert status == 'DONE'
    seen_lift = False
    min_bottom = 9.0
    for name, q, closed in trace:
        if name == 'LIFT':
            seen_lift = True
        if not seen_lift:
            continue
        for (x, y, z) in fk3(q):
            assert not (abs(x - 0.05) < 0.035 and abs(y) < 0.06 and abs(z - 0.05) < 0.035), (name, (x, y, z))
        if name in ('TRANSIT', 'HOLD_PRE', 'PLACE') and closed:
            gx, gy, gz = fk3(q)[2]
            min_bottom = min(min_bottom, gz - 0.04 - 0.06 - 0.01)          # payload bottom: grasp centre - 0.04 - half height (+ tilt allowance)
    assert min_bottom > -0.02, min_bottom


def test_arm_leaves_the_released_payload_without_touching_it():
    """After the release the gripper goes straight up, then the waist swings back with the arm up (S4b run 2: folding with the waist still
    at the holding angle knocked the payload off the deck). Fingertip stays >= 2 cm above the payload top while it is near its azimuth."""
    _, status, trace, qs = run_sequence()
    h = gp.HOLDING_AREA
    top = h['clear_m'] + h['height_m']
    after = False
    worst = 9.0
    for name, q, closed in trace:
        if name == 'RETREAT':
            after = True
        if not after or name == 'RETREAT':
            continue
        tip = fk3(q)[2]
        if abs(q[0] - qs['hold_pre'][0]) < 0.8:
            worst = min(worst, tip[2] - top)
    assert worst >= 0.02, worst


def test_payload_gone_rule():
    assert gp.payload_gone('visible', 3.0, 2.5)
    assert not gp.payload_gone('visible', 1.0, 2.5)
    assert not gp.payload_gone('occluded', 10.0, 2.5)           # hidden by the arm: keep the tracked position
    assert not gp.payload_gone('out_of_view', 10.0, 2.5)


def test_pose_history_interpolates_and_drops():
    h = gp.PoseHistory(2.0)
    assert h.at(1.0) is None
    for k in range(0, 31):                       # 10 s to 13 s at 10 Hz: x = 0.1 per s, yaw wraps over +-pi
        t = 10.0 + 0.1 * k
        h.add(t, 0.1 * (t - 10.0), 0.0, (math.pi - 0.1 + 0.2 * (t - 10.0) + math.pi) % (2 * math.pi) - math.pi)
    x, y, yaw = h.at(12.05)
    assert abs(x - 0.205) < 1e-6
    exp = (math.pi - 0.1 + 0.2 * 2.05 + math.pi) % (2 * math.pi) - math.pi
    assert abs(math.atan2(math.sin(yaw - exp), math.cos(yaw - exp))) < 1e-6      # interpolated across the +-pi wrap
    assert h.at(13.5)[0] == h.at(13.0)[0]                                        # newer than the history: nearest
    assert h.at(10.5) is None                                                    # older than the 2 s span: dropped
    assert h.at(11.05) is not None


# ---------------------------------------------------------------- 3-DOF arm (real rover: waist, shoulder, elbow + gripper servo)
@pytest.mark.parametrize('xyz', [(0.30, 0.0, 0.04), (0.25, 0.08, 0.15), (0.02, 0.19, 0.108), (0.20, -0.10, 0.20)])
def test_3dof_ik_reaches_the_position_with_the_wrist_fixed(xyz):
    q = gp.ik_solve(*xyz, phi=-1.1, dof=3)
    assert q is not None and q[3] == gp.WRIST_FIXED
    r, z = gp.arm_planar(q)[-1]
    assert math.hypot(r - math.hypot(xyz[0], xyz[1]), z - xyz[2]) < 1e-9
    assert math.atan2(xyz[1], xyz[0]) == pytest.approx(q[0], abs=1e-12)


def test_3dof_phi_picks_the_closer_elbow_solution():
    a = gp.ik_solve(0.22, 0.0, 0.10, phi=-1.5, dof=3)
    b = gp.ik_solve(0.22, 0.0, 0.10, phi=0.3, dof=3)
    assert a is not None and b is not None
    assert gp.grasp_pitch(a) <= gp.grasp_pitch(b)


def test_3dof_place_on_the_deck_is_reachable():
    for name in ('hold_pre', 'place', 'retreat'):
        assert gp.ik_solve(*gp.reach_poses((0.27, 0.0, 0.04))[name]) is not None, name
    assert gp.holding_on_deck(gp.HOLDING_AREA['x'], gp.HOLDING_AREA['y'])
