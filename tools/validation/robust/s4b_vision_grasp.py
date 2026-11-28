#!/usr/bin/env python3
"""S4b: vision-guided grasp, end to end, judged on Gazebo ground truth.

The real nodes run: camera_node (payload -> /payload_target), local_planner_node, task_state_machine_node (closed-loop PAYLOAD_GRASP),
arm_ik_solver_node, arm_manipulator_node. The rover is placed at a start pose short of the payload station, the state machine drives
it to the approach waypoint, aligns it with the camera, hands the target to the arm and picks the payload up.
One-shot pick and place: the arm goes to the stow pose at start, the rover makes one move, the arm picks, carries the payload to the
ASSUMED holding area on the deck (igvc_planning/grasp_plan.py HOLDING_AREA), releases it there and returns to the stow (reset) pose.
PASS = the payload left the pedestal (lifted >= 0.08 m, or resting on the holding area), AND the state machine ended with 'Payload secured!', AND the payload rests on
the holding area (ground truth), AND the arm is at the reset pose (/arm_feedback), AND the vision path was used (no fall-back to the
fixed-pose sequence). A case that only passes through the fall-back is reported as such.
Payload size and colour are assumptions (7 cm x 12 cm red cylinder): see camera_node parameters payload_height_m / payload_hue_ranges.
Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), S4B_LOGS=<dir>. argv: substrings of case names to run.
"""
import json, math, os, re, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim, write_result
from common import Rc
from grasp_checks import on_holding_area, arm_at_reset, payload_in_arm_frame, log_outcome
from igvc_msgs.msg import ArmFeedback

PED_Z0 = 0.39               # payload centre height on the pedestal
LIFT_MIN = 0.08
STATION = (34.0, 0.0)       # approach waypoint: the grasp controller creeps the last 0.45 m (the planner cannot: its footprint would touch the pedestal)
# name, start (x, y, yaw)
CASES = [
 ('straight on',            (32.5, 0.00, 0.0)),
 ('0.25 m left',            (32.5, 0.25, 0.0)),
 ('0.25 m right, 10 deg',   (32.5, -0.25, math.radians(10))),
 ('starts close (arm 0.4 m from payload)', (34.3, 0.0, 0.0)),
]
WAYPOINTS = json.dumps([[STATION[0], STATION[1], 'CP5: Payload Station'], [STATION[0], -1.5, 'Finish']])


def run_case(name, start, timeout_s=200):
    tag = re.sub(r'[^0-9a-z]+', '_', name.lower()).strip('_')
    log_dir = os.path.join(os.environ.get('S4B_LOGS', '/tmp/claude-1000/s4b/logs'), tag)
    os.makedirs(log_dir, exist_ok=True)
    sim = Sim(stack=True, log_dir=log_dir, extra_nodes=[('igvc_planning', 'task_state_machine_node')],
              node_params={'task_state_machine_node': [f"waypoints_json:='{WAYPOINTS}'"]}, skip=('checkpoint_correction_node',))
    res = dict(case=name, passed=False)
    log_path = os.path.join(log_dir, 'task_state_machine_node.log')
    try:
        rclpy.init()
        sim.start()
        n = Rc(sim.gt)
        arm = {'q': None}
        n.create_subscription(ArmFeedback, '/arm_feedback', lambda m: arm.__setitem__('q', [float(v) for v in m.joint_positions]), 10)
        n.spin_for(2)
        n.teleport(*start); n.wait_sim(2.0)
        t0 = n.sim_now(); w0 = time.time()
        lift_t = None; z_log = []; z_max = 0.0; end_wall = None; dbg = []
        while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 30:
            rclpy.spin_once(n, timeout_sec=0.05)
            p = sim.gt.get('payload_object')
            if p is not None:
                if not z_log or n.sim_now() - t0 - z_log[-1][0] > 0.1:
                    z_log.append((n.sim_now() - t0, p[2], p[0], p[1]))
                z_max = max(z_max, p[2])
                rv = n.rover_xyyaw(); es = n.est
                jt = n.joints
                gw = tuple(jt.position[jt.name.index(k)] for k in ('arm_joint_1', 'arm_joint_2', 'arm_joint_3')) if jt is not None and 'arm_joint_3' in jt.name else None
                fg = jt.position[jt.name.index('gripper_finger_1_joint')] if jt is not None and 'gripper_finger_1_joint' in jt.name else 0.0
                if rv is not None and es is not None and (not dbg or n.sim_now() - t0 - dbg[-1][0] > 0.25):
                    dbg.append((n.sim_now() - t0, rv[0], rv[1], rv[2], es.pose.position.x, es.pose.position.y, *(gw if gw else (0, 0, 0)), jt.position[jt.name.index('arm_joint_4')] if gw else 0.0, fg, p[0], p[1], p[2]))
                if p[2] - PED_Z0 >= LIFT_MIN and lift_t is None:
                    lift_t = n.sim_now() - t0
            try:
                outcome = log_outcome(open(log_path).read())
            except OSError:
                outcome = None
            if outcome and end_wall is None:
                end_wall = n.sim_now()
            if end_wall is not None and n.sim_now() - end_wall > 4.0:      # let the payload and the arm settle
                break
        with open(os.path.join(log_dir, 'payload_trace.csv'), 'w') as f:
            f.writelines(f'{a:.2f},{b:.3f},{c:.3f},{d:.3f}\n' for a, b, c, d in z_log)
        with open(os.path.join(log_dir, 'debug.csv'), 'w') as f:
            f.write('t,rx,ry,ryaw,estx,esty,j1,j2,j3,j4,finger1,px,py,pz\n')
            f.writelines(','.join(f'{v:.3f}' for v in row) + '\n' for row in dbg)
        pl = sim.gt.get('payload_object')
        r = n.rover_xyyaw()
        rz = sim.gt.get('igvc_rover')[2]
        lifted = z_max - PED_Z0 >= LIFT_MIN
        res.update(lifted=bool(lifted), lift_t=lift_t, payload_z=None if pl is None else round(pl[2], 3),
                   rover=None if r is None else [round(v, 2) for v in r], trace=z_log[::10],
                   payload_arm_frame=None if (pl is None or r is None) else [round(v, 3) for v in payload_in_arm_frame(pl, r, rz)],
                   left_pedestal=bool(on_holding_area(pl, r, rz)) or lifted,
                   on_holding=bool(on_holding_area(pl, r, rz)), arm_reset=bool(arm_at_reset(arm['q'])),
                   arm_q=None if arm['q'] is None else [round(v, 2) for v in arm['q']])
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
    # which path did the state machine take? (the node log is the only place: there is no topic for it)
    used_vision, fallback, outcome = None, None, None
    try:
        txt = open(log_path).read()
        used_vision = 'Vision grasp: aligned' in txt
        fallback = 'falling back to the fixed-pose sequence' in txt
        outcome = log_outcome(txt)
    except OSError:
        pass
    res.update(used_vision=used_vision, fell_back=fallback, outcome=outcome)
    res['passed'] = bool(res.get('left_pedestal')) and used_vision is True and not fallback and outcome == 'secured' \
        and bool(res.get('on_holding')) and bool(res.get('arm_reset'))
    return res


def main():
    only = sys.argv[1:]
    out = []
    for name, start in CASES:
        if only and not any(o in name for o in only):
            continue
        r = run_case(name, start)
        out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: lifted={r.get('lifted')} lift_t={r.get('lift_t')} payload_z={r.get('payload_z')} "
              f"on_holding={r.get('on_holding')} payload_arm={r.get('payload_arm_frame')} arm_reset={r.get('arm_reset')} outcome={r.get('outcome')} "
              f"vision={r.get('used_vision')} fallback={r.get('fell_back')} rover={r.get('rover')}", flush=True)
    print(f"S4b: {sum(1 for r in out if r['passed'])}/{len(out)} passed", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's4b_vision_grasp.json'), out)


if __name__ == '__main__':
    main()
