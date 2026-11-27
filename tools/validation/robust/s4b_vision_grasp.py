#!/usr/bin/env python3
"""S4b: vision-guided grasp, end to end, judged on Gazebo ground truth.

The real nodes run: camera_node (payload -> /payload_target), local_planner_node, task_state_machine_node (closed-loop PAYLOAD_GRASP),
arm_ik_solver_node, arm_manipulator_node. The rover is placed at a start pose short of the payload station, the state machine drives
it to the approach waypoint, aligns it with the camera, hands the target to the arm and picks the payload up.
PASS = the payload is lifted >= 0.08 m above the pedestal and still held 3 s after the state machine left PAYLOAD_GRASP, AND the
vision path was used (no fall-back to the fixed-pose sequence). A case that only passes through the fall-back is reported as such.
Payload size and colour are assumptions (7 cm x 12 cm red cylinder): see camera_node parameters payload_height_m / payload_hue_ranges.
Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), S4B_LOGS=<dir>. argv: substrings of case names to run.
"""
import json, math, os, re, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim, write_result
from common import Rc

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


def run_case(name, start, timeout_s=150):
    log_dir = os.environ.get('S4B_LOGS')
    sim = Sim(stack=True, log_dir=log_dir, extra_nodes=[('igvc_planning', 'task_state_machine_node')],
              node_params={'task_state_machine_node': [f"waypoints_json:='{WAYPOINTS}'"]}, skip=('checkpoint_correction_node',))
    res = dict(case=name, passed=False)
    try:
        rclpy.init()
        sim.start()
        n = Rc(sim.gt)
        n.spin_for(2)
        n.teleport(*start); n.wait_sim(2.0)
        t0 = n.sim_now(); w0 = time.time()
        lift_t = None; z_log = []; end_t = None
        while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 30:
            rclpy.spin_once(n, timeout_sec=0.05)
            p = sim.gt.get('payload_object')
            if p is not None:
                z = p[2]
                z_log.append((n.sim_now() - t0, z, p[0], p[1]))
                if z - PED_Z0 >= LIFT_MIN and lift_t is None:
                    lift_t = n.sim_now() - t0
                if lift_t is not None and n.sim_now() - t0 > lift_t + 8.0:
                    break
        pl = sim.gt.get('payload_object')
        r = n.rover_xyyaw()
        lifted = pl is not None and pl[2] - PED_Z0 >= LIFT_MIN
        res.update(lifted=bool(lifted), lift_t=lift_t, payload_z=None if pl is None else round(pl[2], 3),
                   rover=None if r is None else [round(v, 2) for v in r], trace=z_log[::10])
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
    # which path did the state machine take? (the node log is the only place: there is no topic for it)
    used_vision, fallback = None, None
    if log_dir:
        try:
            txt = open(os.path.join(log_dir, 'task_state_machine_node.log')).read()
            used_vision = 'Vision grasp: aligned' in txt
            fallback = 'falling back to the fixed-pose sequence' in txt
        except OSError:
            pass
    res.update(used_vision=used_vision, fell_back=fallback)
    res['passed'] = bool(res.get('lifted')) and used_vision is True and not fallback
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
              f"vision={r.get('used_vision')} fallback={r.get('fell_back')} rover={r.get('rover')}", flush=True)
    print(f"S4b: {sum(1 for r in out if r['passed'])}/{len(out)} passed", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's4b_vision_grasp.json'), out)


if __name__ == '__main__':
    main()
