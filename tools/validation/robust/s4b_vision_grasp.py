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
os.environ.setdefault('IGVC_ARM', '1')   # arm test: the arm is fitted (default for the PoC suite is 0)
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim'))
import rclpy
from harness import Sim, write_result
from common import Rc
import s9_variant_lib as V
from s9_mission import payload_status
from grasp_checks import on_holding_area, arm_at_reset, payload_in_arm_frame, log_outcome
from igvc_msgs.msg import ArmFeedback
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data

PED_Z0 = 0.39               # payload centre height on the pedestal
LIFT_MIN = 0.08
STATION = (34.0, 0.0)       # approach waypoint: the grasp controller creeps the last 0.45 m (the planner cannot: its footprint would touch the pedestal)
STATION_EAST = (36.8, 0.0)  # the S9 route reaches the payload from the east, heading west (sun behind the payload: lighting case)
# name, start (x, y, yaw)[, station]. 'from the east' = the S9 geometry (CP5 (36.8, 0)); the camera frames at the stop pose go to <log_dir>/frames.
CASES = [
 ('straight on',            (32.5, 0.00, 0.0)),
 ('0.25 m left',            (32.5, 0.25, 0.0)),
 ('0.25 m right, 10 deg',   (32.5, -0.25, math.radians(10))),
 ('starts close (arm 0.4 m from payload)', (34.3, 0.0, 0.0)),
 ('from the east, heading west', (37.5, 0.0, math.pi), STATION_EAST),
 # the rover must turn about 0.3 rad to face the payload (the second pick of a multi-object run starts like this): heading vs second-pick test
 ('heading 0.3 rad at the pick', (33.8, -0.45, 0.0)),
 # several objects (pick ALL, PickLedger loop): extra payload objects on their own pedestals, same layout as the S9 envs e33 / e34
 ('2 objects, from the west', (32.5, 0.0, 0.0), STATION, dict(payloads=[dict(kind='box', x=35.0, y=0.30, size=(0.06, 0.06, 0.10))])),
 ('3 objects, from the east, heading west', (37.5, 0.0, math.pi), STATION_EAST,
  dict(payloads=[dict(kind='box', x=35.0, y=0.32, size=(0.06, 0.06, 0.10)), dict(kind='cyl', x=34.72, y=0.16, r=0.035, h=0.06)])),
 ('2 objects of different colours, from the west', (32.5, 0.0, 0.0), STATION,
  dict(payloads=[dict(kind='cyl', x=35.0, y=0.30, r=0.035, h=0.12, color=(0.1, 0.25, 0.9))])),
]


def waypoints(station):
    return json.dumps([[station[0], station[1], 'CP5: Payload Station'], [station[0], -1.5, 'Finish']])


def save_png(path, msg):
    """Write a sensor_msgs/Image (rgb8 / bgr8 / mono8) as PNG (cv2 when present)."""
    import cv2
    ch = 1 if msg.encoding == 'mono8' else 3
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if msg.encoding == 'rgb8':
        a = a[:, :, ::-1]
    cv2.imwrite(path, a)


def run_case(name, start, station=STATION, extra=None, timeout_s=200):
    tag = re.sub(r'[^0-9a-z]+', '_', name.lower()).strip('_')
    log_dir = os.path.join(os.environ.get('S4B_LOGS', '/tmp/claude-1000/s4b/logs'), tag)
    os.makedirs(log_dir, exist_ok=True)
    n_obj = 1 + len((extra or {}).get('payloads', []))
    names = ['payload_object'] + [f'payload_object_{k}' for k in range(2, n_obj + 1)]
    timeout_s += 150 * (n_obj - 1)
    world = None
    if extra:
        world = os.path.join(V.WORLDS, f'_variant_s4b_{tag}_{os.getpid()}.sdf')
        open(world, 'w').write(V.build_variant(extra, 's4b_' + tag))
    sim = Sim(stack=True, world_file=world, log_dir=log_dir, extra_nodes=[('igvc_planning', 'task_state_machine_node')],
              node_params={'task_state_machine_node': [f"waypoints_json:='{waypoints(station)}'"]}, skip=('checkpoint_correction_node',))
    res = dict(case=name, passed=False)
    log_path = os.path.join(log_dir, 'task_state_machine_node.log')
    try:
        rclpy.init()
        sim.start()
        n = Rc(sim.gt)
        arm = {'q': None, 'gc': 0.0}
        n.create_subscription(ArmFeedback, '/arm_feedback', lambda m: (arm.__setitem__('q', [float(v) for v in m.joint_positions]), arm.__setitem__('gc', float(m.grip_current))), 10)
        cmd = {'v': 0.0, 'w': 0.0}
        n.create_subscription(Twist, '/cmd_vel', lambda m: (cmd.__setitem__('v', m.linear.x), cmd.__setitem__('w', m.angular.z)), 10)
        ev_log = []; ev_lines = [0]
        EV = [('aligned', re.compile(r'Vision grasp: aligned, target in arm frame \(([-\d.]+), ([-\d.]+), ([-\d.]+)\)')),
              ('close', re.compile(r'arm stage REACH done -> CLOSE')), ('lift', re.compile(r'arm stage CLOSE done -> LIFT')),
              ('failed', re.compile(r'Vision grasp: FAILED: (.*)')), ('result', re.compile(r'Payload object (\d+): odom \(([-\d.]+), ([-\d.]+)\) (.*)'))]
        def snap(kind, line, groups):
            """Pick measurement: at the moment of a state machine event, the rover and every object from Gazebo truth (arm frame), the /pose estimate, the arm."""
            rv_ = n.rover_xyyaw(); es_ = n.est
            if rv_ is None: return
            rz_ = sim.gt.get('igvc_rover')[2]
            row = dict(kind=kind, t=round(n.sim_now() - t0, 2), rover=[round(v, 3) for v in rv_],
                       est=None if es_ is None else [round(es_.pose.position.x, 3), round(es_.pose.position.y, 3)], groups=list(groups), arm_q=arm['q'] and [round(v, 3) for v in arm['q']],
                       grip_a=round(arm['gc'], 3), objs={})
            for nm in names:
                q = sim.gt.get(nm)
                if q is not None: row['objs'][nm] = [round(v, 3) for v in payload_in_arm_frame(q, rv_, rz_)]
            ev_log.append(row)
        def scan_events(txt):
            lines = txt.splitlines()
            for ln in lines[ev_lines[0]:]:
                for kind, rx in EV:
                    m_ = rx.search(ln)
                    if m_: snap(kind, ln, m_.groups())
            ev_lines[0] = len(lines)
        frames = {'img': None}
        n.create_subscription(Image, '/camera/image_raw', lambda m: frames.__setitem__('img', m), qos_profile_sensor_data)
        frame_dir = os.path.join(log_dir, 'frames'); os.makedirs(frame_dir, exist_ok=True); last_frame = [-1e9]
        tgt_log = []
        def on_tgt(m):        # every /payload_target sample against the Gazebo truth of the nearest object, in the arm frame (tgt_err.csv)
            rv_ = n.rover_xyyaw()
            if rv_ is None: return
            best = None
            for nm in names:
                q = sim.gt.get(nm)
                if q is None: continue
                a = payload_in_arm_frame(q, rv_, 0.0)
                d = math.hypot(a[0] - m.point.x, a[1] - m.point.y)
                if best is None or d < best[0]: best = (d, nm, a)
            if best: tgt_log.append((n.sim_now(), best[1], m.point.x, m.point.y, best[2][0], best[2][1], rv_[2]))
        from geometry_msgs.msg import PointStamped
        n.create_subscription(PointStamped, '/payload_target', on_tgt, 10)
        n.spin_for(2)
        n.teleport(*start); n.wait_sim(2.0)
        t0 = n.sim_now(); w0 = time.time()
        lift_t = None; z_log = []; z_max = 0.0; end_wall = None; dbg = []; obj_log = {nm: [] for nm in names[1:]}
        while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 30:
            rclpy.spin_once(n, timeout_sec=0.05)
            if frames['img'] is not None and n.sim_now() - last_frame[0] >= 4.0 and n.sim_now() - t0 < 80 + 150 * (n_obj - 1):    # a frame every 4 s of the approach / search
                last_frame[0] = n.sim_now()
                rv0 = n.rover_xyyaw()
                try: save_png(os.path.join(frame_dir, f't{n.sim_now() - t0:05.1f}_x{rv0[0]:.2f}_y{rv0[1]:.2f}.png'), frames['img'])
                except Exception as ex: res['frame_error'] = repr(ex)
            for nm in names[1:]:      # extra objects: position every 0.5 s (where in the pick a payload leaves its pedestal or drops)
                q = sim.gt.get(nm)
                if q is not None and (not obj_log[nm] or n.sim_now() - t0 - obj_log[nm][-1][0] > 0.5):
                    obj_log[nm].append((n.sim_now() - t0, q[0], q[1], q[2]))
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
                    dbg.append((n.sim_now() - t0, rv[0], rv[1], rv[2], es.pose.position.x, es.pose.position.y, cmd['v'], cmd['w'], *(gw if gw else (0, 0, 0)), jt.position[jt.name.index('arm_joint_4')] if gw else 0.0, fg, p[0], p[1], p[2]))
                if p[2] - PED_Z0 >= LIFT_MIN and lift_t is None:
                    lift_t = n.sim_now() - t0
            try:
                txt_now = open(log_path).read()
                scan_events(txt_now)
                outcome = log_outcome(txt_now) if 'Resuming navigation' in txt_now else None     # the pick-all loop ends with this line
            except OSError:
                outcome = None
            if outcome and end_wall is None:
                end_wall = n.sim_now()
            if end_wall is not None and n.sim_now() - end_wall > 4.0:      # let the payload and the arm settle
                break
        with open(os.path.join(log_dir, 'payload_trace.csv'), 'w') as f:
            f.writelines(f'{a:.2f},{b:.3f},{c:.3f},{d:.3f}\n' for a, b, c, d in z_log)
        with open(os.path.join(log_dir, 'tgt_err.csv'), 'w') as f:
            f.write('t,obj,est_x,est_y,gt_x,gt_y,rover_yaw\n')
            f.writelines(','.join([f'{r[0]:.2f}', r[1]] + [f'{v:.3f}' for v in r[2:]]) + '\n' for r in tgt_log)
        for nm, rows in obj_log.items():
            with open(os.path.join(log_dir, f'{nm}_trace.csv'), 'w') as f:
                f.writelines(f'{a:.2f},{b:.3f},{c:.3f},{d:.3f}\n' for a, b, c, d in rows)
        with open(os.path.join(log_dir, 'debug.csv'), 'w') as f:
            f.write('t,rx,ry,ryaw,estx,esty,cmdv,cmdw,j1,j2,j3,j4,finger1,px,py,pz\n')
            f.writelines(','.join(f'{v:.3f}' for v in row) + '\n' for row in dbg)
        with open(os.path.join(log_dir, 'pick_events.json'), 'w') as f:
            json.dump(ev_log, f, indent=1)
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
        rzz = sim.gt.get('igvc_rover')[2]
        res['objects'] = [payload_status(sim, nm, r, rzz) for nm in names]
        res['k_secured'] = sum(1 for o in res['objects'] if o['on_rover']); res['n_objects'] = n_obj
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        if world:
            try: os.remove(world)
            except OSError: pass
    # which path did the state machine take? (the node log is the only place: there is no topic for it)
    used_vision, fallback, outcome = None, None, None
    try:
        txt = open(log_path).read()
        used_vision = txt.count('Vision grasp: aligned') >= n_obj
        stamps = {}
        for m in re.finditer(r'\[(\d+\.\d+)\] \[task_state_machine_node\]: (Reached: CP5.*|Payload object \d+.*|No further payload.*)', txt):
            stamps[m.group(2)[:20]] = float(m.group(1))
        res['log_times_s'] = stamps
        fallback = 'falling back to the fixed-pose sequence' in txt
        outcome = log_outcome(txt)
    except OSError:
        pass
    res.update(used_vision=used_vision, fell_back=fallback, outcome=outcome)
    res['passed'] = bool(res.get('left_pedestal')) and used_vision is True and not fallback and outcome == 'secured' \
        and (bool(res.get('on_holding')) or n_obj > 1) and bool(res.get('arm_reset')) and res.get('k_secured') == n_obj
    return res


def main():
    only = sys.argv[1:]
    out = []
    for name, start, *st in CASES:
        if only and not any(o in name for o in only):
            continue
        r = run_case(name, start, *(st or [STATION]))
        out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: lifted={r.get('lifted')} lift_t={r.get('lift_t')} payload_z={r.get('payload_z')} "
              f"on_holding={r.get('on_holding')} payload_arm={r.get('payload_arm_frame')} arm_reset={r.get('arm_reset')} outcome={r.get('outcome')} "
              f"payload {r.get('k_secured')}/{r.get('n_objects')} secured times={r.get('log_times_s')} vision={r.get('used_vision')} fallback={r.get('fell_back')} rover={r.get('rover')}", flush=True)
    print(f"S4b: {sum(1 for r in out if r['passed'])}/{len(out)} passed", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's4b_vision_grasp.json'), out)


if __name__ == '__main__':
    main()
