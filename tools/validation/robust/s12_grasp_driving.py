#!/usr/bin/env python3
"""S12: grasp while driving. The payload trigger must halt the rover from driving speed, then the vision grasp must lift the payload.

MEANING OF THE STAGE (ASSUMED): the rover drives toward the 'Payload Station' waypoint at normal mission speed (a /speed_limit cap of
0.30, 0.45 or 0.60 m/s). It must NOT stop at the station first. The early trigger payload_trigger() in task_state_machine_node.py
(confirmed /payload_target within payload_trigger_range_m) must halt it at a standoff, and the vision grasp must then pick and lift the
payload. Six cases: 3 speed caps x (straight on | 0.4 m lateral offset at the start, +y = left).
Start x = 27.5 m, 6.5 m before the station waypoint (34.0, 0.0), so the rover has reached the cap before the trigger can fire.
The gripper opening check stays OFF (gripper_opening_m 0.0; IGVC_SIM_GRIPPER_OPENING_M is never set).
Measured per case (ground truth from Gazebo, trigger from /planner_pause going True and the node log):
  fired            log line 'payload trigger: halted at range'
  trig_before_reach  the trigger line comes before 'Reached: ...Payload Station' (the rover did not stop at the station first)
  range_trig       range (m) printed in that log line (arm-frame range of the latest /payload_target)
  speed_trig       ground-truth speed (m/s) at the moment /planner_pause went True
  stop_dist        distance (m) driven from that moment until the ground-truth speed fell below 0.02 m/s
  range_gt         ground-truth planar distance rover base -> payload at the halt
  min_clr          smallest footprint-to-pedestal gap (m) over the whole case (<= CONTACT_M = contact)
  lifted / vision  payload z rose >= 0.08 m / 'Vision grasp: aligned' without the fixed-pose fall-back
  t_lift           sim time (s) from the trigger to the lift
  on_holding       the payload rests on the ASSUMED holding area on the deck at the end (ground truth, grasp_checks.py)
  arm_reset        the arm is back at the reset (stow) pose at the end (/arm_feedback)
  outcome          'secured' = the state machine ended with 'Payload secured!' (one-shot pick, carry, release, stow)
PASS = fired AND no contact AND lifted by the vision path AND outcome secured AND on_holding AND arm_reset.
Nothing here is tuned to make a case pass.
Env: IGVC_TEST_DOMAIN (default 65 here), S12_LOGS=<dir>, S12_RESULTS=<dir> (default /tmp/claude-1000/s12). argv: substrings of case names.
"""
import json, math, os, re, sys, time
os.environ.setdefault('IGVC_ARM', '1')   # arm test: the arm is fitted (default for the PoC suite is 0)
os.environ.setdefault('IGVC_TEST_DOMAIN', '65')
os.environ.setdefault('IGVC_GZ_PARTITION', 'robust_s12')
sys.path.insert(0, os.path.dirname(__file__))

PED_Z0 = 0.39               # payload centre height on the pedestal
LIFT_MIN = 0.08
CONTACT_M = 0.005           # footprint-to-pedestal gap at or below this counts as touching
STOP_SPEED = 0.02
STATION = (34.0, 0.0)
PAYLOAD_XY = (35.0, 0.0)
START_X = 27.5
CAPS = (0.30, 0.45, 0.60)
OFFSETS = (0.0, 0.4)
CASES = [(f'cap {c:.2f} m/s, offset {o:.1f} m', c, o) for c in CAPS for o in OFFSETS]
WAYPOINTS = json.dumps([[STATION[0], STATION[1], 'CP5: Payload Station'], [STATION[0], -1.5, 'Finish']])
TRIG_RE = re.compile(r'payload trigger: halted at range ([0-9.]+) m')


def parse_log(txt):
    """-> (fired, range_at_trigger, trigger_before_reached, used_vision, fell_back) from the state machine log."""
    m = TRIG_RE.search(txt)
    reach = txt.find('Reached: CP5')
    before = None
    if m:
        before = reach < 0 or m.start() < reach
    return (m is not None, float(m.group(1)) if m else None, before,
            'Vision grasp: aligned' in txt, 'falling back to the fixed-pose sequence' in txt)


def speed_at(trace, i, win=0.3):
    """Ground-truth speed (m/s) at trace[i] from the pose `win` s earlier."""
    t, x, y = trace[i][:3]
    j = i
    while j > 0 and t - trace[j][0] < win:
        j -= 1
    dt = t - trace[j][0]
    return 0.0 if dt <= 1e-6 else math.hypot(x - trace[j][1], y - trace[j][2]) / dt


def stop_metrics(trace, t_trig):
    """trace rows (t, x, y). -> (speed_at_trigger, stop_distance, index_of_stop) or (None, None, None) without a trigger."""
    if t_trig is None or not trace:
        return None, None, None
    i0 = next((i for i, r in enumerate(trace) if r[0] >= t_trig), None)
    if i0 is None:
        return None, None, None
    v0 = speed_at(trace, i0)
    dist, stop_i = 0.0, None
    for i in range(i0 + 1, len(trace)):
        dist += math.hypot(trace[i][1] - trace[i - 1][1], trace[i][2] - trace[i - 1][2])
        if speed_at(trace, i) < STOP_SPEED:
            stop_i = i
            break
    return v0, (dist if stop_i is not None else None), stop_i


def judge(r):
    return bool(r.get('fired')) and r.get('min_clr') is not None and r['min_clr'] > CONTACT_M and bool(r.get('lifted')) \
        and r.get('used_vision') is True and not r.get('fell_back') and r.get('outcome') == 'secured' \
        and r.get('on_holding') is True and r.get('arm_reset') is True


def run_case(name, cap, offset, timeout_s=150):
    import rclpy
    from std_msgs.msg import Bool, Float32
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from harness import Sim
    from common import Rc, clearance
    from grasp_checks import on_holding_area, arm_at_reset, log_outcome
    from igvc_msgs.msg import ArmFeedback
    tag = re.sub(r'[^0-9a-z]+', '_', name.lower()).strip('_')
    log_dir = os.path.join(os.environ.get('S12_LOGS', '/tmp/claude-1000/s12/logs'), tag)
    os.makedirs(log_dir, exist_ok=True)
    sim = Sim(stack=True, log_dir=log_dir, extra_nodes=[('igvc_planning', 'task_state_machine_node')],
              node_params={'task_state_machine_node': [f"waypoints_json:='{WAYPOINTS}'"]}, skip=('checkpoint_correction_node',))
    res = dict(case=name, cap=cap, offset=offset, passed=False)
    trace, ped = [], None
    try:
        rclpy.init()
        sim.start()
        n = Rc(sim.gt)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pause = {'t': None}
        arm = {'q': None}
        n.create_subscription(ArmFeedback, '/arm_feedback', lambda m: arm.__setitem__('q', [float(v) for v in m.joint_positions]), 10)
        log_path = os.path.join(log_dir, 'task_state_machine_node.log')
        def on_pause(m):
            if m.data and pause['t'] is None:
                pause['t'] = n.sim_now()
        n.create_subscription(Bool, '/planner_pause', on_pause, latched)
        lim_pub = n.create_publisher(Float32, '/speed_limit', latched)
        n.spin_for(2)
        m = Float32(); m.data = float(cap); lim_pub.publish(m)        # after the state machine's own start-up publish of 0.0
        n.teleport(START_X, offset, 0.0); n.wait_sim(2.0)
        lim_pub.publish(m)
        pause['t'] = None
        ped = next((o for o in n.obstacles if o['name'].startswith('payload_pedestal')), None)
        t0 = n.sim_now(); w0 = time.time(); lift_t = None; min_clr = 1e9; z_max = 0.0; end_t = None
        while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 30:
            rclpy.spin_once(n, timeout_sec=0.05)
            r = n.rover_xyyaw()
            if r is not None:
                clr, _ = clearance(r, [o for o in n.obstacles if o['name'].startswith('payload_pedestal')])
                min_clr = min(min_clr, clr)
                trace.append((n.sim_now() - t0, r[0], r[1], r[2]))
            p = sim.gt.get('payload_object')
            if p is not None:
                z_max = max(z_max, p[2])
            if p is not None and p[2] - PED_Z0 >= LIFT_MIN and lift_t is None:
                lift_t = n.sim_now() - t0
            try:
                done = log_outcome(open(log_path).read()) is not None
            except OSError:
                done = False
            if done and end_t is None:
                end_t = n.sim_now()
            if end_t is not None and n.sim_now() - end_t > 4.0:       # let the payload and the arm settle after the sequence
                break
        pl = sim.gt.get('payload_object')
        t_trig = None if pause['t'] is None else pause['t'] - t0
        v0, sd, si = stop_metrics(trace, t_trig)
        rng_gt = None if si is None else math.hypot(PAYLOAD_XY[0] - trace[si][1], PAYLOAD_XY[1] - trace[si][2])
        res.update(t_trig=t_trig, speed_trig=v0, stop_dist=sd, range_gt=rng_gt, min_clr=None if min_clr > 1e8 else min_clr,
                   lifted=bool(z_max - PED_Z0 >= LIFT_MIN), payload_z=None if pl is None else round(pl[2], 3),
                   on_holding=bool(on_holding_area(pl, trace[-1][1:4] if trace else None, sim.gt.get('igvc_rover')[2])),
                   arm_reset=bool(arm_at_reset(arm['q'])),
                   t_lift=None if lift_t is None else (lift_t - t_trig if t_trig is not None else None),
                   start_y_at_trig=None if si is None else None)
        if t_trig is not None:
            k = next((i for i, r in enumerate(trace) if r[0] >= t_trig), None)
            if k is not None:
                res['y_at_trig'] = trace[k][2]; res['x_at_trig'] = trace[k][1]
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
    fired, rng, before, vis, fb, outcome = False, None, None, None, None, None
    try:
        txt = open(os.path.join(log_dir, 'task_state_machine_node.log')).read()
        fired, rng, before, vis, fb = parse_log(txt)
        outcome = log_outcome(txt)
    except OSError:
        pass
    res.update(fired=fired, range_trig=rng, trig_before_reach=before, used_vision=vis, fell_back=fb, outcome=outcome)
    res.pop('start_y_at_trig', None)
    res['passed'] = judge(res)
    return res


def fmt(v, p=2):
    return 'n/a' if v is None else (f'{v:.{p}f}' if isinstance(v, float) else str(v))


def main():
    from harness import write_result
    only = sys.argv[1:]
    out = []
    for name, cap, off in CASES:
        if only and not any(o in name for o in only):
            continue
        r = run_case(name, cap, off)
        out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: fired={r['fired']} before_reach={r['trig_before_reach']} range_trig={fmt(r['range_trig'])} "
              f"speed_trig={fmt(r['speed_trig'])} stop_dist={fmt(r['stop_dist'])} range_gt={fmt(r['range_gt'])} min_clr={fmt(r['min_clr'], 3)} "
              f"lifted={r['lifted']} on_holding={r.get('on_holding')} arm_reset={r.get('arm_reset')} outcome={r.get('outcome')} "
              f"vision={r['used_vision']} fallback={r['fell_back']} t_lift={fmt(r['t_lift'], 1)} "
              f"y_trig={fmt(r.get('y_at_trig'))}", flush=True)
    print(f"S12: {sum(1 for r in out if r['passed'])}/{len(out)} passed", flush=True)
    write_result(os.path.join(os.environ.get('S12_RESULTS', '/tmp/claude-1000/s12'), 's12_grasp_driving.json'), out)


if __name__ == '__main__':
    main()
