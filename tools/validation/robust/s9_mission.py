#!/usr/bin/env python3
"""S9 full mission: the real task_state_machine_node drives the whole course (waypoints, decision zone, payload grasp, parking, return home)
on top of the full autonomy stack, judged on Gazebo ground truth.

The state machine is started through Sim(extra_nodes=...) next to the stack. The rover stays where the simulator spawned it (course start,
0, 0, yaw 0): nothing is teleported and this test publishes nothing, so the state machine alone owns /target_waypoint.
The node has no state topic, so the state sequence is read from its log (<log_dir>/task_state_machine_node.log; a temp dir when S9_LOGS is
unset) and cross-checked with every change of /target_waypoint (leg starts), both stamped with simulation time.

Pass = COMPLETED log line seen within the timeout AND no fault (contact, clearance < CONTACT_CLR, while the rover itself moves > 0.05 m/s,
same definition as S3) AND |roll| < 25 deg. Timeout = route length / 0.3 m/s + 120 s (S9_TIMEOUT_S overrides). The route length is read
from the waypoint table in task_state_machine_node.py plus the longer decision branch.
Verdicts: PASS / FAIL / SKIPPED. SKIPPED only when the mission cannot run here at all (executable not installed, or the stack/sim did not
come up); a stage that never gets entered inside the timeout is a FAIL and the stuck state is named.
Reported: state sequence with sim-time stamps, per-leg time, stages entered, min clearance, faults.

Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), S9_LOGS=<dir>, ROBUST_RESULTS, S9_TIMEOUT_S, S9_CONTACT_CLR (default 0.02 m), S9_WORLD (arena variant SDF), S9_LAMP_OFFSET (s into the lamp cycle at start), S9_LANE_ESTIMATOR=1 (also start lane_estimator_node, so /lane_offset_v2 exists; off by default: the S9 stack has no lane estimator).
Outputs next to s9_mission.json: trace.csv (10 Hz, whole run) and events.csv (state changes, waypoints, log lines, fault start/end); see s9_failure_report.py.
"""
import csv, glob, math, os, re, subprocess, sys, tempfile, threading, time
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'simulation'))
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseStamped, PointStamped, Twist, Vector3
from std_msgs.msg import Bool, Float32
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from harness import Sim, write_result
from common import Rc, clearance, rpy_of
from traffic_signal_controller import TrafficSignalStateMachine

SM_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_planning', 'igvc_planning', 'task_state_machine_node.py')
CONTACT_CLR = float(os.environ.get('S9_CONTACT_CLR', '0.02'))
MOVING = 0.05
MEAN_SPEED = 0.3
EXPECTED_STAGES = ['NAVIGATE', 'DECISION_ZONE', 'PAYLOAD_GRASP', 'PARKING', 'COMPLETED']
WP_RE = re.compile(r'\(\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*,\s*"([^"]+)"\s*\)')
# (log substring, state). Order matters only for lines that carry several patterns (none do today).
# A QR read before CP4 applies the branch at once with no 'Entering DECISION_ZONE' line: the 'Tag Scanned' line marks the stage.
LOG_STATES = [('Rover localized', 'NAVIGATE'), ('Entering DECISION_ZONE', 'DECISION_ZONE'), ('Decision Zone Tag Scanned', 'DECISION_ZONE'), ('Entering PAYLOAD_GRASP', 'PAYLOAD_GRASP'),
              ('PRECISION PARKING', 'PARKING'), ('Dynamic obstacle detected', 'DYNAMIC_STOP'), ('Dynamic obstacle cleared', 'NAVIGATE'),
              ('Fully Completed', 'COMPLETED'), ('EMERGENCY', 'EMERGENCY_STOP')]
# trace.csv / events.csv (10 Hz, whole run; no pass/fail logic reads them)
TRACE_HZ = 10.0
TRACE_COLS = ['t', 'gt_x', 'gt_y', 'gt_yaw', 'gt_roll', 'gt_pitch', 'est_x', 'est_y', 'est_yaw', 'pose_err', 'cmd_v', 'cmd_w', 'meas_v', 'clr', 'who',
              'state', 'wp_name', 'wp_x', 'wp_y', 'speed_limit', 'lane_x', 'lane_y', 'lane_conf', 'planner_pause', 'estop', 'payload_x', 'payload_y', 'payload_z',
              'payload_age', 'fault', 'contact']
OTHER_LOG_PATTERNS = {'camera_node.log': r'QR|Sign|sign|lamp|Lamp|signal|Signal|payload|Payload|lock|lane|Lane', 'checkpoint_correction_node.log': r'.',
                      'local_planner_node.log': r'escape|Escape|detour|Detour|stuck|pause|Pause|boundary|blocked|No safe|stop'}
EVENT_PATTERNS = ['Traffic', 'Decision', 'decode', 'grasp', 'Grasp', 'Parking', 'parking', 'Reached:']
NAV_RE = re.compile(r'Navigating to Waypoint \[(\d+)\]: (.*?) \((-?[\d.]+), (-?[\d.]+)\)')


def read_route():
    """Default waypoints and the two decision branches from the state machine source (no import: no rclpy needed for the table)."""
    src = open(SM_SRC).read()
    def block(start):
        i = src.index(start); j = src.index(']', i)
        return [(float(a), float(b), d) for a, b, d in WP_RE.findall(src[i:j])]
    wps = block('self.waypoints = [\n')
    left, right = block('self.branch_left_waypoints = [\n'), block('self.branch_right_waypoints = [\n')
    if len(wps) < 4 or not left or not right:
        raise RuntimeError('could not parse the waypoint table from task_state_machine_node.py')
    return wps, left, right


def route_length(wps, left, right):
    """Course start (0,0) through every waypoint; the decision entry is followed by the longer branch, which replaces the leg to the next one."""
    def plen(pts): return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
    base = [(0.0, 0.0)] + [(w[0], w[1]) for w in wps]
    k = next(i for i, w in enumerate(wps) if 'Decision Zone Entry' in w[2]) + 1     # index in `base`
    return max(plen(base[:k + 1] + [(b[0], b[1]) for b in br] + base[k + 1:]) for br in (left, right))


def sm_installed():
    r = subprocess.run(['ros2', 'pkg', 'executables', 'igvc_planning'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    return 'task_state_machine_node' in r.stdout


class LogTail:
    def __init__(self, path): self.path, self.pos, self.buf = path, 0, ''
    def new_lines(self):
        try:
            with open(self.path, 'r', errors='replace') as f:
                f.seek(self.pos); data = f.read(); self.pos = f.tell()
        except OSError:
            return []
        self.buf += data
        *lines, self.buf = self.buf.split('\n')
        return lines


LAMP_PHASES = [('red', 10.0), ('green', 20.0), ('amber', 3.0)]   # (state, sim-time dwell in s), repeated


class LampCycler:
    """Cycles the arena traffic lamp red 10 s -> green 20 s -> amber 3 s on simulation time, in its own thread and executor."""
    def __init__(self, sim):
        self.sig = TrafficSignalStateMachine(world="igvc_arena", env=sim.env)
        self.node = Rc(sim.gt)
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.node)
        self.stop_ev = threading.Event()
        self.changes = []                      # {'sim_t_s', 'state', 'ok'}, sim time since the cycler started
        self.t0 = 0.0
        self.thread = threading.Thread(target=self._run, name='lamp_cycler', daemon=True)

    def _hold(self, secs):
        end = self.node.sim_now() + secs
        while not self.stop_ev.is_set() and self.node.sim_now() < end:
            self.ex.spin_once(timeout_sec=0.05)

    def _run(self):
        while not self.stop_ev.is_set() and self.node.sim_now() <= 0.0:   # wait for /clock
            self.ex.spin_once(timeout_sec=0.05)
        self.t0 = self.node.sim_now()
        # S9_LAMP_OFFSET (s): start the cycle this far into it, so the rover meets the lamp in another phase (s9_envs.py)
        off = float(os.environ.get('S9_LAMP_OFFSET', '0')) % sum(d for _, d in LAMP_PHASES)
        first = True
        while not self.stop_ev.is_set():
            for state, dwell in LAMP_PHASES:
                if first:
                    if off >= dwell:
                        off -= dwell; continue
                    dwell -= off; first = False
                if self.stop_ev.is_set(): break
                ok = self.sig.set_state(state)
                self.changes.append({'sim_t_s': round(self.node.sim_now() - self.t0, 2), 'state': state, 'ok': ok})
                self._hold(dwell)

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_ev.set()
        self.thread.join(timeout=20)
        if not self.thread.is_alive():
            self.ex.remove_node(self.node); self.node.destroy_node()


def run_mission():
    wps, left, right = read_route()
    length = route_length(wps, left, right)
    timeout_s = float(os.environ.get('S9_TIMEOUT_S', length / MEAN_SPEED + 120.0))
    res = dict(case='full mission', route_len_m=length, timeout_s=timeout_s, verdict='FAIL', passed=False, lamp_changes=[])
    if not sm_installed():
        res.update(verdict='SKIPPED', reason='task_state_machine_node executable not installed (build/source igvc_planning)')
        return res
    log_dir = os.environ.get('S9_LOGS') or tempfile.mkdtemp(prefix='s9_logs_')
    os.makedirs(log_dir, exist_ok=True)
    sim = Sim(stack=True, log_dir=log_dir, extra_nodes=[('igvc_planning', 'task_state_machine_node')] + ([('igvc_perception', 'lane_estimator_node')] if os.environ.get('S9_LANE_ESTIMATOR') == '1' else []),
              world_file=os.environ.get('S9_WORLD') or None,        # S9_WORLD: an arena variant (s9_envs.py); unset = igvc_arena.sdf
              node_params={'local_planner_node': ['traversable_zones:=[17.3,-3.2,23.8,-1.8]']})   # same climbable-ramp declaration as S1
    lamp = None
    try:
        rclpy.init()
        try:
            sim.start(); time.sleep(4)
        except Exception as e:
            res.update(verdict='SKIPPED', reason=f'simulation did not come up: {e}')
            return res
        lamp = LampCycler(sim); lamp.start()      # arena signal cycles for the whole run; stopped in the finally below
        n = Rc(sim.gt, world=os.environ.get('S9_WORLD') or None); n.spin_for(1)   # clearance against the variant's obstacle poses
        tail = LogTail(os.path.join(log_dir, 'task_state_machine_node.log'))
        seq = []            # (sim_t, state)
        events = []         # (sim_t, text)
        legs = []           # (sim_t, waypoint index, desc)  from the log
        wp_changes = []     # (sim_t, x, y)                 from /target_waypoint
        last_wp = [None]
        def wp_cb(m):
            xy = (round(m.pose.position.x, 2), round(m.pose.position.y, 2))
            if last_wp[0] != xy: last_wp[0] = xy; wp_changes.append((n.sim_now() - t0, xy[0], xy[1]))
        n.create_subscription(PoseStamped, '/target_waypoint', wp_cb, 10)
        lat = {}            # latest message per topic: name -> (sim_time_of_arrival, value); count per topic in seen
        seen = {k: 0 for k in ('cmd_vel', 'speed_limit', 'lane_offset_v2', 'planner_pause', 'estop', 'payload_target', 'pose')}
        def keep(name, fn):
            def cb(m):
                seen[name] += 1; lat[name] = (n.sim_now(), fn(m))
            return cb
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(Twist, '/cmd_vel', keep('cmd_vel', lambda m: (m.linear.x, m.angular.z)), qos_profile_sensor_data)
        n.create_subscription(Float32, '/speed_limit', keep('speed_limit', lambda m: m.data), latched)
        n.create_subscription(Vector3, '/lane_offset_v2', keep('lane_offset_v2', lambda m: (m.x, m.y, m.z)), qos_profile_sensor_data)
        n.create_subscription(Bool, '/planner_pause', keep('planner_pause', lambda m: int(m.data)), latched)
        n.create_subscription(Bool, '/estop', keep('estop', lambda m: int(m.data)), qos_profile_sensor_data)
        n.create_subscription(PointStamped, '/payload_target', keep('payload_target', lambda m: (m.point.x, m.point.y, m.point.z)), qos_profile_sensor_data)
        rows, evs, other_tails, last_row_t, fault_on = [], [], {}, [-1e9], [False]
        last_glob = [0.0]
        reached = []        # (sim_t, desc)
        state = 'INIT'; seq.append((0.0, 'INIT'))
        tr = []; t0 = n.sim_now(); w0 = time.time(); last_idx = None
        while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 60 and state != 'COMPLETED':
            rclpy.spin_once(n, timeout_sec=0.04)
            now = n.sim_now() - t0
            p0 = n.rover()
            ex, ey = (round(p0[0], 2), round(p0[1], 2)) if p0 else ('', '')
            if time.time() - last_glob[0] > 2.0:
                last_glob[0] = time.time()
                for pth in glob.glob(os.path.join(log_dir, '*.log')):
                    b = os.path.basename(pth)
                    if b in OTHER_LOG_PATTERNS and b not in other_tails:
                        other_tails[b] = LogTail(pth)
            for b, tl in other_tails.items():
                for ln in tl.new_lines():
                    if re.search(OTHER_LOG_PATTERNS[b], ln) and len(evs) < 6000:
                        evs.append((round(now, 2), b[:-4], ln.strip()[-200:], ex, ey))
            for ln in tail.new_lines():
                if len(evs) < 6000: evs.append((round(now, 2), 'task_state_machine_node', ln.strip()[-200:], ex, ey))
                new = None
                for pat, st in LOG_STATES:
                    if pat in ln: new = st; break
                m = NAV_RE.search(ln)
                if m:
                    idx = int(m.group(1))
                    if idx != last_idx:
                        last_idx = idx; legs.append((now, idx, m.group(2)))
                        if new is None: new = 'NAVIGATE'
                if 'Reached:' in ln:
                    reached.append((now, ln.split('Reached:', 1)[1].strip())); evs.append((round(now, 2), 'waypoint', 'Reached: ' + ln.split('Reached:', 1)[1].strip(), ex, ey))
                if any(p in ln for p in EVENT_PATTERNS) and 'Navigating to Waypoint' not in ln: events.append((round(now, 1), ln.strip()[-110:]))
                if new and new != state:
                    evs.append((round(now, 2), 'state', f'{state} -> {new}', ex, ey)); state = new; seq.append((now, state))
            p = n.rover()
            if p is None: continue
            cl, who = clearance((p[0], p[1], p[3]), n.obstacles, n.dyn_circle())
            roll, pitch = rpy_of(p[4])
            e = n.est
            pe = (e.pose.position.x - p[0], e.pose.position.y - p[1]) if e is not None else None   # estimator /pose minus ground truth
            tr.append(dict(t=now, x=p[0], y=p[1], yaw=p[3], clr=cl, who=who, roll=roll, pitch=pitch, pe=pe))
            if now - last_row_t[0] >= 1.0 / TRACE_HZ - 1e-6:
                last_row_t[0] = now
                k = len(rows) - 1
                while k > 0 and now - rows[k][0] < 0.5: k -= 1
                if k >= 0 and now - rows[k][0] > 0.2:
                    mv = math.hypot(p[0] - rows[k][1], p[1] - rows[k][2]) / (now - rows[k][0])
                else:
                    mv = 0.0
                def g(name, i=None):
                    v = lat.get(name)
                    if v is None: return ''
                    return v[1] if i is None else v[1][i]
                pl = lat.get('payload_target')
                fault = int(cl < CONTACT_CLR and mv > MOVING); contact = int(cl < CONTACT_CLR)
                if fault != fault_on[0] and len(evs) < 6000:
                    evs.append((round(now, 2), 'fault', 'fault start' if fault else 'fault end', round(p[0], 2), round(p[1], 2)))
                fault_on[0] = bool(fault)
                wpn = legs[-1][2] if legs else ''
                rows.append((now, p[0], p[1], p[3], roll, pitch, e.pose.position.x if e is not None else '', e.pose.position.y if e is not None else '',
                             (2 * math.atan2(e.pose.orientation.z, e.pose.orientation.w)) if e is not None else '', math.hypot(*pe) if pe else '',
                             g('cmd_vel', 0), g('cmd_vel', 1), mv, min(cl, 9.99), who, state, wpn, last_wp[0][0] if last_wp[0] else '', last_wp[0][1] if last_wp[0] else '',
                             g('speed_limit'), g('lane_offset_v2', 0), g('lane_offset_v2', 1), g('lane_offset_v2', 2), g('planner_pause'), g('estop'),
                             g('payload_target', 0), g('payload_target', 1), g('payload_target', 2), (now - pl[0]) if pl else '', fault, contact))
        for ln in tail.new_lines():            # last flush
            if 'Fully Completed' in ln and state != 'COMPLETED': state = 'COMPLETED'; seq.append((n.sim_now() - t0, state))
        duration = n.sim_now() - t0
        out_dir = os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results'))
        os.makedirs(out_dir, exist_ok=True)
        try:
            with open(os.path.join(out_dir, 'trace.csv'), 'w', newline='') as f:
                w = csv.writer(f); w.writerow(TRACE_COLS)
                for r in rows: w.writerow([f'{v:.4f}' if isinstance(v, float) else v for v in r])
            with open(os.path.join(out_dir, 'events.csv'), 'w', newline='') as f:
                w = csv.writer(f); w.writerow(['t', 'source', 'text', 'x', 'y'])
                for r in sorted(evs, key=lambda q: q[0]): w.writerow(r)
        except OSError as ex_:
            res['trace_error'] = str(ex_)
        seen['pose'] = int(e is not None)
        res.update(trace_rows=len(rows), trace_hz=TRACE_HZ, topics_seen=dict(seen), events_rows=len(evs))
        faults = rammed = 0; j = 0
        for i in range(len(tr)):
            while j < i and tr[i]['t'] - tr[j]['t'] > 0.5: j += 1
            dtw = tr[i]['t'] - tr[j]['t']
            v = math.hypot(tr[i]['x'] - tr[j]['x'], tr[i]['y'] - tr[j]['y']) / dtw if dtw > 0.2 else 0.0
            if tr[i]['clr'] < CONTACT_CLR:
                if v > MOVING: faults += 1
                else: rammed += 1
        worst = min(tr, key=lambda q: q['clr']) if tr else None
        roll_deg = math.degrees(max(abs(q['roll']) for q in tr)) if tr else 0.0
        rmax = max(tr, key=lambda q: abs(q['roll'])) if tr else None
        max_roll_at = dict(t=round(rmax['t'], 1), x=round(rmax['x'], 2), y=round(rmax['y'], 2), roll_deg=round(math.degrees(rmax['roll']), 1)) if rmax else None
        contact_windows = []            # consecutive samples (gap <= 1 s) with clearance < CONTACT_CLR: [t_start, t_end, who, min_clr]
        for q in tr:
            if q['clr'] < CONTACT_CLR:
                w = contact_windows[-1] if contact_windows else None
                if w and q['t'] - w['t_end'] <= 1.0:
                    w['t_end'] = round(q['t'], 1); w['min_clr'] = min(w['min_clr'], round(q['clr'], 3))
                else:
                    contact_windows.append(dict(t_start=round(q['t'], 1), t_end=round(q['t'], 1), who=q['who'], min_clr=round(q['clr'], 3), x=round(q['x'], 2), y=round(q['y'], 2)))
        pes = [(math.hypot(*q['pe']), q) for q in tr if q['pe'] is not None]
        pose_err = None
        if pes:
            mx, mq = max(pes, key=lambda a: a[0])
            pose_err = dict(max_m=round(mx, 3), max_at_t=round(mq['t'], 1), max_dxy=(round(mq['pe'][0], 2), round(mq['pe'][1], 2)),
                            end_m=round(pes[-1][0], 3), end_dxy=(round(pes[-1][1]['pe'][0], 2), round(pes[-1][1]['pe'][1], 2)))
        # per-leg time: from the previous 'Reached' (or the first leg start) to this 'Reached'
        leg_rows = []; prev = legs[0][0] if legs else 0.0
        for t, desc in reached:
            leg_rows.append(dict(to=desc, t_start=round(prev, 1), t_end=round(t, 1), leg_s=round(t - prev, 1))); prev = t
        stages = [s for s in EXPECTED_STAGES if any(st == s for _, st in seq)]
        completed = state == 'COMPLETED'
        res.update(duration_sim_s=duration, final_state=state, completed=completed,
                   state_sequence=[(round(t, 1), s) for t, s in seq], stages_entered=stages,
                   stages_not_entered=[s for s in EXPECTED_STAGES if s not in stages],
                   legs=leg_rows, target_waypoint_changes=[(round(t, 1), x, y) for t, x, y in wp_changes],
                   events=events[:80], min_clearance=min(worst['clr'], 9.99) if worst else -1, clr_obstacle=worst['who'] if worst else None,
                   faults=faults, rammed=rammed, max_abs_roll_deg=roll_deg,
                   max_roll_at=max_roll_at, contact_windows=contact_windows, pose_error=pose_err,
                   trace=[dict(t=round(q['t'], 1), x=round(q['x'], 2), y=round(q['y'], 2), yaw=round(q['yaw'], 3), clr=round(min(q['clr'], 9.99), 3),
                               who=q['who'], roll=round(q['roll'], 4), pitch=round(q['pitch'], 4),
                               perr=round(math.hypot(*q['pe']), 3) if q['pe'] is not None else None) for q in tr[::100]],
                   last_pose=(tr[-1]['x'], tr[-1]['y']) if tr else None)
        if not seq[1:] and not wp_changes:
            res['note'] = 'state machine never left INIT and published no waypoint: check <log_dir>/task_state_machine_node.log'
        res['passed'] = bool(completed and faults == 0 and roll_deg < 25)
        res['verdict'] = 'PASS' if res['passed'] else 'FAIL'
        n.destroy_node()
    finally:
        if lamp is not None:
            lamp.stop(); res['lamp_changes'] = lamp.changes
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
    return res


def main():
    r = run_mission(); out = [r]
    if r['verdict'] == 'SKIPPED':
        print(f"[SKIPPED] {r['case']}: {r['reason']}", flush=True)
    else:
        print('state sequence: ' + ' -> '.join(f'{s}@{t:.0f}s' for t, s in r['state_sequence']), flush=True)
        for lg in r['legs']: print(f"  leg to {lg['to']}: {lg['leg_s']:.0f}s (t {lg['t_start']:.0f}..{lg['t_end']:.0f})", flush=True)
        print(f"[{r['verdict']}] {r['case']}: completed={r['completed']} final_state={r['final_state']} t={r['duration_sim_s']:.0f}/{r['timeout_s']:.0f}s "
              f"route={r['route_len_m']:.0f}m faults={r['faults']} rammed={r['rammed']} clr={r['min_clearance']:.2f}({r['clr_obstacle']}) "
              f"roll={r['max_abs_roll_deg']:.1f}@{r['max_roll_at']} pose_err={r['pose_error']} contacts={len(r['contact_windows'])} not_entered={r['stages_not_entered']}", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's9_mission.json'), out)
    print(f"S9: {sum(x['passed'] for x in out)}/{len(out)} passed" + (f" ({sum(x['verdict'] == 'SKIPPED' for x in out)} skipped)" if any(x['verdict'] == 'SKIPPED' for x in out) else ''))


if __name__ == '__main__':
    main()
