#!/usr/bin/env python3
"""S9 full mission: the real task_state_machine_node drives the whole course (waypoints, decision zone, payload grasp, parking, return home)
on top of the full autonomy stack, judged on Gazebo ground truth.

The state machine is started through Sim(extra_nodes=...) next to the stack. The rover stays where the simulator spawned it (course start,
0, 0, yaw 0): nothing is teleported and this test publishes nothing, so the state machine alone owns /target_waypoint.
The node has no state topic, so the state sequence is read from its log (<log_dir>/task_state_machine_node.log; a temp dir when S9_LOGS is
unset) and cross-checked with every change of /target_waypoint (leg starts), both stamped with simulation time.

Pass = COMPLETED log line seen within the timeout AND every payload object ends ON THE ROVER (Gazebo ground truth, `payload k/N secured`; the log
line "falling back to the fixed-pose sequence" is a FAIL too: that path prints "Payload secured!" with nothing grasped) AND no fault (contact, clearance < CONTACT_CLR, while the rover itself moves > 0.05 m/s,
same definition as S3) AND |roll| < 25 deg. Timeout = route length / 0.3 m/s + 120 s (S9_TIMEOUT_S overrides). The route length is read
from the waypoint table in task_state_machine_node.py plus the longer decision branch.
Verdicts: PASS / FAIL / SKIPPED. SKIPPED only when the mission cannot run here at all (executable not installed, or the stack/sim did not
come up); a stage that never gets entered inside the timeout is a FAIL and the stuck state is named.
Reported: state sequence with sim-time stamps, per-leg time, stages entered, min clearance, faults.

Movers: the arena's TrajectoryFollower (25 N) never moves its 5 kg cylinder (static friction 44 N, it tips at 31 N), so the harness removes that plugin
from a temporary copy of the world, makes the cylinder kinematic and moves it with set_pose along its own waypoints at S9_MOVER_SPEED (default 0.4 m/s;
a second mover dynamic_obstacle_2 at 0.75 x that). The trace carries their ground-truth x, y (mv1_*, mv2_*) and the payload ground truth (pl1_* .. pl3_*).
Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), S9_LOGS=<dir>, ROBUST_RESULTS, S9_TIMEOUT_S, S9_CONTACT_CLR (default 0.02 m), S9_WORLD (arena variant SDF), S9_LAMP_OFFSET (s into the lamp cycle at start), S9_LANE_ESTIMATOR=0 (skip lane_estimator_node; by default it runs: it is part of the harness stack since 2026-12-03).
Outputs next to s9_mission.json: trace.csv (10 Hz, whole run) and events.csv (state changes, waypoints, log lines, fault start/end); see s9_failure_report.py.
"""
import csv, glob, math, os, re, subprocess, sys, tempfile, threading, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'simulation'))
import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import PoseStamped, PointStamped, Twist, Vector3
from std_msgs.msg import Bool, Float32
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from harness import Sim, write_result
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
from common import Rc, clearance, arm_clearance, rpy_of, SDF as ARENA_SDF
from s3_dynamic import Mover
from grasp_checks import payload_in_arm_frame, on_holding_area, ARM_BASE_X
from igvc_msgs.msg import ObstacleList
from traffic_signal_controller import TrafficSignalStateMachine

SM_SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_planning', 'igvc_planning', 'task_state_machine_node.py')
CONTACT_CLR = float(os.environ.get('S9_CONTACT_CLR', '0.02'))
MOVING = 0.05
MEAN_SPEED = 0.3
EXPECTED_STAGES = ['NAVIGATE', 'DECISION_ZONE', 'PAYLOAD_GRASP', 'PARKING', 'COMPLETED']
if os.environ.get('S9_ROUTE_FILE'):             # PoC benchmark maps have no decision zone
    EXPECTED_STAGES = [s for s in EXPECTED_STAGES if s != 'DECISION_ZONE']
if os.environ.get('IGVC_ARM', '0') != '1':      # PoC round: no arm, the payload stage is skipped (not failed). IGVC_ARM=1 = arm fitted
    EXPECTED_STAGES = [s for s in EXPECTED_STAGES if s != 'PAYLOAD_GRASP']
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
              'payload_age', 'fault', 'contact', 'pl1_x', 'pl1_y', 'pl1_z', 'pl2_x', 'pl2_y', 'pl2_z', 'pl3_x', 'pl3_y', 'pl3_z', 'mv1_x', 'mv1_y', 'mv2_x', 'mv2_y', 'dyn_n']
MAX_PAYLOAD_COLS = 3
MOVER_SPEED = float(os.environ.get('S9_MOVER_SPEED', '0.4'))
FALLBACK_TXT = 'falling back to the fixed-pose sequence'
# 'on the rover' = the payload centre is inside the deck footprint (base_link frame) and between just below and 0.4 m above the deck top
DECK_HX, DECK_HY, DECK_Z_LO, DECK_Z_HI = _G['footprint_length'] / 2.0, _G['footprint_width'] / 2.0, -0.06, 0.40
OTHER_LOG_PATTERNS = {'camera_node.log': r'QR|Sign|sign|lamp|Lamp|signal|Signal|payload|Payload|lock|lane|Lane', 'checkpoint_correction_node.log': r'.',
                      'local_planner_node.log': r'escape|Escape|detour|Detour|stuck|pause|Pause|boundary|blocked|No safe|stop'}
EVENT_PATTERNS = ['Traffic', 'Decision', 'decode', 'grasp', 'Grasp', 'Parking', 'parking', 'Parked', 'Reached:']
NAV_RE = re.compile(r'Navigating to Waypoint \[(\d+)\]: (.*?) \((-?[\d.]+), (-?[\d.]+)\)')


def read_route():
    """Default waypoints and the two decision branches from the state machine source (no import: no rclpy needed for the table)."""
    if os.environ.get('S9_ROUTE_FILE'):      # PoC benchmark map (poc_bench.py): the route is a YAML file, there is no decision zone
        import yaml
        return [(float(w[0]), float(w[1]), str(w[2])) for w in yaml.safe_load(open(os.environ['S9_ROUTE_FILE']))['waypoints']], [], []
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
    k = next((i for i, w in enumerate(wps) if 'Decision Zone Entry' in w[2]), None)
    if k is None or not (left and right):        # PoC route file: no decision zone
        return plen(base)
    k += 1                                       # index in `base`
    return max(plen(base[:k + 1] + [(b[0], b[1]) for b in br] + base[k + 1:]) for br in (left, right))


def sm_installed():
    r = subprocess.run(['ros2', 'pkg', 'executables', 'igvc_planning'], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    return 'task_state_machine_node' in r.stdout


def world_info(path):
    """(payload model names sorted, {mover name: dict(wps, z)}) from a world file."""
    root = ET.parse(path).getroot()
    pls, mv = [], {}
    for m in root.iter('model'):
        n = m.get('name')
        if n.startswith('payload_object'):
            pls.append(n)
        elif n.startswith('dynamic_obstacle'):
            wp = [tuple(float(v) for v in w.text.split()) for w in m.iter('waypoint')]
            pose = [float(v) for v in (m.findtext('pose') or '0 0 0.4').split()]
            if len(wp) > 1:
                mv[n] = dict(wps=wp, z=pose[2])
    return sorted(pls, key=lambda q: (len(q), q)), mv


def make_kinematic_world(src):
    """Copy of the world with the TrajectoryFollower plugin removed from every dynamic_obstacle* and its link kinematic without gravity (the harness moves it).
    Written next to the source so relative texture paths still resolve; the caller removes it."""
    tree = ET.parse(src)
    if os.environ.get('S9_NO_MOVERS', '1') == '1':           # movers OFF (user 2026-12-05: test the maps without movers first)
        for parent in tree.getroot().iter():
            for m in [c for c in parent if c.tag == 'model' and c.get('name', '').startswith('dynamic_obstacle')]:
                parent.remove(m)
    for m in tree.getroot().iter('model'):
        if not m.get('name', '').startswith('dynamic_obstacle'):
            continue
        for pl in list(m.findall('plugin')):
            if 'trajectory-follower' in pl.get('filename', ''):
                m.remove(pl)
        link = m.find('link')
        for tag in ('gravity', 'kinematic'):
            e = link.find(tag)
            if e is None:
                e = ET.Element(tag); link.insert(0, e)
            e.text = 'false' if tag == 'gravity' else 'true'
    out = os.path.join(os.path.dirname(os.path.abspath(src)), '_variant_s9_kin_%d.sdf' % os.getpid())
    tree.write(out)
    return out


def payload_status(sim, name, rover_xyyaw, rover_z):
    """dict(on_rover, on_holding, arm_frame) for one payload model from Gazebo ground truth."""
    pl = sim.gt.get(name)
    if pl is None or rover_xyyaw is None:
        return dict(name=name, seen=pl is not None, on_rover=False, on_holding=False, arm_frame=None)
    xa, ya, za = payload_in_arm_frame(pl, rover_xyyaw, rover_z)
    on = abs(xa + ARM_BASE_X) <= DECK_HX and abs(ya) <= DECK_HY and DECK_Z_LO <= za <= DECK_Z_HI
    return dict(name=name, seen=True, on_rover=bool(on), on_holding=bool(on_holding_area(pl, rover_xyyaw, rover_z)),
                arm_frame=[round(xa, 3), round(ya, 3), round(za, 3)], world=[round(pl[0], 3), round(pl[1], 3), round(pl[2], 3)])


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
        # S9_LAMP_NEAR (m, with IGVC_SIGNAL_XY): hold the lamp GREEN until the rover is that close to the signal, then start the cycle at S9_LAMP_OFFSET.
        # A time offset cannot aim a phase at the rover: amber slows it and bends / pauses move its arrival by tens of seconds (poc_bench 2026-12-05:
        # RED came on 6 m out, the rover reached the 3.0 m action range only after it had turned green).
        near, sxy = os.environ.get('S9_LAMP_NEAR'), os.environ.get('IGVC_SIGNAL_XY')
        if near and sxy:
            sx, sy = (float(v) for v in sxy.split(','))
            self.sig.set_state('green')
            while not self.stop_ev.is_set():
                r = self.node.rover()
                if r is not None and math.hypot(r[0] - sx, r[1] - sy) <= float(near):
                    break
                self.ex.spin_once(timeout_sec=0.05)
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
    src_world = os.environ.get('S9_WORLD') or ARENA_SDF
    payload_names, mover_defs = world_info(src_world)
    if os.environ.get('S9_NO_MOVERS', '1') == '1':
        mover_defs = {}
    kin_world = make_kinematic_world(src_world)
    res.update(speed_source=os.environ.get('IGVC_TEST_SPEED_SOURCE') or 'flow', payload_total=len(payload_names), payload_names=payload_names, mover_names=sorted(mover_defs))
    extra_np = {}
    if os.environ.get('S9_ROUTE_FILE'):                    # PoC benchmark map: route + the map's own LiDAR landmark file (tools/sim/poc_maps.py)
        extra_np['task_state_machine_node'] = ['route_file:=' + os.environ['S9_ROUTE_FILE']]
    if os.environ.get('S9_LANDMARK_MAP'):
        extra_np['checkpoint_correction_node'] = ['landmark_map_file:=' + os.environ['S9_LANDMARK_MAP']]
    sim = Sim(stack=True, log_dir=log_dir, extra_nodes=[('igvc_planning', 'task_state_machine_node')], skip=('lane_estimator_node',) if os.environ.get('S9_LANE_ESTIMATOR') == '0' else (),
              world_file=kin_world,        # S9_WORLD: an arena variant (s9_envs.py); unset = igvc_arena.sdf. Always a kinematic-mover copy (make_kinematic_world)
              node_params={'local_planner_node': ['traversable_zones:=[17.3,-3.2,23.8,-1.8]',   # same climbable-ramp declaration as S1
                                                   # narrow-surface line tracking: bridge deck 1.2 m wide (y -3.1..-1.9, x 14.15..17.5 with its entry ramp), then the ramp / plateau
                                                   # (ramp zone ends at x 23.2, before the tunnel mouth at 24.2: corridor mode drives the tunnel)
                                                   'narrow_zones:=[14.15,-3.1,17.5,-1.9,17.3,-3.2,23.2,-1.8]'],
                           # sim flow sensor has a +3 % scale error (flow_scale_err); calibrated start like S3/S11/S14 (flow_calib.py)
                           'pose_estimator_node': ['flow_scale_init:=' + os.environ.get('S9_FLOW_SCALE_INIT', '1.03')], **extra_np})
    lamp = None; mover = None
    try:
        rclpy.init()
        try:
            sim.start(); time.sleep(4)
        except Exception as e:
            res.update(verdict='SKIPPED', reason=f'simulation did not come up: {e}')
            return res
        lamp = LampCycler(sim); lamp.start()      # arena signal cycles for the whole run; stopped in the finally below
        patrols = [(nm, d['wps'], MOVER_SPEED * (0.75 if nm != 'dynamic_obstacle' else 1.0), True, d['z']) for nm, d in sorted(mover_defs.items())]
        mover = Mover(patrols) if patrols else None
        if mover: mover.start()                   # set_pose at ~100 Hz on Gazebo's sim clock; stopped in the finally below
        n = Rc(sim.gt, world=kin_world); n.spin_for(1)   # clearance against the variant's obstacle poses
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
        dyn_seen = {'t': -1e9, 'n': 0, 'msgs': 0}
        def dyn_cb(m):
            if m.obstacles: dyn_seen.update(t=n.sim_now(), n=len(m.obstacles), msgs=dyn_seen['msgs'] + 1)
        n.create_subscription(ObstacleList, '/dynamic_obstacles', dyn_cb, 10)     # non-empty only above the node's speed threshold (0.18 m/s)
        gt_ext = {nm: [] for nm in payload_names + sorted(mover_defs)}             # (t, x, y, z) ground truth, for ranges and displacement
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
            acl, awho = (1e9, None) if os.environ.get('IGVC_ARM', '0') != '1' else arm_clearance((p[0], p[1], p[3]), n.obstacles, n.joints)   # arm links (the footprint covers wheels, chassis, mounts); arm off = no arm in the model
            if acl < cl: cl, who = acl, 'arm:' + str(awho)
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
                pgt = []
                for k in range(MAX_PAYLOAD_COLS):
                    q = sim.gt.get(payload_names[k]) if k < len(payload_names) else None
                    pgt += [q[0], q[1], q[2]] if q else ['', '', '']
                mgt = []
                for nm in ('dynamic_obstacle', 'dynamic_obstacle_2'):
                    q = sim.gt.get(nm)
                    mgt += [q[0], q[1]] if q else ['', '']
                    if q: gt_ext.setdefault(nm, []).append((now, q[0], q[1], q[2]))
                for nm in payload_names:
                    q = sim.gt.get(nm)
                    if q: gt_ext[nm].append((now, q[0], q[1], q[2]))
                fault = int(cl < CONTACT_CLR and mv > MOVING); contact = int(cl < CONTACT_CLR)
                if fault != fault_on[0] and len(evs) < 6000:
                    evs.append((round(now, 2), 'fault', 'fault start' if fault else 'fault end', round(p[0], 2), round(p[1], 2)))
                fault_on[0] = bool(fault)
                wpn = legs[-1][2] if legs else ''
                rows.append((now, p[0], p[1], p[3], roll, pitch, e.pose.position.x if e is not None else '', e.pose.position.y if e is not None else '',
                             (2 * math.atan2(e.pose.orientation.z, e.pose.orientation.w)) if e is not None else '', math.hypot(*pe) if pe else '',
                             g('cmd_vel', 0), g('cmd_vel', 1), mv, min(cl, 9.99), who, state, wpn, last_wp[0][0] if last_wp[0] else '', last_wp[0][1] if last_wp[0] else '',
                             g('speed_limit'), g('lane_offset_v2', 0), g('lane_offset_v2', 1), g('lane_offset_v2', 2), g('planner_pause'), g('estop'),
                             g('payload_target', 0), g('payload_target', 1), g('payload_target', 2), (now - pl[0]) if pl else '', fault, contact, *pgt, *mgt,
                             dyn_seen['n'] if n.sim_now() - dyn_seen['t'] < 0.5 else 0))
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
        # ---- pick verdict: Gazebo ground truth of every payload object, and the log (the legacy fixed-pose path prints 'Payload secured!' with nothing grasped)
        # rover pose from the SAME ground-truth snapshot as the payload: the last trace sample can be over 1 s older while the rover still
        # drives at the timeout (S9 run 9, 2026-12-04: the payload on the deck was judged 1.2 m ahead of the arm and 'not secured')
        rgt = sim.gt.get('igvc_rover')
        rz = (rgt or (0, 0, 0.0))[2]
        rxy = (rgt[0], rgt[1], rgt[3]) if rgt else ((tr[-1]['x'], tr[-1]['y'], tr[-1]['yaw']) if tr else None)
        pst = [payload_status(sim, nm, rxy, rz) for nm in payload_names]
        for st in pst:
            g = gt_ext.get(st['name']) or []
            st['start'] = [round(g[0][1], 2), round(g[0][2], 2)] if g else None
            st['moved_m'] = round(max(math.hypot(q[1] - g[0][1], q[2] - g[0][2]) for q in g), 2) if g else None
        try:
            smlog = open(os.path.join(log_dir, 'task_state_machine_node.log'), errors='replace').read()
        except OSError:
            smlog = ''
        fallback = FALLBACK_TXT in smlog
        secured = sum(1 for st in pst if st['on_rover'])
        arm_off = os.environ.get('IGVC_ARM', '0') != '1'
        pick_ok = arm_off or ((not payload_names or secured == len(payload_names)) and not fallback)   # arm off: payload checks SKIP
        mv_range = {}
        for nm in sorted(mover_defs):
            g = gt_ext.get(nm) or []
            if g:
                mv_range[nm] = dict(y_min=round(min(q[2] for q in g), 2), y_max=round(max(q[2] for q in g), 2), x_min=round(min(q[1] for q in g), 2), x_max=round(max(q[1] for q in g), 2),
                                    range_y=round(max(q[2] for q in g) - min(q[2] for q in g), 2), speed_cmd=round(MOVER_SPEED * (0.75 if nm != 'dynamic_obstacle' else 1.0), 2))
        res.update(payload_secured=secured, payload_status=pst, fallback_seen=fallback, pick_ok=bool(pick_ok), payload_line=('payload SKIPPED (arm off)' if arm_off else f'payload {secured}/{len(payload_names)} secured'),
                   vision_picks=smlog.count('Vision grasp: aligned'), released_on_holding=smlog.count('payload released on the holding area'),
                   log_secured=smlog.count('Payload secured!'), log_not_secured=smlog.count('Payload NOT secured'),
                   mover_range=mv_range, dyn_msgs_nonempty=dyn_seen['msgs'])
        res['passed'] = bool(completed and faults == 0 and roll_deg < 25 and pick_ok)
        res['verdict'] = 'PASS' if res['passed'] else 'FAIL'
        n.destroy_node()
    finally:
        if mover is not None:
            mover.running = False
        try: os.remove(kin_world)
        except OSError: pass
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
              f"speed_source={r.get('speed_source')} {r.get('payload_line', 'payload ?')} fallback={r.get('fallback_seen')} vision_picks={r.get('vision_picks')} "
              f"mover_y={ {k: (v['y_min'], v['y_max']) for k, v in (r.get('mover_range') or {}).items()} } "
              f"roll={r['max_abs_roll_deg']:.1f}@{r['max_roll_at']} pose_err={r['pose_error']} contacts={len(r['contact_windows'])} not_entered={r['stages_not_entered']}", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's9_mission.json'), out)
    print(f"S9: {sum(x['passed'] for x in out)}/{len(out)} passed" + (f" ({sum(x['verdict'] == 'SKIPPED' for x in out)} skipped)" if any(x['verdict'] == 'SKIPPED' for x in out) else ''))


if __name__ == '__main__':
    main()
