#!/usr/bin/env python3
"""PoC benchmark: 6 maps (easy 1-2, medium 3-4, hard 5-6) driven by the real full-mission stack (s9_mission.py) with the Gazebo GUI and screenshots.

  source /opt/ros/jazzy/setup.bash; source install/setup.bash
  python3 tools/validation/robust/poc_bench.py 1            # map 1 (1..6) ; several ids allowed
  python3 tools/validation/robust/poc_bench.py all          # all 6, one after the other
  python3 tools/validation/robust/poc_bench.py 1 --headless # no GUI, no screenshots
  python3 tools/validation/robust/poc_bench.py --judge DIR  # judge an old run directory again (no Gazebo)
  options: --out DIR (default /tmp/claude-1000/poc_bench) --period S (screenshot period, default 20 s)

README. The maps, routes and LiDAR landmark files come from tools/sim/poc_maps.py (--check prints every gap / lane / bend number; --write writes
src/igvc_simulation/worlds/poc_bench_N.sdf and src/igvc_bringup/config/poc_routes/poc_bench_N{,_landmarks}.yaml, which this runner regenerates before a run).
The runner starts s9_mission.py per map with S9_WORLD, S9_ROUTE_FILE (route_file parameter of task_state_machine_node), S9_LANDMARK_MAP (the map's own
LiDAR landmark file), IGVC_SIGNAL_XY (signal position), S9_LAMP_OFFSET, inside flock /tmp/claude-1000/gz.lock, with s9_shots.py taking screenshots into
OUT/mN/shots. No arm (arm_enabled false), no payload / pick bay, no decision zone / QR board. Flow-sensor speed source (the s9 default).
Result per map: OUT/mN/judge.txt (+ s9_mission.json, trace.csv, events.csv, logs/); OUT/summary.txt = one table row per map. Verdict = all rows PASS.
Rows and where each limit comes from (nothing is looser than the existing tests; where no limit exists the value is INFO):
  mission completed       s9_mission: COMPLETED within its timeout (route length / 0.3 m/s + 120 s; S9_TIMEOUT_S overrides)
  no contact              s9_mission faults == 0 (clearance < 0.02 m while moving) and no contact window at all (s9_failure_report), roll < 25 deg
  tape                    ground-truth footprint corner on / over the map's own tape: max_over <= 0 (S1 limit, tape_check.py rule with the map's half-widths)
  bay k position / yaw    last GT pose while the bay is the target: <= 0.25 m and <= 8 deg (s5_parking.py limits); 'Parking timeout' in the log = FAIL
  final stop              GT distance to the last waypoint <= 0.5 m (no existing limit: the node accepts 'Home' within 0.35 m of its OWN pose estimate, S9 end pose error was up to 0.21 m; tighten when the node does)
  signs                   state machine log: every STOP sign halted (Halting rover), speed signs gave /speed_limit, RED was followed by GREEN (s2b_sign_actions rules)
  pose error              INFO (s9_failure_report flags a drift above 0.3 m; no hard limit exists)
Not covered here: E-stop / watchdog (s9_mission publishes nothing; use s6_estop_watchdog.py) and the arrow signs (see poc_maps.py ARROWS).
"""
import csv, fcntl, json, math, os, re, shutil, signal, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
LOCK = '/tmp/claude-1000/gz.lock'
GUI_CONFIG = os.path.join(ROOT, 'src', 'igvc_simulation', 'config', 'gui_record.config')
TAPE_HALF, HALF_L, HALF_W, NEAR_M = 0.045, _G['footprint_length'] / 2.0, _G['footprint_width'] / 2.0, 1.2
PARK_POS_M, PARK_YAW_DEG, FINAL_M = 0.25, 8.0, 0.50


def stop_group(p, grace=8):
    if p is None or p.poll() is not None:
        return
    for sg, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        try:
            os.killpg(p.pid, sg)
        except (ProcessLookupError, PermissionError):
            return
        try:
            p.wait(timeout=wait)
            return
        except subprocess.TimeoutExpired:
            pass


def seg_dist(px, py, ax, ay, bx, by):
    """Distance from points (px, py) to every segment; returns the minimum per point."""
    import numpy as np
    dx, dy = bx - ax, by - ay
    L2 = np.maximum(dx * dx + dy * dy, 1e-12)
    t = np.clip(((px[:, None] - ax[None]) * dx[None] + (py[:, None] - ay[None]) * dy[None]) / L2[None], 0, 1)
    return np.hypot(px[:, None] - ax[None] - t * dx[None], py[:, None] - ay[None] - t * dy[None])


def tape_over(B, tr):
    """tr: arrays t, x, y, yaw. Max (corner distance to the nearest centre line - inner tape edge) over rows near the lane; windows above 0."""
    import numpy as np
    x, y, h, hw, _ = B.arrays()
    ax, ay, bx, by = x[:-1], y[:-1], x[1:], y[1:]
    hwm = 0.5 * (hw[:-1] + hw[1:])
    worst, wat, over_s, last_t = -9.0, None, 0.0, None
    for k in range(0, len(tr['t'])):
        px, py, yaw = tr['x'][k], tr['y'][k], tr['yaw'][k]
        c, s = math.cos(yaw), math.sin(yaw)
        cx = np.array([px + c * dl - s * dw for dl in (HALF_L, -HALF_L) for dw in (HALF_W, -HALF_W)])
        cy = np.array([py + s * dl + c * dw for dl in (HALF_L, -HALF_L) for dw in (HALF_W, -HALF_W)])
        d0 = seg_dist(np.array([px]), np.array([py]), ax, ay, bx, by)[0]
        if d0.min() > NEAR_M + 0.6:
            continue
        D = seg_dist(cx, cy, ax, ay, bx, by)
        j = D.argmin(axis=1)
        over = float(max(D[i, j[i]] - (hwm[j[i]] - TAPE_HALF) for i in range(4)))
        if over > worst:
            worst, wat = over, (round(tr['t'][k], 1), round(px, 2), round(py, 2))
        if over > 0 and last_t is not None:
            over_s += tr['t'][k] - last_t
        last_t = tr['t'][k]
    return worst, wat, over_s


def load_trace(path):
    rows = list(csv.DictReader(open(path)))
    f = lambda k: [float(r[k]) if r[k] not in ('', 'nan') else float('nan') for r in rows]
    return dict(t=f('t'), x=f('gt_x'), y=f('gt_y'), yaw=f('gt_yaw'), wp=[r['wp_name'] for r in rows], pose_err=f('pose_err'))


def judge(n, d, B=None):
    """-> (rows, ok). rows: (name, value text, limit text, verdict PASS/FAIL/INFO)."""
    import numpy as np
    import poc_maps
    B = B or poc_maps.build(n)
    rows = []
    res = json.load(open(os.path.join(d, 's9_mission.json')))[0]
    tr = load_trace(os.path.join(d, 'trace.csv'))
    log = ''
    try:
        log = open(os.path.join(d, 'logs', 'task_state_machine_node.log'), errors='replace').read()
    except OSError:
        pass
    def add(name, val, lim, ok):
        rows.append((name, val, lim, 'INFO' if ok is None else 'PASS' if ok else 'FAIL'))
    add('mission completed', f'{res.get("completed")} t={res.get("duration_sim_s", 0):.0f}/{res.get("timeout_s", 0):.0f} s final={res.get("final_state")}', 'COMPLETED within timeout', bool(res.get('completed')))
    ncw = len(res.get('contact_windows') or [])
    add('no contact', f'faults {res.get("faults")}, rammed {res.get("rammed")}, contact windows {ncw}, min clr {res.get("min_clearance", 0):.3f} m ({res.get("clr_obstacle")}), roll {res.get("max_abs_roll_deg", 0):.1f} deg',
        'faults 0, no contact window, roll < 25', res.get('faults', 1) == 0 and ncw == 0 and res.get('max_abs_roll_deg', 99) < 25)
    arr = dict(t=np.array(tr['t']), x=np.array(tr['x']), y=np.array(tr['y']), yaw=np.array(tr['yaw']))
    ok_rows = np.isfinite(arr['x']) & np.isfinite(arr['yaw'])
    arr = {k: v[ok_rows] for k, v in arr.items()}
    worst, wat, over_s = tape_over(B, arr)
    add('tape crossings', f'max over {worst:.3f} m at {wat}, {over_s:.1f} s over', 'max over <= 0 (S1)', worst <= 0.0)
    wp = np.array(tr['wp'])[ok_rows]
    for b in B.bays:
        m = np.array([w.startswith(f'Parking Bay {b["k"]} ') for w in wp])
        if not m.any():
            add(f'bay {b["k"]} ({b["yaw_deg"]} deg)', 'never targeted', f'<= {PARK_POS_M} m, {PARK_YAW_DEG} deg', False)
            continue
        i = np.where(m)[0][-1]
        dp = math.hypot(arr['x'][i] - b['x'], arr['y'][i] - b['y'])
        dy = abs(math.degrees(math.atan2(math.sin(arr['yaw'][i] - math.radians(b['yaw_deg'])), math.cos(arr['yaw'][i] - math.radians(b['yaw_deg'])))))
        add(f'bay {b["k"]} ({b["yaw_deg"]} deg)', f'position {dp:.3f} m, heading {dy:.1f} deg (t {arr["t"][i]:.0f} s)', f'<= {PARK_POS_M} m, {PARK_YAW_DEG} deg (s5)', dp <= PARK_POS_M and dy <= PARK_YAW_DEG)
    add('parking timeout', f'{log.count("Parking timeout")} line(s)', '0', log.count('Parking timeout') == 0)
    fd = math.hypot(arr['x'][-1] - B.final[0], arr['y'][-1] - B.final[1]) if len(arr['x']) else 99.0
    add('final stop', f'GT {fd:.3f} m from the last waypoint', f'<= {FINAL_M} m (node accepts Home within 0.35 m of its own pose + S9 end pose error)', fd <= FINAL_M)
    n_stop = sum(1 for s in B.signs if s['what'] == 'stop')
    n_speed = sum(1 for s in B.signs if s['what'] != 'stop')
    halts, lims = len(re.findall(r'Halting rover for [0-9.]+s', log)), len(re.findall(r'-> /speed_limit =', log))
    add('STOP signs', f'{halts} halt(s) for {n_stop} sign(s)', '>= number of STOP signs', halts >= n_stop)
    add('speed-limit signs', f'{lims} /speed_limit line(s) for {n_speed} sign(s)', '>= number of speed signs', lims >= n_speed)
    red, green, amber = log.find('RED light detected'), log.rfind('GREEN light detected'), log.count('AMBER light')
    # s2b rule: RED must be read and a GREEN resume must follow it; a lamp aimed at amber needs AMBER reads instead. Never 'not run = pass'.
    sig_ok = (amber > 0) if B.lamp_target == 'amber' else (red >= 0 and green > red)
    add('signal', f'RED read {red >= 0}, GREEN resume after it {green > red >= 0}, AMBER reads {amber}; lamp aimed at {B.lamp_target}; lamp changes {len(res.get("lamp_changes") or [])}', 'RED then GREEN, or AMBER reads when aimed at amber (s2b)', sig_ok)
    pe = res.get('pose_error') or {}
    add('pose error', f'max {pe.get("max_m")} m, end {pe.get("end_m")} m', 'INFO (flag > 0.3 m)', None)
    if res.get('mover_range'):
        add('movers', json.dumps(res['mover_range'])[:160], 'speed 0.4 m/s (harness)', None)
    for node_, key_ in (('local_planner_node', 'sensor use:'), ('lane_estimator_node', 'sensor use (lane_estimator):')):
        try:
            lines_ = [ln for ln in open(os.path.join(d, 'logs', node_ + '.log'), errors='replace') if key_ in ln]
        except OSError:
            lines_ = []
        add('sensor use' + ('' if node_ == 'local_planner_node' else ' (lane)'), lines_[-1].split(key_, 1)[1].strip()[:300] if lines_ else 'no line in the log', 'INFO', None)
    ok = all(r[3] != 'FAIL' for r in rows)
    return rows, ok


def run_map(n, out, gui, period):
    import poc_maps
    B = poc_maps.build(n)
    p = poc_maps.write(B)
    d = os.path.join(out, f'm{n}')
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(os.path.join(d, 'logs'), exist_ok=True)
    os.makedirs(os.path.join(d, 'shots'), exist_ok=True)
    env = dict(os.environ, S9_WORLD=p['world'], S9_ROUTE_FILE=p['route'], S9_LANDMARK_MAP=p['landmarks'], IGVC_SIGNAL_XY=f'{B.signal["x"]:.3f},{B.signal["y"]:.3f}',
               S9_LAMP_OFFSET=str(B.lamp_offset()), S9_LAMP_NEAR=str(B.lamp_near()), S9_LOGS=os.path.join(d, 'logs'), ROBUST_RESULTS=d)
    if gui:
        env.update(IGVC_SIM_GUI='1', IGVC_SIM_GUI_CONFIG=GUI_CONFIG)
    os.makedirs(os.path.dirname(LOCK), exist_ok=True)
    t0 = time.time()
    watcher = run = None
    with open(LOCK, 'a') as lk:
        print(f'map {n}: waiting for the Gazebo lock', flush=True)
        fcntl.flock(lk, fcntl.LOCK_EX)
        try:
            if gui:
                watcher = subprocess.Popen([sys.executable, os.path.join(HERE, 's9_shots.py'), out, str(period), f'm{n}'], env=env, stdout=open(os.path.join(d, 'shots.log'), 'w'),
                                           stderr=subprocess.STDOUT, start_new_session=True)
            run = subprocess.Popen(['timeout', '4000', sys.executable, os.path.join(HERE, 's9_mission.py')], env=env, stdout=open(os.path.join(d, 'out.txt'), 'w'),
                                   stderr=subprocess.STDOUT, start_new_session=True)
            print(f'map {n}: running (s9_mission pid {run.pid}' + (f', screenshots pid {watcher.pid}' if watcher else '') + f'), lamp offset {env["S9_LAMP_OFFSET"]} s', flush=True)
            try:
                run.wait(timeout=4600)
            except subprocess.TimeoutExpired:
                stop_group(run)
        finally:
            stop_group(watcher)
            stop_group(run)
            fcntl.flock(lk, fcntl.LOCK_UN)
    return d, time.time() - t0


def report(n, d, wall, B=None):
    title = ''
    try:
        rows, ok = judge(n, d, B)
    except Exception as ex:                       # no result file: the run never finished
        rows, ok = [('run', f'no result ({ex!r}); see {d}/out.txt', 'result files', 'FAIL')], False
    lines = [f'map {n}: {"PASS" if ok else "FAIL"}  (wall {wall:.0f} s)'] + [f'  {r[3]:4s} {r[0]:22s} {r[1]}   [limit {r[2]}]' for r in rows]
    open(os.path.join(d, 'judge.txt'), 'w').write('\n'.join(lines) + '\n')
    return ok, lines


def main():
    a = sys.argv[1:]
    def opt(name, default):
        return a[a.index(name) + 1] if name in a else default
    out = os.path.abspath(opt('--out', '/tmp/claude-1000/poc_bench'))
    if '--judge' in a:
        d = os.path.abspath(opt('--judge', ''))
        n = int(re.search(r'm(\d)$', d.rstrip('/')).group(1))
        ok, lines = report(n, d, 0.0)
        print('\n'.join(lines))
        sys.exit(0 if ok else 1)
    ids = [int(x) for x in a if re.fullmatch(r'[1-6]', x)] or (list(range(1, 7)) if 'all' in a else [])
    if not ids:
        sys.exit(__doc__)
    if not shutil.which('ros2') or not shutil.which('gz'):
        sys.exit('ros2 / gz not on PATH: source /opt/ros/jazzy/setup.bash and install/setup.bash first')
    gui = '--headless' not in a
    os.makedirs(out, exist_ok=True)
    allok = True
    for n in ids:
        d, wall = run_map(n, out, gui, float(opt('--period', 20)))
        ok, lines = report(n, d, wall)
        print('\n'.join(lines), flush=True)
        with open(os.path.join(out, 'summary.txt'), 'a') as f:
            f.write(f'map {n}: {"PASS" if ok else "FAIL"} wall={wall:.0f}s' + ''.join('  ' + l.strip() for l in lines[1:] if l.strip().startswith('FAIL')) + '\n')
        allok &= ok
    print('POC BENCH: ' + ('ALL PASS' if allok else 'NOT ALL PASS'))
    sys.exit(0 if allok else 1)


if __name__ == '__main__':
    main()
