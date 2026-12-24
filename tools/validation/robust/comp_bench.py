#!/usr/bin/env python3
"""Competition 2026 bench: start-pose sweep on the no-line field with the real-rover settings, Gazebo GUI + screenshots, and the judge.

  source /opt/ros/jazzy/setup.bash; source install/setup.bash
  python3 tools/validation/robust/comp_bench.py centre p44 m44 ...   # case ids (see CASES); add  --setup none|zr|zrl  (none = no fixes, zr = zone-edge + ramp fixes [default], zrl = zr + LiDAR landmark fixes)
  python3 tools/validation/robust/comp_bench.py --judge DIR          # judge an old run directory again (no Gazebo)
  options: --out DIR (default /tmp/claude-1000/comp_bench) --period S (screenshot period)
Each run takes the Gazebo lock itself (flock /tmp/claude-1000/gz.lock): do not wrap it. ALWAYS with the GUI.

Judge rows (frame = route frame = START box centre; footprint from robot_geometry.yaml (0.98 x 0.71 m) from the ground-truth pose):
  mission completed     COMPLETED within the timeout
  box / ramp / pole     footprint clearance to STATIC BOX 02 and the STOP pole >= 0.02 m; on the ramp strip every corner stays inside the ramp width; outside it the clearance to the ramp side >= 0.02 m
  hard boundary         every footprint corner inside the 12 x 8 m field (map YAML boundary), margin reported (the planner keeps 0.10 m)
  NAV STOP              at the dwell start the footprint is fully inside box 01, the rover stands still during the dwell (>= 3.9 s, < 0.05 m); error = GT distance to the box centre
  STOP sign             a halt happened; first detection range (camera_node event), halt position vs the sign
  PARK                  final GT footprint fully inside the PARK box; error = GT distance to the box centre, heading error
  time                  sim seconds
"""
import csv, fcntl, json, math, os, re, shutil, signal, subprocess, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
import competition_world as W
LOCK = '/tmp/claude-1000/gz.lock'
GUI_CONFIG = os.path.join(ROOT, 'src', 'igvc_simulation', 'config', 'gui_record.config')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
HL, HW = _G['footprint_length'] / 2.0, _G['footprint_width'] / 2.0
CONTACT = 0.02
NAV_C, PARK_C = (4.0, 0.0), (8.8, 5.4)
# id: (spawn x, y, yaw deg, start x, y, yaw deg)
CASES = {'centre': (0, 0, 0, 0, 0, 0), 'p44': (0.4, 0.4, 0, 0.4, 0.4, 0), 'm44': (-0.4, -0.4, 0, -0.4, -0.4, 0),
         'r5': (0.3, -0.3, 5, 0.3, -0.3, 5), 'l5': (-0.3, 0.3, -5, -0.3, 0.3, -5), 'unknown': (0.3, 0.3, 3, 0, 0, 0),
         # owner 2026-12-15: heading correct, only the position in the START box unknown (spawned off-centre, the estimator is told 0, 0, 0)
         'box_vs_softwall': (0, 0, 0, 0, 0, 0), 'box_dy04': (0, 0, 0, 0, 0, 0), 'o_pp': (0.5, 0.5, 0, 0, 0, 0), 'o_mm': (-0.5, -0.5, 0, 0, 0, 0), 'o_pm': (0.5, -0.5, 0, 0, 0, 0), 'o_mp': (-0.5, 0.5, 0, 0, 0, 0)}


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


def corners(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[x + c * a - s * b, y + s * a + c * b] for a in (HL, -HL) for b in (HW, -HW)])


def rect_sdf(px, py, r):
    """Signed distance of points to an axis-aligned rect (x0, y0, x1, y1): negative inside."""
    cx, cy, hx, hy = (r[0] + r[2]) / 2, (r[1] + r[3]) / 2, (r[2] - r[0]) / 2, (r[3] - r[1]) / 2
    dx, dy = np.abs(px - cx) - hx, np.abs(py - cy) - hy
    return np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)) + np.minimum(np.maximum(dx, dy), 0)


def foot_samples(x, y, yaw, step=0.03):
    t = np.arange(-1, 1 + 1e-9, step / HL / 2)
    u = np.arange(-1, 1 + 1e-9, step / HW / 2)
    pts = [(HL * a, sgn * HW) for a in t for sgn in (1, -1)] + [(sgn * HL, HW * b) for b in u for sgn in (1, -1)]
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[x + c * a - s * b, y + s * a + c * b] for a, b in pts])


def clearance_to_rect(x, y, yaw, r):
    """Gap between the footprint and the rect (negative = overlap)."""
    p = foot_samples(x, y, yaw)
    d1 = rect_sdf(p[:, 0], p[:, 1], r).min()
    # rect boundary samples against the footprint (a small rect can sit inside the footprint)
    xs = np.linspace(r[0], r[2], 12); ys = np.linspace(r[1], r[3], 12)
    q = np.array([(a, b) for a in xs for b in (r[1], r[3])] + [(a, b) for b in ys for a in (r[0], r[2])])
    c, s = math.cos(-yaw), math.sin(-yaw)
    lx, ly = c * (q[:, 0] - x) - s * (q[:, 1] - y), s * (q[:, 0] - x) + c * (q[:, 1] - y)
    d2 = rect_sdf(lx, ly, (-HL, -HW, HL, HW)).min()
    return float(min(d1, d2))


def load_trace(path):
    rows = list(csv.DictReader(open(path)))
    f = lambda k: np.array([float(r[k]) if r[k] not in ('', 'nan') else np.nan for r in rows])
    return dict(t=f('t'), x=f('gt_x'), y=f('gt_y'), yaw=f('gt_yaw'), pitch=f('gt_pitch'), roll=f('gt_roll'), ex=f('est_x'), ey=f('est_y'), pe=f('pose_err'))


def load_events(path):
    return list(csv.DictReader(open(path)))


def inside_rect(x, y, yaw, r, m=0.0):
    c = corners(x, y, yaw)
    return bool((c[:, 0] >= r[0] + m).all() and (c[:, 0] <= r[2] - m).all() and (c[:, 1] >= r[1] + m).all() and (c[:, 1] <= r[3] - m).all())


def at(tr, t):
    i = int(np.nanargmin(np.abs(tr['t'] - t)))
    return i


def judge(d):
    res = json.load(open(os.path.join(d, 'comp_mission.json')))[0]
    W.STATIC_BOX['cy'] = 1.5 + float(res.get('box_dy', 0.0))       # a box_vs_softwall run: the box was moved
    G = W.geometry()
    tr = load_trace(os.path.join(d, 'trace.csv'))
    ev = load_events(os.path.join(d, 'events.csv'))
    rows, S = [], dict(case=res.get('case'))
    def add(name, val, lim, ok):
        rows.append((name, val, lim, 'INFO' if ok is None else 'PASS' if ok else 'FAIL'))
    ok_ = np.isfinite(tr['x'])
    n = len(tr['t'])
    if res.get('stalled'):
        add('stalled', f'no progress for 60 s: {res["stalled"]}', 'moves >= 0.15 m per 60 s', False)
    add('mission completed', f'{res.get("completed")} t={res.get("duration_sim_s", 0):.0f}/{res.get("timeout_s", 0):.0f} s final={res.get("final_state")}', 'COMPLETED within timeout', bool(res.get('completed')))
    S.update(completed=bool(res.get('completed')), time_s=round(res.get('duration_sim_s', 0), 1))
    # --- clearance / contact
    rp = G['ramp']; cyr = (rp['y0'] + rp['y1']) / 2; hy = (rp['y1'] - rp['y0']) / 2
    # the ramp is only a side obstacle where it is higher than a wheel climbs without a push (0.05 m): the toe of the slopes (height < 0.05 m) is ground level for a 0.09 m wheel
    k_ = 0.05 / rp['h']
    ramp_rect = (rp['x0'] + k_ * rp['up'], rp['y0'], rp['x1'] - k_ * rp['down'], rp['y1'])
    worst = dict(box=9.9, pole=9.9, ramp=9.9)
    wat = {}
    ramp_off = []
    for i in range(n):
        if not ok_[i]:
            continue
        x, y, yaw = tr['x'][i], tr['y'][i], tr['yaw'][i]
        if math.hypot(x - 6.5, y) < 3.0:
            c = clearance_to_rect(x, y, yaw, G['box'])
            if c < worst['box']: worst['box'], wat['box'] = c, (round(tr['t'][i], 1), round(x, 2), round(y, 2))
        sx, sy = G['sign']
        if math.hypot(x - sx, y - sy) < 3.0:
            c = clearance_to_rect(x, y, yaw, (sx - 0.03, sy - 0.03, sx + 0.03, sy + 0.03))
            if c < worst['pole']: worst['pole'], wat['pole'] = c, (round(tr['t'][i], 1), round(x, 2), round(y, 2))
        if rp['x0'] - 1.5 < x < rp['x1'] + 1.5 and cyr - 3 < y < cyr + 3:
            cc = corners(x, y, yaw)
            if abs(y - cyr) < hy and ramp_rect[0] <= x <= ramp_rect[2]:
                m = hy - np.abs(cc[:, 1] - cyr).max()      # on the strip: every corner must stay inside the ramp width
                c = m
                if m < 0: ramp_off.append(round(tr['t'][i], 1))
            else:
                c = clearance_to_rect(x, y, yaw, ramp_rect) if abs(y - cyr) >= hy else 9.9
            if c < worst['ramp']: worst['ramp'], wat['ramp'] = c, (round(tr['t'][i], 1), round(x, 2), round(y, 2))
    allc = min(worst.values())
    S['min_clr'] = round(allc, 3)
    add('static box 02', f'min footprint gap {worst["box"]:.3f} m at {wat.get("box")}', f'>= {CONTACT} m', worst['box'] >= CONTACT)
    add('ramp sides', f'min margin {worst["ramp"]:.3f} m at {wat.get("ramp")}; {len(ramp_off)} sample(s) with a corner off the ramp width', f'>= {CONTACT} m (corners stay on the strip, or gap to the side), measured where the ramp is higher than 0.05 m', worst['ramp'] >= CONTACT and not ramp_off)
    add('STOP sign pole', f'min footprint gap {worst["pole"]:.3f} m at {wat.get("pole")}', f'>= {CONTACT} m', worst['pole'] >= CONTACT)
    if res.get('box_dy'):
        import yaml
        mp = yaml.safe_load(open(os.path.join(ROOT, 'tools', 'real', 'routes', 'competition_2026_map.yaml')))
        ox, oy = mp['origin']
        sg = [(a - ox, b - oy, c - ox, e - oy) for a, b, c, e in mp['segments']][4:]       # zone / corridor soft walls (not the arena edge)
        crossed = {}
        for i in range(n):
            if not ok_[i]:
                continue
            cc = corners(tr['x'][i], tr['y'][i], tr['yaw'][i])
            ring = [(cc[k], cc[(k + 1) % 4]) for k in range(4)]
            for j, (a, b, c, e) in enumerate(sg):
                for p0, p1 in ring:
                    d1 = (p1[0] - p0[0]) * (b - p0[1]) - (p1[1] - p0[1]) * (a - p0[0]); d2 = (p1[0] - p0[0]) * (e - p0[1]) - (p1[1] - p0[1]) * (c - p0[0])
                    d3 = (e - b) * (p0[0] - a) - (c - a) * (p0[1] - b); d4 = (e - b) * (p1[0] - a) - (c - a) * (p1[1] - b)
                    if d1 * d2 < 0 and d3 * d4 < 0:
                        crossed.setdefault(j, round(tr['t'][i], 1))
        S['softwalls_crossed'] = len(crossed)
        add('soft walls crossed (box moved +%.1f m)' % res['box_dy'], f'footprint crossed {len(crossed)} soft wall segment(s): {sorted(crossed.items())[:6]}', 'INFO: priority = obstacle veto, then boundary, then soft walls; contact rows above must PASS', None)
    # --- boundary
    fld = G['field']; mm = 9.9; mat = None
    for i in range(n):
        if ok_[i]:
            cc = corners(tr['x'][i], tr['y'][i], tr['yaw'][i])
            m = min(cc[:, 0].min() - fld[0], fld[2] - cc[:, 0].max(), cc[:, 1].min() - fld[1], fld[3] - cc[:, 1].max())
            if m < mm: mm, mat = m, (round(tr['t'][i], 1), round(tr['x'][i], 2), round(tr['y'][i], 2))
    S['bnd'] = round(mm, 2)
    add('hard boundary', f'min margin of any corner to the field edge {mm:.2f} m at {mat}', '>= 0 m (planner keeps 0.10 m)', mm >= 0.0)
    # --- NAV STOP
    hold = [e for e in ev if e['source'] == 'task_state_machine_node' and 'holding' in e['text'] and 'Nav Stop' in e['text']]
    if hold:
        t0 = float(hold[0]['t']); i0 = at(tr, t0)
        nxt = [e for e in ev if e['source'] == 'task_state_machine_node' and float(e['t']) > t0 + 0.5 and 'Navigating to Waypoint' in e['text']]
        t1 = float(nxt[0]['t']) if nxt else t0 + 4
        j = [k for k in range(n) if t0 <= tr['t'][k] <= t1 and ok_[k]]
        mv = max(math.hypot(tr['x'][k] - tr['x'][j[0]], tr['y'][k] - tr['y'][j[0]]) for k in j) if j else 9
        err = math.hypot(tr['x'][i0] - NAV_C[0], tr['y'][i0] - NAV_C[1])
        inside = inside_rect(tr['x'][i0], tr['y'][i0], tr['yaw'][i0], G['nav'])
        S.update(nav_err=round(err, 3), nav_inside=inside, nav_est_err=round(float(tr['pe'][i0]), 3))
        add('NAV STOP (box 01)', f'GT {err:.3f} m from the box centre, footprint inside {inside}, dwell {t1 - t0:.1f} s, moved {mv:.3f} m, estimate error {tr["pe"][i0]:.3f} m', 'footprint inside box, dwell >= 3.9 s, still', inside and (t1 - t0) >= 3.9 and mv < 0.05)
    else:
        S.update(nav_err=None, nav_inside=False)
        add('NAV STOP (box 01)', 'the dwell never started', 'dwell', False)
    # --- STOP sign
    sx, sy = G['sign']
    halts = [e for e in ev if e['source'] == 'task_state_machine_node' and 'Halting rover' in e['text']]
    det = [e for e in ev if e['source'] == 'camera_node' and 'STOP' in e['text'] and 'Perception Event' in e['text']]
    txt = []
    if det:
        d0 = det[0]; dd = math.hypot(float(d0['gt_x']) - sx, float(d0['gt_y']) - sy)
        mr = re.search(r'x=([\d.]+)', d0['text'])
        txt.append(f'first STOP read at t={float(d0["t"]):.0f} s, GT {dd:.2f} m from the sign (camera range {mr.group(1) if mr else "?"} m), {len(det)} reads')
        S['sign_first_m'] = round(dd, 2)
    else:
        txt.append('no STOP read')
    if halts:
        h = halts[0]; hx, hy_ = float(h['gt_x']), float(h['gt_y'])
        txt.append(f'halt at GT ({hx:.2f}, {hy_:.2f}): {hx - sx:+.2f} m along x from the sign, {math.hypot(hx - sx, hy_ - sy):.2f} m from it')
        S['sign_halt_dx'] = round(hx - sx, 2)
    add('STOP sign', '; '.join(txt) + f'; halts {len(halts)}', 'a halt happens', len(halts) >= 1)
    # --- PARK
    last = [k for k in range(n) if ok_[k]][-1]
    x, y, yaw = tr['x'][last], tr['y'][last], tr['yaw'][last]
    perr = math.hypot(x - PARK_C[0], y - PARK_C[1])
    inside = inside_rect(x, y, yaw, G['park'])
    S.update(park_err=round(perr, 3), park_inside=inside, park_est_err=round(float(tr['pe'][last]), 3), park_yaw_deg=round(math.degrees(yaw), 1))
    add('PARK (box 05)', f'final GT {perr:.3f} m from the box centre, heading {math.degrees(yaw):.1f} deg, footprint fully inside {inside}, estimate error {tr["pe"][last]:.3f} m', 'footprint fully inside the box', inside and bool(res.get('completed')))
    # --- fixes and pose error
    fx = [e for e in ev if e['source'] == 'pose_fix_node' and '>>> axis fix' in e['text']]
    S['fixes'] = [re.sub(r'^.*>>> axis fix #\d+: ', '', e['text']) for e in fx]
    S['pose_err_max'] = round(float(np.nanmax(tr['pe'])), 3) if n else None
    add('axis fixes', f'{len(fx)} applied: ' + ' | '.join(S['fixes']), 'INFO', None)
    add('pose estimate error', f'max {S["pose_err_max"]} m, end {tr["pe"][last]:.3f} m', 'INFO', None)
    lm = [e for e in ev if e['source'] == 'checkpoint_correction_node' and 'LiDAR landmark fix:' in e['text']]
    S['lidar_fixes'] = [f't={float(e["t"]):.0f}s ' + re.sub(r'^.*LiDAR landmark fix: ', '', e['text'])[:170] for e in lm]
    add('LiDAR landmark fixes', f'{len(lm)} applied' + (': ' + ' | '.join(S['lidar_fixes']) if lm else ''), 'INFO', None)
    rolls = np.nanmax(np.abs(np.degrees(tr['roll']))) if n else 0
    pit = np.nanmax(np.abs(np.degrees(tr['pitch']))) if n else 0
    add('tilt', f'max |roll| {rolls:.1f} deg, max |pitch| {pit:.1f} deg', 'roll < 25', rolls < 25)
    add('time', f'{res.get("duration_sim_s", 0):.0f} sim s', 'INFO', None)
    ok = all(r[3] != 'FAIL' for r in rows)
    S['verdict'] = 'PASS' if ok else 'FAIL'
    S['failed'] = [r[0] for r in rows if r[3] == 'FAIL']
    return rows, ok, S


def report(d, wall=0.0):
    try:
        rows, ok, S = judge(d)
    except Exception as ex:
        rows, ok, S = [('run', f'no result ({ex!r}); see {d}', 'result files', 'FAIL')], False, dict(verdict='FAIL', error=repr(ex))
    lines = [f'{S.get("case", os.path.basename(d))}: {"PASS" if ok else "FAIL"}  (wall {wall:.0f} s)'] + [f'  {r[3]:4s} {r[0]:22s} {r[1]}   [limit {r[2]}]' for r in rows]
    open(os.path.join(d, 'judge.txt'), 'w').write('\n'.join(lines) + '\n')
    json.dump(S, open(os.path.join(d, 'summary.json'), 'w'), indent=1)
    return ok, lines


def run_case(cid, out, setup, period):
    sx, sy, syaw, tx, ty, tyaw = CASES[cid]
    d = os.path.join(out, f'{cid}_{setup}')
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(os.path.join(d, 'logs'), exist_ok=True)
    env = dict(os.environ, COMP_BOX_DY={'box_vs_softwall': '0.8', 'box_dy04': '0.4'}.get(cid, '0'), COMP_SPAWN=f'{sx},{sy},{syaw}', COMP_START=f'{tx},{ty},{tyaw}', COMP_SETUP=setup, COMP_CASE=f'{cid}_{setup}',
               S9_LOGS=os.path.join(d, 'logs'), ROBUST_RESULTS=d, IGVC_SIM_GUI='1', IGVC_SIM_GUI_CONFIG=GUI_CONFIG)
    os.makedirs(os.path.dirname(LOCK), exist_ok=True)
    t0 = time.time(); watcher = run = None
    with open(LOCK, 'a') as lk:
        print(f'{cid}: waiting for the Gazebo lock', flush=True)
        fcntl.flock(lk, fcntl.LOCK_EX)
        try:
            watcher = subprocess.Popen([sys.executable, os.path.join(HERE, 'comp_shots.py'), os.path.join(d, 'shots'), str(period)], env=env, stdout=open(os.path.join(d, 'shots.log'), 'w'),
                                       stderr=subprocess.STDOUT, start_new_session=True)
            run = subprocess.Popen(['timeout', '2400', sys.executable, os.path.join(HERE, 'comp_mission.py')], env=env, stdout=open(os.path.join(d, 'out.txt'), 'w'),
                                   stderr=subprocess.STDOUT, start_new_session=True)
            print(f'{cid}: running (comp_mission pid {run.pid}, screenshots pid {watcher.pid})', flush=True)
            try:
                run.wait(timeout=2500)
            except subprocess.TimeoutExpired:
                stop_group(run)
        finally:
            stop_group(watcher)
            stop_group(run)
            fcntl.flock(lk, fcntl.LOCK_UN)
    return d, time.time() - t0


def main():
    a = sys.argv[1:]
    opt = lambda name, default: a[a.index(name) + 1] if name in a else default
    out = os.path.abspath(opt('--out', '/tmp/claude-1000/comp_bench'))
    if '--judge' in a:
        ok, lines = report(os.path.abspath(opt('--judge', '')))
        print('\n'.join(lines)); sys.exit(0 if ok else 1)
    ids = [x for x in a if x in CASES] or (list(CASES) if 'all' in a else [])
    if not ids:
        sys.exit(__doc__)
    setup = opt('--setup', 'zr')
    assert setup in ('none', 'zr', 'zrl', 'zry'), 'setup: none | zr | zrl | zry'
    os.makedirs(out, exist_ok=True)
    for cid in ids:
        d, wall = run_case(cid, out, setup, float(opt('--period', 15)))
        ok, lines = report(d, wall)
        print('\n'.join(lines), flush=True)


if __name__ == '__main__':
    main()
