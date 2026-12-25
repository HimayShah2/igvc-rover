#!/usr/bin/env python3
"""Grand finale bench: drive the maps of tools/sim/finale_maps.py with the real-rover nodes, judge them from ground truth, record a dataset.

  source /opt/ros/jazzy/setup.bash; source install/setup.bash
  python3 tools/validation/robust/finale_bench.py F1 F2 F4 ...      # cases; 'F4' = all F4 scenarios, 'all' = every case
  options: --seed N --variants K   seeded variants            --noise low|nominal|high (default nominal)
           --layout NAME  --lighting NAME  --weather NAME (see finale_maps.py)
           --out DIR (default /tmp/claude-1000/finale_bench)  --headless (no GUI, no screenshots)  --period S
           --data DIR (default ~/igvc-finale-data/<time>)     --no-data
  python3 tools/validation/robust/finale_bench.py --judge RUN_DIR   # judge an old run again (no Gazebo)
Each run takes the Gazebo lock itself (flock /tmp/claude-1000/gz.lock): do not wrap it.

Limits (as in comp_bench / block56_bench): completed; footprint gap to every solid and mover >= 0.02 m; inside the hard boundary; every corner
on the ramp / bridge; no red-light crossing; a halt at each STOP sign; the decision branch; the footprint fully inside the parking bay and the
finish zone; payload stays on the rover. F1S is allowed to fail: it is the steep ramp, reported as a physical limit."""
import csv
import fcntl
import json
import math
import os
import re
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
import comp_bench as CB        # noqa: E402  (footprint, trace, stop_group)
import finale_maps as FM       # noqa: E402
import finale_labels as FL     # noqa: E402

LOCK = CB.LOCK
CONTACT = CB.CONTACT
STOP_LINE = 0.2                # m before the signal pole (ASSUMED stop line)


def cap_timeout(L):
    return int(os.environ.get("FINALE_TIMEOUT_S") or L.length() / 0.2 + 300 + (400 if L.payloads else 0))


def mission_env(L, paths, d, noise, seed, data):
    env = dict(os.environ, IGVC_TEST_DOMAIN=os.environ.get('IGVC_TEST_DOMAIN', '78'), IGVC_GZ_PARTITION=os.environ.get('IGVC_GZ_PARTITION', 'finale'),
               IGVC_DOWN_CAMERA='0', IGVC_SIM_WEATHER=L.weather, IGVC_SIM_NOISE=noise, IGVC_SIM_NOISE_SEED=str(seed or 1),
               COMP_WORLD=paths['world'], COMP_ROUTE=paths['route'], COMP_MAP=paths['map'], COMP_LANDMARKS=paths['landmarks'], COMP_SETUP='l',
               COMP_ZONE_DETECT='false', COMP_CASE=os.path.basename(d), COMP_TIMEOUT_S=str(cap_timeout(L)), COMP_STALL_S='120', COMP_CAMERA_PARAMS='',
               S9_LOGS=os.path.join(d, 'logs'), ROBUST_RESULTS=d)
    if L.narrow:
        env['COMP_NARROW_ZONES'] = '[' + ','.join(f'{v:.3f}' for z in L.narrow for v in z) + ']'
    if L.alternates:
        env['COMP_TSM_PARAMS'] = f'route_block_map_file:={paths["map"]} route_block_corridor_half_m:=1.0'
    if L.signal:
        env['COMP_SIGNAL'] = f'{L.signal[0]:.3f},{L.signal[1]:.3f}'
    if L.light == 'clouds':
        env['COMP_CLOUDS'] = '8'
    moving = [m['name'] for m in L.movers] + [p['name'] for p in L.payloads]
    if moving:
        env['COMP_GT_MODELS'] = ','.join(moving)
    if L.movers:
        env.update(IGVC_MOVER_DRIVER='1', IGVC_MOVERS_ENABLED='true')
    if L.case == 'F5':
        env['IGVC_ARM'] = '1'
    if data:
        env['COMP_DATA'] = data
    x0, y0, x1, y1 = L.boundary()
    env['COMP_OVERVIEW'] = f'{(x0 + x1) / 2:.2f},{(y0 + y1) / 2:.2f},{max(x1 - x0, 1.6 * (y1 - y0)) * 0.75:.1f}'
    return env


def scene_truth(L):
    moving = [dict(name=m['name'], cls='pedestrian' if m['name'].startswith('pedestrian') else 'dynamic_obstacle', r=m['r'],
                   h=m['h']) for m in L.movers]
    moving += [dict(name=p['name'], cls='payload', r=0.035, h=0.11) for p in L.payloads]
    return dict(targets=L.targets, solids=[list(s) for s in L.solids3d], moving=moving,
                statics=[list(o) for o in L.statics], payloads=L.payloads, boundary=L.boundary())


def git_commit():
    try:
        return subprocess.run(['git', '-C', ROOT, 'describe', '--always', '--dirty'], capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception:
        return ''


# ---------------------------------------------------------------------------------------------------------------- judge
def box_gap(x, y, yaw, o):
    """Footprint gap to one solid ('box', ...) or ('circle', ...); negative = overlap."""
    if o[0] == 'circle':
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = c * (o[2] - x) + s * (o[3] - y), -s * (o[2] - x) + c * (o[3] - y)
        dx, dy = abs(lx) - CB.HL, abs(ly) - CB.HW
        return math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0) - o[4]
    _, _, cx, cy, hx, hy, byaw = o
    c, s = math.cos(byaw), math.sin(byaw)
    p = CB.foot_samples(x, y, yaw)
    lx, ly = c * (p[:, 0] - cx) + s * (p[:, 1] - cy), -s * (p[:, 0] - cx) + c * (p[:, 1] - cy)
    return float(CB.rect_sdf(lx, ly, (-hx, -hy, hx, hy)).min())


def rows_of(L, d, res, tr, events, objects):
    """Judge rows (name, value, limit, PASS|FAIL|INFO) from the ground-truth trace."""
    rows = []

    def add(name, val, lim, ok):
        rows.append((name, val, lim, 'INFO' if ok is None else 'PASS' if ok else 'FAIL'))
    idx = [i for i in range(len(tr['t'])) if math.isfinite(tr['x'][i])]
    add('mission completed', f'{res.get("completed")} t={res.get("duration_sim_s", 0):.0f} s final={res.get("final_state")} stalled={res.get("stalled")}',
        'COMPLETED', bool(res.get('completed')))
    if not idx:
        add('trace', 'no ground-truth samples', 'samples', False)
        return rows
    pose = lambda i: (tr['x'][i], tr['y'][i], tr['yaw'][i])
    log = [(float(e['t']), e['source'], e['text']) for e in events]
    # contacts
    worst, what = 9.9, None
    solids = [o for o in L.statics if not o[1].startswith('perimeter')]
    reach = math.hypot(CB.HL, CB.HW) + 0.3
    for i in idx[::2]:
        x, y, yaw = pose(i)
        for o in solids:
            if math.hypot(x - o[2], y - o[3]) > reach + (o[4] if o[0] == 'circle' else math.hypot(o[4], o[5])):
                continue
            g = box_gap(x, y, yaw, o)
            if g < worst:
                worst, what = g, (o[1], round(float(tr['t'][i]), 1), round(float(x), 2), round(float(y), 2))
    add('solid contact', f'min footprint gap {worst:.3f} m ({what})', f'>= {CONTACT} m', worst >= CONTACT)
    if L.movers:
        mw, mat = 9.9, None
        radius = {m['name']: m['r'] for m in L.movers}
        for t, name, ox, oy, _ in objects:
            if name not in radius:
                continue
            i = CB.at(tr, t)
            if math.hypot(tr['x'][i] - ox, tr['y'][i] - oy) < reach + radius[name]:
                g = box_gap(*pose(i), ('circle', name, ox, oy, radius[name]))
                if g < mw:
                    mw, mat = g, (name, round(t, 1))
        add('mover clearance', f'min gap {mw:.3f} m ({mat})', f'>= {CONTACT} m', mw >= CONTACT)
    x0, y0, x1, y1 = L.boundary()
    mm = min(min(c[:, 0].min() - x0, x1 - c[:, 0].max(), c[:, 1].min() - y0, y1 - c[:, 1].max()) for c in (CB.corners(*pose(i)) for i in idx))
    add('hard boundary', f'min margin {mm:.2f} m', '>= 0 m', mm >= 0.0)
    for z in L.ramps:
        rx0, ry0, rx1, ry1 = z['rect']
        off, m_, seen = 0, 9.9, 0
        for i in idx:
            x, y, yaw = pose(i)
            if rx0 <= x <= rx1 and ry0 <= y <= ry1:
                c = CB.corners(x, y, yaw)
                seen += 1
                m = min(c[:, 1].min() - ry0, ry1 - c[:, 1].max()) if z['along'] == 'x' else min(c[:, 0].min() - rx0, rx1 - c[:, 0].max())
                m_ = min(m_, m)
                off += m < 0
        name = f'{z["kind"]} sides' + (f' ({z["angle"]:.0f} deg)' if 'angle' in z else '')
        add(name, f'{seen} samples on it, min side margin {m_:.3f} m, {off} with a corner off', 'driven over, corners stay on', seen > 0 and off == 0)
    speed = {}
    for k in range(1, len(idx)):
        i, j = idx[k - 1], idx[k]
        dt = tr['t'][j] - tr['t'][i]
        speed[j] = math.hypot(tr['x'][j] - tr['x'][i], tr['y'][j] - tr['y'][i]) / dt if dt > 0 else 0.0
    if L.signal:
        sx, sy = L.signal
        phases = [(t, txt.replace('cycle start: ', '')) for t, s, txt in log if s == 'signal']
        state = lambda t: next((c for tt, c in reversed(phases) if tt <= t), 'red')
        crossed = []
        for k in range(1, len(idx)):
            i, j = idx[k - 1], idx[k]
            fi, fj = tr['x'][i] + CB.HL, tr['x'][j] + CB.HL
            if fi < sx - STOP_LINE <= fj and abs(tr['y'][j] - sy) < 2.0:
                crossed.append((round(float(tr['t'][j]), 1), state(tr['t'][j])))
        add('traffic light', f'stop line crossed at {crossed}; phases {phases[:4]}', 'crossed, never on red', bool(crossed) and all(c != 'red' for _, c in crossed))
    for n, (sx, sy, h) in enumerate(L.stops):
        halt = 0.0
        for k in range(1, len(idx)):
            i, j = idx[k - 1], idx[k]
            x, y, _ = pose(j)
            ahead = (sx - x) * math.cos(h) + (sy - y) * math.sin(h) - CB.HL
            if speed[j] < 0.03 and -0.1 <= ahead <= 2.5 and math.hypot(sx - x, sy - y) < 3.5:
                halt += tr['t'][j] - tr['t'][i]
        add(f'STOP sign {n + 1}', f'stood {halt:.1f} s with the nose -0.1..2.5 m before the pole', '>= 1.5 s', halt >= 1.5)
    if L.decision:
        dec = [txt for _, s, txt in log if s == 'task_state_machine_node' and ('Decision zone:' in txt or 'Decision Zone Tag' in txt)]
        side, src = L.decision['side'], L.decision['source']
        if src == 'fallback':
            ok = any('fallback' in x for x in dec)
        else:
            ok = any(re.search(rf'Decision zone: {side} from {src}', x) for x in dec)
        goal = L.decision['goal'][side]
        near = min(math.hypot(tr['x'][i] - goal[0], tr['y'][i] - goal[1]) for i in idx)
        add('decision zone', f'{[x[-90:] for x in dec[:2]]}; closest to the far side of the {side} branch {near:.2f} m', f'{side} from {src}, branch driven (< 0.8 m)', ok and near < 0.8)
    if L.alternates:
        alt = L.alternates[0]['goal']
        near = min(math.hypot(tr['x'][i] - alt[0], tr['y'][i] - alt[1]) for i in idx)
        add('alternate route', f'closest to the far side of the bypass {near:.2f} m', '< 0.8 m', near < 0.8)
    last = idx[-1]
    if L.parking and not L.finish:
        pk = L.parking
        sx, sy, psi = pk['slot'][0], pk['slot'][1], pk['yaw']
        c, s = math.cos(psi), math.sin(psi)
        cs = CB.corners(*pose(last))
        lx, ly = c * (cs[:, 0] - sx) + s * (cs[:, 1] - sy), -s * (cs[:, 0] - sx) + c * (cs[:, 1] - sy)
        inside = bool(abs(lx).max() <= pk['size'][0] / 2 and abs(ly).max() <= pk['size'][1] / 2)
        add('parking', f'final {math.hypot(tr["x"][last] - sx, tr["y"][last] - sy):.3f} m from the bay centre, inside {inside}', 'footprint fully inside the bay', inside and bool(res.get('completed')))
    elif L.parking:
        sx, sy = L.parking['slot']
        near = min(math.hypot(tr['x'][i] - sx, tr['y'][i] - sy) for i in idx)
        add('parking (passed through)', f'closest to the bay centre {near:.3f} m', '< 0.15 m', near < 0.15)
    if L.finish:
        fx0, fy0, fx1, fy1 = L.finish['rect']
        c = CB.corners(*pose(last))
        inside = bool(c[:, 0].min() >= fx0 and c[:, 0].max() <= fx1 and c[:, 1].min() >= fy0 and c[:, 1].max() <= fy1)
        add('finish zone', f'final pose ({tr["x"][last]:.2f}, {tr["y"][last]:.2f}), inside {inside}', 'footprint fully inside', inside)
    if L.payloads:
        secured = [txt[-80:] for _, s, txt in log if s == 'task_state_machine_node' and re.search(r'Payload.*secured', txt)]
        status = []
        for p in L.payloads:
            samples = [(t, ox, oy, z) for t, n, ox, oy, z in objects if n == p['name']]
            on = []
            for t, ox, oy, z in samples:
                i = CB.at(tr, t)
                dx, dy = ox - tr['x'][i], oy - tr['y'][i]
                lx, ly = math.cos(tr['yaw'][i]) * dx + math.sin(tr['yaw'][i]) * dy, -math.sin(tr['yaw'][i]) * dx + math.cos(tr['yaw'][i]) * dy
                on.append((t, abs(lx) <= CB.HL and abs(ly) <= CB.HW and z > 0.25))
            moved = [t for t, ox, oy, z in samples if math.hypot(ox - p['x'], oy - p['y']) > 0.25]
            aboard = bool(on) and on[-1][1]
            status.append((p['name'], 'on rover at the end' if aboard else 'left behind or dropped', bool(moved)))
        add('payload', f'{status}; {secured[:3]}', 'every object on the rover to the end', all(s[1].startswith('on') for s in status) if L.case == 'F5' else None)
    roll = max(abs(math.degrees(tr['roll'][i])) for i in idx)
    add('tilt', f'max |roll| {roll:.1f} deg, max |pitch| {max(abs(math.degrees(tr["pitch"][i])) for i in idx):.1f} deg', 'roll < 25', roll < 25)
    return rows


def judge(d):
    meta = json.load(open(os.path.join(d, 'case.json')))
    L = FM.build(meta['case'], meta['seed'], meta['light_arg'], meta['layout_arg'], meta['weather_arg'])
    res = json.load(open(os.path.join(d, 'comp_mission.json')))[0]
    tr = CB.load_trace(os.path.join(d, 'trace.csv'))
    events = CB.load_events(os.path.join(d, 'events.csv'))
    objects = []
    if os.path.exists(os.path.join(d, 'objects.csv')):
        objects = [(float(r['t']), r.get('name') or r.get('model'), float(r['x']), float(r['y']), float(r['z'])) for r in csv.DictReader(open(os.path.join(d, 'objects.csv')))]
    return rows_of(L, d, res, tr, events, objects)


def report(d):
    try:
        rows = judge(d)
    except Exception as ex:
        rows = [('run', f'no result ({ex!r}); see {d}', 'result files', 'FAIL')]
    failed = [r[0] for r in rows if r[3] == 'FAIL']
    name = os.path.basename(d)
    if failed and name.startswith('finale_F1S'):
        rows.append(('classification', 'steep ramp: physical limit of this rover (see the angle above), not hidden', 'INFO', 'INFO'))
    lines = [f'{name}: {"FAIL" if failed else "PASS"}'] + [f'  {r[3]:4s} {r[0]:24s} {r[1]}   [limit {r[2]}]' for r in rows]
    open(os.path.join(d, 'judge.txt'), 'w').write('\n'.join(lines) + '\n')
    return dict(verdict='FAIL' if failed else 'PASS', failed=failed, rows=rows), lines


# ---------------------------------------------------------------------------------------------------------------- run
def run_name(case, seed, a, lighting):
    """Every override is in the name: one run never deletes another."""
    extra = ''.join(f'_{v.replace("+", "_")}' for v in (a['layout'], lighting, a['weather']) if v)
    return f'{FM.stem(case, seed)}_{a["noise"]}{extra}'


def variants_of(case, seed, a):
    """The lighting overrides of one case: the camera tasks also run dim in the base set (no --lighting given)."""
    if a['lighting']:
        return [a['lighting']]
    return [None, 'dim'] if not seed and case in FM.DIM_CASES else [None]


def run_case(case, seed, a, lighting=None):
    name = run_name(case, seed, a, lighting)
    d = os.path.join(a['out'], name)
    shutil.rmtree(d, ignore_errors=True)
    for sub in ('logs', 'worlds'):
        os.makedirs(os.path.join(d, sub))
    os.symlink(FM.TEXTURES, os.path.join(d, 'textures'))          # the worlds name their textures ../textures/
    L, paths = FM.write(case, seed, lighting, os.path.join(d, 'worlds'), a['layout'], a['weather'])
    meta = dict(case=case, seed=seed, noise=a['noise'], light=L.light, weather=L.weather, layout=L.family, light_arg=lighting,
                weather_arg=a['weather'], layout_arg=a['layout'], git_commit=git_commit(), world=os.path.basename(paths['world']),
                extremities=L.extremities, impossible=L.impossible, date=time.strftime('%Y-%m-%dT%H:%M:%S'))
    json.dump(meta, open(os.path.join(d, 'case.json'), 'w'), indent=1)
    data = os.path.join(a['data'], name) if a['data'] else None
    if data:
        shutil.rmtree(data, ignore_errors=True)
        os.makedirs(data)
        json.dump(scene_truth(L), open(os.path.join(data, 'targets.json'), 'w'))
        shutil.copy(paths['world'], data)
    env = mission_env(L, paths, d, a['noise'], seed, data)
    if a['gui']:
        env.update(IGVC_SIM_GUI='1', IGVC_SIM_GUI_CONFIG=CB.GUI_CONFIG)
    limit = cap_timeout(L) * 6 + 300
    watcher = run = None
    os.makedirs(os.path.dirname(LOCK), exist_ok=True)
    with open(LOCK, 'a') as lk:
        print(f'{name}: waiting for the Gazebo lock', flush=True)
        fcntl.flock(lk, fcntl.LOCK_EX)
        try:
            run = subprocess.Popen(['timeout', str(limit), sys.executable, os.path.join(HERE, 'comp_mission.py')], env=env,
                                   stdout=open(os.path.join(d, 'out.txt'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            if a['gui']:
                watcher = subprocess.Popen([sys.executable, os.path.join(HERE, 'comp_shots.py'), os.path.join(d, 'shots'), str(a['period'])], env=env,
                                           stdout=open(os.path.join(d, 'shots.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            print(f'{name}: running (comp_mission pgid {run.pid}' + (f', screenshots pgid {watcher.pid}' if watcher else '') + f'), sim limit {cap_timeout(L)} s', flush=True)
            try:
                run.wait(timeout=limit + 100)
            except subprocess.TimeoutExpired:
                CB.stop_group(run)
        finally:
            CB.stop_group(watcher)
            CB.stop_group(run)
            fcntl.flock(lk, fcntl.LOCK_UN)
    summary, lines = report(d)
    if data:
        for f in ('trace.csv', 'events.csv', 'objects.csv', 'judge.txt'):
            if os.path.exists(os.path.join(d, f)):
                shutil.copy(os.path.join(d, f), os.path.join(data, 'ground_truth.csv' if f == 'trace.csv' else f))
        try:
            n = FL.label_dataset(data)
            lines.append(f'  dataset {data}: {n} labels')
        except Exception as ex:
            lines.append(f'  dataset {data}: labelling failed ({ex!r})')
        json.dump(dict(meta, verdicts=summary), open(os.path.join(data, 'manifest.json'), 'w'), indent=1)
    print('\n'.join(lines), flush=True)
    return dict(meta, verdict=summary['verdict'], failed=summary['failed'], run_dir=d, data_dir=data)


def parse(argv):
    a = list(argv)
    opts = {}
    for flag, default in (('--seed', '0'), ('--variants', '1'), ('--noise', 'nominal'), ('--layout', None), ('--lighting', None), ('--weather', None),
                          ('--out', '/tmp/claude-1000/finale_bench'), ('--data', os.path.expanduser('~/igvc-finale-data/' + time.strftime('%Y%m%d_%H%M%S'))),
                          ('--period', '30'), ('--judge', None)):
        if flag in a:
            i = a.index(flag)
            default = a[i + 1]
            del a[i:i + 2]
        opts[flag[2:]] = default
    opts['gui'] = '--headless' not in a
    if '--no-data' in a:
        opts['data'] = None
    opts['cases'] = [x for x in a if not x.startswith('--')]
    return opts


def main():
    a = parse(sys.argv[1:])
    if a['judge']:
        summary, lines = report(os.path.abspath(a['judge']))
        print('\n'.join(lines))
        sys.exit(0 if summary['verdict'] == 'PASS' else 1)
    if not a['cases']:
        sys.exit(__doc__)
    assert a['noise'] in ('low', 'nominal', 'high'), '--noise low|nominal|high'
    cases = FM.cases(None if 'all' in a['cases'] else a['cases'])
    seed, variants = int(a['seed']), int(a['variants'])
    seeds = [0] if not seed and variants == 1 else list(range(seed or 1, (seed or 1) + variants))
    for k in ('out', 'data'):
        if a[k]:
            a[k] = os.path.abspath(a[k])
            assert not (k == 'data' and a[k].startswith(ROOT + os.sep)), 'datasets stay outside the repository'
            os.makedirs(a[k], exist_ok=True)
    a['period'] = float(a['period'])
    results = []
    for s in seeds:
        for c, light in [(c, v) for c in cases for v in variants_of(c, s, a)]:
            results.append(run_case(c, s, a, light))
            json.dump(results, open(os.path.join(a['out'], 'summary.json'), 'w'), indent=1)
    for r in results:
        print(f'{r["case"]} seed {r["seed"]} noise {r["noise"]} {r["layout"]}/{r["light"]}/{r["weather"]}: {r["verdict"]} {r["failed"]}')
    sys.exit(0 if all(r['verdict'] == 'PASS' for r in results) else 1)


if __name__ == '__main__':
    main()
