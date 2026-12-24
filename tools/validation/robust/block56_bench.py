#!/usr/bin/env python3
"""Block 5 / 6 bench (2026-12-23): blocked-route switch + return to the finish zone on tools/sim/block56_world.py, real-rover settings
(comp_mission.py: no lane tape, soft map + hard boundary, flow speed source), Gazebo GUI + screenshots, ground-truth judge.

  source /opt/ros/jazzy/setup.bash; source install/setup.bash
  python3 tools/validation/robust/block56_bench.py barrier open [--out DIR] [--period S] [--headless]
  python3 tools/validation/robust/block56_bench.py --judge DIR

Own ROS domain / Gazebo partition (IGVC_TEST_DOMAIN default 77, IGVC_GZ_PARTITION default block56) so it runs beside other sessions; the
Gazebo lock /tmp/claude-1000/gz.lock is taken per run (CPU). Only processes started here are signalled (process groups).
Judge rows: completed; ALTERNATE logged (barrier case) / no ROUTE BLOCKED (open case); no contact (GT footprint vs walls / barrier >= 0.02 m);
final GT footprint inside the finish zone; GT stop error to the target (INFO, limit 0.30 m); estimate vs GT at the stop (INFO).
"""
import csv, fcntl, json, math, os, shutil, signal, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_planning'))
import block56_world as BW  # noqa: E402
from igvc_planning import finish_zone as FZ  # noqa: E402

LOCK = '/tmp/claude-1000/gz.lock'
GUI_CONFIG = os.path.join(ROOT, 'src', 'igvc_simulation', 'config', 'gui_record.config')
STOP_LIMIT_M = 0.30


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


def rect_dist(px, py, b):
    x0, y0, x1, y1 = b
    dx = max(x0 - px, 0.0, px - x1)
    dy = max(y0 - py, 0.0, py - y1)
    return math.hypot(dx, dy)


def foot_clear(x, y, yaw, rects):
    """Smallest distance of the GT footprint outline (sampled every 5 cm) to the wall / barrier boxes (0 = touching or inside)."""
    c = FZ.footprint_corners(x, y, yaw)
    best = 1e9
    for (ax, ay), (bx, by) in zip(c, c[1:] + c[:1]):
        n = max(2, int(math.hypot(bx - ax, by - ay) / 0.05))
        for k in range(n + 1):
            px, py = ax + (bx - ax) * k / n, ay + (by - ay) * k / n
            for b in rects:
                best = min(best, rect_dist(px, py, b))
    return best


def judge(d, case):
    rows = list(csv.DictReader(open(os.path.join(d, 'trace.csv'))))
    evs = list(csv.DictReader(open(os.path.join(d, 'events.csv')))) if os.path.exists(os.path.join(d, 'events.csv')) else []
    res = json.load(open(os.path.join(d, 'comp_mission.json')))[0]
    tsm = [e['text'] for e in evs if e['source'] == 'task_state_machine_node']
    zone = FZ.FinishZone(BW.FINISH and [(BW.FINISH[0], BW.FINISH[1]), (BW.FINISH[2], BW.FINISH[1]), (BW.FINISH[2], BW.FINISH[3]), (BW.FINISH[0], BW.FINISH[3])], BW.FINISH_TARGET)
    rects = [BW.ISLAND, BW.MEDIAN] + [(x - 0.05, y - 0.05, x + 0.05, y + 0.05) for x, y in BW.POLES] + ([BW.BARRIER] if case == 'barrier' else [])
    out = []
    add = lambda name, val, lim, ok: out.append((name, val, lim, 'PASS' if ok is True else ('FAIL' if ok is False else 'INFO')))
    add('completed', f'{res.get("final_state")} at {res.get("duration_sim_s", 0):.0f} s', 'COMPLETED', bool(res.get('completed')))
    blk = [t for t in tsm if 'ROUTE BLOCKED' in t]
    alt = [t for t in tsm if 'ALTERNATE' in t]
    if case == 'barrier':
        add('route blocked', (blk[0][-160:] if blk else 'not logged'), 'logged', bool(blk))
        add('alternate taken', (alt[0][-160:] if alt else 'not logged'), 'logged', bool(alt))
    else:
        add('no false block', f'{len(blk)} ROUTE BLOCKED lines', '0', not blk)
    clear = min((foot_clear(float(r['gt_x']), float(r['gt_y']), float(r['gt_yaw']), rects) for r in rows[::3]), default=float('nan'))
    add('no contact', f'min GT footprint clearance {clear:.3f} m', '>= 0.02 m', clear >= 0.02)
    if rows:
        r = rows[-1]
        gx, gy, gyaw = float(r['gt_x']), float(r['gt_y']), float(r['gt_yaw'])
        fm = FZ.footprint_margin((gx, gy, gyaw), zone)
        err = math.hypot(gx - BW.FINISH_TARGET[0], gy - BW.FINISH_TARGET[1])
        add('footprint in zone (GT)', f'margin {fm:+.3f} m at GT ({gx:.3f}, {gy:.3f}, {math.degrees(gyaw):.0f} deg)', '>= 0', fm >= 0.0)
        add('stop error (GT)', f'{err:.3f} m to the target {BW.FINISH_TARGET}', f'<= {STOP_LIMIT_M} m', err <= STOP_LIMIT_M)
        try:
            add('pose est vs GT at stop', f'{float(r["pose_err"]):.3f} m (est {float(r["est_x"]):.3f}, {float(r["est_y"]):.3f})', 'INFO', None)
        except ValueError:
            pass
    fin = [t for t in tsm if 'FINISH' in t and 'STOPPED' in t]
    add('finish log', fin[-1][-200:] if fin else 'none', 'INFO', None)
    fixes = res.get('checkpoint_msgs', [])
    add('LiDAR landmark fixes', f'{len(fixes)} /checkpoint_correction', 'INFO', None)
    ok = all(o[3] != 'FAIL' for o in out)
    lines = [f'{case}: {"PASS" if ok else "FAIL"}'] + [f'  {o[3]:4s} {o[0]:24s} {o[1]}   [limit {o[2]}]' for o in out]
    open(os.path.join(d, 'judge.txt'), 'w').write('\n'.join(lines) + '\n')
    return ok, lines


def run_case(case, out, gui, period):
    d = os.path.join(out, case)
    shutil.rmtree(d, ignore_errors=True)
    os.makedirs(os.path.join(d, 'logs'), exist_ok=True)
    BW.write()
    world = os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds', f'block56_{case}.sdf')
    routes = os.path.join(ROOT, 'tools', 'real', 'routes')
    env = dict(os.environ, IGVC_TEST_DOMAIN=os.environ.get('IGVC_TEST_DOMAIN', '77'), IGVC_GZ_PARTITION=os.environ.get('IGVC_GZ_PARTITION', 'block56'),
               COMP_WORLD=world, COMP_ROUTE=os.path.join(routes, 'block56_route.yaml'), COMP_MAP=os.path.join(routes, 'block56_map.yaml'),
               COMP_LANDMARKS=os.path.join(routes, 'block56_landmarks.yaml'), COMP_SETUP=os.environ.get('COMP_SETUP', 'l'), COMP_ZONE_DETECT='false',
               COMP_TSM_PARAMS=f'route_block_map_file:={os.path.join(routes, "block56_map.yaml")} route_block_corridor_half_m:=1.0',
               COMP_CASE=case, COMP_TIMEOUT_S=os.environ.get('COMP_TIMEOUT_S', '420'), COMP_STALL_S='70', S9_LOGS=os.path.join(d, 'logs'), ROBUST_RESULTS=d)
    if gui:
        env.update(IGVC_SIM_GUI='1', IGVC_SIM_GUI_CONFIG=GUI_CONFIG)
    t0 = time.time()
    watcher = run = None
    os.makedirs(os.path.dirname(LOCK), exist_ok=True)
    with open(LOCK, 'a') as lk:
        print(f'{case}: waiting for the Gazebo lock', flush=True)
        fcntl.flock(lk, fcntl.LOCK_EX)
        try:
            run = subprocess.Popen(['timeout', '1500', sys.executable, os.path.join(HERE, 'comp_mission.py')], env=env, stdout=open(os.path.join(d, 'out.txt'), 'w'),
                                   stderr=subprocess.STDOUT, start_new_session=True)
            if gui:
                watcher = subprocess.Popen([sys.executable, os.path.join(HERE, 'block56_shots.py'), os.path.join(d, 'shots'), str(period)], env=env,
                                           stdout=open(os.path.join(d, 'shots.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            print(f'{case}: running (comp_mission pgid {run.pid}' + (f', screenshots pgid {watcher.pid}' if watcher else '') + ')', flush=True)
            try:
                run.wait(timeout=1600)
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
    out = os.path.abspath(opt('--out', '/tmp/claude-1000/block56'))
    if '--judge' in a:
        d = os.path.abspath(opt('--judge', ''))
        ok, lines = judge(d, os.path.basename(d))
        print('\n'.join(lines))
        sys.exit(0 if ok else 1)
    cases = [c for c in a if c in ('barrier', 'open')] or ['barrier', 'open']
    allok = True
    for c in cases:
        d, wall = run_case(c, out, '--headless' not in a, float(opt('--period', 30)))
        try:
            ok, lines = judge(d, c)
        except Exception as ex:
            ok, lines = False, [f'{c}: FAIL (no result: {ex!r})']
        allok &= ok
        print('\n'.join(lines) + f'\n  (wall {wall:.0f} s, {d})', flush=True)
    sys.exit(0 if allok else 1)


if __name__ == '__main__':
    main()
