#!/usr/bin/env python3
"""Arm carry on the competition map (owner 2026-12-23: "approach a static object EN ROUTE, grasp it, proceed further in the arena with
it until the end"). Pick ALL objects (2) at a station on leg 1, place each in its own deck payload-area slot, then drive the rest of the
competition route (NAV STOP, static-box detour, open right turn, RAMP, UNEVEN patch, open left turn, upper leg, STOP sign, PARK finish)
with the objects on the deck.

World: src/igvc_simulation/worlds/competition_2026.sdf + two pedestals with objects (written by this script, COMP_WORLD_EXTRA).
Route: tools/real/routes/competition_2026_route.yaml with "Leg 1 straight" replaced by the station and a pass waypoint (COMP_ROUTE).
Real-rover setup: comp_mission.py settings (no lane, soft map + hard boundary), arm ON (IGVC_ARM=1), NO bottom camera
(IGVC_DOWN_CAMERA=0), COMP_SETUP none (the zone-edge fixes need the bottom camera). Gazebo GUI + screenshots (comp_shots.py).
Verdict: comp_bench.judge (route completed, no contact with box / ramp sides / STOP pole) + pedestal clearance + both objects on the
deck at the finish (ground truth, objects.csv) + the state machine log (secured count).

  python3 comp_arm_carry.py OUT [--period 30]      (runs under the shared Gazebo lock /tmp/claude-1000/gz.lock)
  python3 comp_arm_carry.py --judge OUT
"""
import csv, fcntl, json, math, os, re, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import yaml

ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
ROUTE = os.path.join(ROOT, 'tools', 'real', 'routes', 'competition_2026_route.yaml')
PED_H = 0.33
# route frame (= world frame). Station on leg 1: the rover faces +x, the objects stand 1.0 m ahead (S4b '2 objects' layout).
STATION = (1.5, 0.0)          # straight ahead of the START pose: a turn just before the lock skewed the camera track (comp1, see report)
OBJECTS = [dict(name='payload_object', kind='cyl', x=2.5, y=0.0, r=0.035, h=0.12, rgb='0.9 0.1 0.1 1'),
           dict(name='payload_object_2', kind='box', x=2.5, y=0.30, size=(0.06, 0.06, 0.10), rgb='0.9 0.1 0.1 1')]
PASS_WP = (2.5, -0.65)         # beside the pedestals (gap ~0.23 m to the footprint), then on to the NAV STOP
LOCK = '/tmp/claude-1000/gz.lock'


def world_snippet():
    out = ''
    for k, o in enumerate(OBJECTS, start=1):
        g = (f'<box><size>{o["size"][0]} {o["size"][1]} {o["size"][2]}</size></box>' if o['kind'] == 'box'
             else f'<cylinder><radius>{o["r"]}</radius><length>{o["h"]}</length></cylinder>')
        oh = o['size'][2] if o['kind'] == 'box' else o['h']
        ped = f'<cylinder><radius>0.05</radius><length>{PED_H}</length></cylinder>'
        out += (f'    <model name="payload_pedestal_{k}"><static>true</static><pose>{o["x"]} {o["y"]} {PED_H / 2} 0 0 0</pose><link name="link">'
                f'<collision name="c"><geometry>{ped}</geometry></collision><visual name="v"><geometry>{ped}</geometry>'
                f'<material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material></visual></link></model>\n'
                f'    <model name="{o["name"]}"><pose>{o["x"]} {o["y"]} {PED_H + oh / 2} 0 0 0</pose><link name="link">'
                '<inertial><mass>0.15</mass><inertia><ixx>0.0002</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0002</iyy><iyz>0</iyz><izz>0.0002</izz></inertia></inertial>'
                f'<collision name="c"><geometry>{g}</geometry></collision><visual name="v"><geometry>{g}</geometry>'
                f'<material><ambient>{o["rgb"]}</ambient><diffuse>{o["rgb"]}</diffuse></material></visual></link></model>\n')
    return out


def route():
    r = yaml.safe_load(open(ROUTE))
    wps = [w for w in r['waypoints'] if w[2] != 'Leg 1 straight']
    r['waypoints'] = [[STATION[0], STATION[1], 'CP: Payload Station yaw=0'], [PASS_WP[0], PASS_WP[1], 'Leg 1 pass the pedestals']] + wps
    return r


def run(out, period):
    os.makedirs(os.path.join(out, 'logs'), exist_ok=True)
    snip, rt = os.path.join(out, 'payload_station.sdf'), os.path.join(out, 'route_arm_carry.yaml')
    open(snip, 'w').write(world_snippet())
    yaml.safe_dump(route(), open(rt, 'w'), default_flow_style=None, sort_keys=False)
    env = dict(os.environ, COMP_WORLD_EXTRA=snip, COMP_ROUTE=rt, COMP_GT_MODELS=','.join(o['name'] for o in OBJECTS), COMP_SETUP='none',
               COMP_CASE='arm_carry', COMP_SPAWN='0,0,0', COMP_START='0,0,0', S9_LOGS=os.path.join(out, 'logs'), ROBUST_RESULTS=out,
               IGVC_ARM='1', IGVC_DOWN_CAMERA='0', IGVC_SIM_GUI='1', COMP_TIMEOUT_S=os.environ.get('COMP_TIMEOUT_S', '900'),
               IGVC_SIM_GUI_CONFIG=os.path.join(ROOT, 'src', 'igvc_simulation', 'config', 'gui_record.config'))
    os.makedirs(os.path.dirname(LOCK), exist_ok=True)
    with open(LOCK, 'a') as lk:
        print('waiting for the Gazebo lock', flush=True)
        fcntl.flock(lk, fcntl.LOCK_EX)
        shots = mission = None
        try:
            shots = subprocess.Popen([sys.executable, os.path.join(HERE, 'comp_shots.py'), os.path.join(out, 'shots'), str(period)], env=env,
                                     stdout=open(os.path.join(out, 'shots.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            mission = subprocess.Popen(['timeout', '3000', sys.executable, os.path.join(HERE, 'comp_mission.py')], env=env,
                                       stdout=open(os.path.join(out, 'out.txt'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            print(f'running: comp_mission pgid {mission.pid}, screenshots pgid {shots.pid}', flush=True)
            mission.wait()
        finally:
            for p in (shots, mission):
                if p is not None and p.poll() is None:
                    os.killpg(p.pid, 2)
                    try:
                        p.wait(timeout=20)
                    except subprocess.TimeoutExpired:
                        os.killpg(p.pid, 9)
            fcntl.flock(lk, fcntl.LOCK_UN)


def judge(out):
    import comp_bench as B
    from grasp_checks import payload_in_arm_frame
    from s9_mission import DECK_HX, DECK_HY, DECK_Z_LO, DECK_Z_HI
    from igvc_planning.grasp_plan import ARM_BASE_X
    ok_b, lines = B.report(out)
    rows = []
    def add(name, val, lim, ok):
        rows.append(f'[{"PASS" if ok else "FAIL"}] {name}: {val} (limit {lim})')
    tr = B.load_trace(os.path.join(out, 'trace.csv'))
    gap = 9.9
    for x, y, yaw in zip(tr['x'], tr['y'], tr['yaw']):
        if math.isfinite(x) and math.hypot(x - 2.5, y - 0.15) < 2.0:
            for o in OBJECTS:
                gap = min(gap, B.clearance_to_rect(x, y, yaw, (o['x'] - 0.05, o['y'] - 0.05, o['x'] + 0.05, o['y'] + 0.05)))
    add('pedestals', f'min footprint gap {gap:.3f} m', f'>= {B.CONTACT} m', gap >= B.CONTACT)
    last = {}
    with open(os.path.join(out, 'objects.csv')) as f:
        for r in csv.DictReader(f):
            last[r.get('model') or r.get('name')] = r
    on_deck = 0
    for o in OBJECTS:
        r = last.get(o['name'])
        if r is None:
            add(o['name'], 'no ground truth', 'on the deck at the finish', False)
            continue
        xa, ya, za = payload_in_arm_frame((float(r['x']), float(r['y']), float(r['z'])), (float(r['rover_x']), float(r['rover_y']), float(r['rover_yaw'])),
                                          float(r['rover_z']))
        on = abs(xa + ARM_BASE_X) <= DECK_HX and abs(ya) <= DECK_HY and DECK_Z_LO <= za <= DECK_Z_HI
        on_deck += on
        add(o['name'], f'arm frame ({xa:.3f}, {ya:.3f}, {za:.3f}) at t={float(r["t"]):.0f} s', 'on the deck at the finish', on)
    txt = open(os.path.join(out, 'logs', 'task_state_machine_node.log'), errors='replace').read()
    picks = re.findall(r'Payload object (\d+): odom \(([-\d.]+), ([-\d.]+)\) (secured|NOT secured.*)', txt)
    add('picks (state machine log)', '; '.join(f'#{a} ({b}, {c}) {d[:60]}' for a, b, c, d in picks) or 'none', '2 secured',
        sum(1 for p in picks if p[3] == 'secured') == len(OBJECTS))
    ok = ok_b and all(r.startswith('[PASS]') for r in rows)
    lines = lines + rows + [f'ARM CARRY: {"PASS" if ok else "FAIL"} ({on_deck}/{len(OBJECTS)} objects on the deck at the finish)']
    open(os.path.join(out, 'verdict.txt'), 'w').write('\n'.join(lines) + '\n')
    return ok, lines


if __name__ == '__main__':
    a = sys.argv[1:]
    if '--judge' in a:
        ok, lines = judge(os.path.abspath(a[a.index('--judge') + 1]))
        print('\n'.join(lines)); sys.exit(0 if ok else 1)
    out = os.path.abspath(a[0])
    run(out, float(a[a.index('--period') + 1]) if '--period' in a else 30.0)
    ok, lines = judge(out)
    print('\n'.join(lines)); sys.exit(0 if ok else 1)
