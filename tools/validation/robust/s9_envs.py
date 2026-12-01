#!/usr/bin/env python3
"""S9 environment set: the full mission (s9_mission.py) in 30 arena variants, one layer changed per group, so every competition layer is
used inside the whole run (COMPETITION_COVERAGE section 5.C.2).

Each variant is a copy of igvc_arena.sdf with model poses / textures / mover parameters changed (written next to the arena as
_variant_s9_<id>.sdf, textures as _tmp_s9_<id>.png; both git-ignored), then s9_mission.py runs on it in its own process.

Groups: base (unchanged arena), qr (decision-zone tag), obst (static obstacles), payload (pedestal position), traffic (lamp phase on
arrival, speed-limit sign), dyn (patrol mover), mixed (two layers, never two time-costly factors in one env).
NOT varied: the start pose (the launch spawns the rover at 0,0 and the estimator starts there).

Usage: s9_envs.py [--gui] [--build-only] [--out DIR] [ids...]     (ids: e00 e05 ...; none = all 30)
Env: IGVC_SIM_GUI=1 is set by --gui (Gazebo window). Results: <out>/<id>/out.txt, <out>/summary.txt, <out>/manifest.txt.
"""
import os, re, subprocess, sys, time
import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
WORLDS = os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds')
ARENA = os.path.join(WORLDS, 'igvc_arena.sdf')
TEX = os.path.join(ROOT, 'src', 'igvc_simulation', 'textures')

# Arena defaults (igvc_arena.sdf): cone_1 (3.2,-0.35), cone_2 (14.2,3.55), barrel_1 (12.0,1.2), crate_1 (15.0,-1.0),
# payload (35.0,0.0), speed sign 20, mover patrol x 16.5 y 2.0 <-> -1.4 force 25, QR 'BRANCH_LEFT', lamp red 10 / green 20 / amber 3.
OBST_ALL = {'cone_1': (2.8, -0.2), 'barrel_1': (12.4, 1.6), 'crate_1': (14.6, -1.2), 'cone_2': (13.8, 3.4)}
ENVS = [
    # id, group, description, settings
    ('e00', 'base', 'unchanged arena (QR LEFT)', {}),
    ('e01', 'qr', 'QR RIGHT', dict(qr='BRANCH_RIGHT')),
    ('e02', 'qr', 'QR blank (no tag: default RIGHT after 20 s)', dict(qr='')),
    ('e03', 'qr', 'QR RIGHT, lamp offset 15 s', dict(qr='BRANCH_RIGHT', lamp=15.0)),
    ('e04', 'qr', 'QR LEFT, lamp offset 15 s', dict(lamp=15.0)),
    ('e05', 'qr', 'QR RIGHT, speed sign 50', dict(qr='BRANCH_RIGHT', speed=50)),
    ('e06', 'qr', 'QR LEFT, speed sign 30', dict(speed=30)),
    ('e07', 'obst', 'cone_1 on the lane centre (3.2, 0.0)', dict(moves={'cone_1': (3.2, 0.0)})),
    ('e08', 'obst', 'cone_1 at (4.0, +0.35)', dict(moves={'cone_1': (4.0, 0.35)})),
    ('e09', 'obst', 'barrel_1 near the return leg (11.5, 0.6)', dict(moves={'barrel_1': (11.5, 0.6)})),
    ('e10', 'obst', 'crate_1 near the return leg (15.0, -0.5)', dict(moves={'crate_1': (15.0, -0.5)})),
    ('e11', 'obst', 'cone_2 on the two-tape leg (14.6, 3.2)', dict(moves={'cone_2': (14.6, 3.2)})),
    ('e12', 'obst', 'all four static obstacles shifted', dict(moves=OBST_ALL)),
    ('e13', 'payload', 'payload at (35.0, +0.3)', dict(payload=(35.0, 0.3))),
    ('e14', 'payload', 'payload at (35.0, -0.3)', dict(payload=(35.0, -0.3))),
    ('e15', 'payload', 'payload at (35.3, +0.2)', dict(payload=(35.3, 0.2))),
    ('e16', 'payload', 'payload at (35.5, -0.2)', dict(payload=(35.5, -0.2))),
    ('e17', 'payload', 'payload at (35.4, 0.0)', dict(payload=(35.4, 0.0))),
    ('e18', 'traffic', 'lamp offset 5 s', dict(lamp=5.0)),
    ('e19', 'traffic', 'lamp offset 10 s', dict(lamp=10.0)),
    ('e20', 'traffic', 'lamp offset 20 s', dict(lamp=20.0)),
    ('e21', 'traffic', 'lamp offset 27 s', dict(lamp=27.0)),
    ('e22', 'traffic', 'speed sign 50, lamp offset 25 s', dict(speed=50, lamp=25.0)),
    ('e23', 'dyn', 'mover force 15 (slower)', dict(dyn_force=15.0)),
    ('e24', 'dyn', 'mover force 40 (faster)', dict(dyn_force=40.0)),
    ('e25', 'dyn', 'mover patrol at x 17.0', dict(dyn_x=17.0)),
    ('e26', 'dyn', 'mover patrol at x 16.0, force 40', dict(dyn_x=16.0, dyn_force=40.0)),
    ('e27', 'mixed', 'QR RIGHT + all obstacles shifted + payload (35.3, 0.2)', dict(qr='BRANCH_RIGHT', moves=OBST_ALL, payload=(35.3, 0.2))),
    ('e28', 'mixed', 'cone_1 on centre + lamp offset 20 s', dict(moves={'cone_1': (3.2, 0.0)}, lamp=20.0)),
    ('e29', 'mixed', 'QR RIGHT + barrel near return leg + mover force 40', dict(qr='BRANCH_RIGHT', moves={'barrel_1': (11.5, 0.6)}, dyn_force=40.0)),
]


def _make_qr_png(text, path):
    """A QR texture (same recipe as s2c_decision_zone); '' = a blank board."""
    if not text:
        cv2.imwrite(path, np.full((512, 512, 3), 245, dtype=np.uint8)); return
    raw = cv2.QRCodeEncoder_create().encode(text)
    raw = cv2.copyMakeBorder(raw, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(path, cv2.cvtColor(cv2.resize(raw, (512, 512), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR))


def _move(s, model, x, y):
    """Set x, y of the first <pose> inside <model name=model> (z and angles kept)."""
    i = s.index(f'<model name="{model}">')
    a = s.index('<pose>', i) + len('<pose>'); b = s.index('</pose>', a)
    v = s[a:b].split()
    v[0], v[1] = f'{x:.3f}', f'{y:.3f}'
    return s[:a] + ' '.join(v) + s[b:]


def build(env_id, cfg):
    s = open(ARENA).read()
    if 'qr' in cfg:
        tex = f'_tmp_s9_{env_id}.png'
        _make_qr_png(cfg['qr'], os.path.join(TEX, tex))
        assert '../textures/qr_branch_left.png' in s
        s = s.replace('../textures/qr_branch_left.png', f'../textures/{tex}', 1)
    if 'speed' in cfg:
        assert '../textures/sign_speed_20.png' in s
        s = s.replace('../textures/sign_speed_20.png', f'../textures/sign_speed_{cfg["speed"]}.png', 1)
    for m, (x, y) in cfg.get('moves', {}).items():
        s = _move(s, m, x, y)
    if 'payload' in cfg:
        x, y = cfg['payload']
        s = _move(_move(s, 'payload_pedestal', x, y), 'payload_object', x, y)
    i = s.index('<model name="dynamic_obstacle">'); j = s.index('</model>', i)
    blk = s[i:j]
    if 'dyn_force' in cfg:
        blk = re.sub(r'<force>[\d.]+</force>', f'<force>{cfg["dyn_force"]:.1f}</force>', blk)
    if 'dyn_x' in cfg:
        x = cfg['dyn_x']
        blk = _move(blk, 'dynamic_obstacle', x, 2.0)
        blk = blk.replace('<waypoint>16.5 2.0</waypoint>', f'<waypoint>{x:.1f} 2.0</waypoint>').replace(
            '<waypoint>16.5 -1.4</waypoint>', f'<waypoint>{x:.1f} -1.4</waypoint>')
    s = s[:i] + blk + s[j:]
    path = os.path.join(WORLDS, f'_variant_s9_{env_id}.sdf')
    open(path, 'w').write(s)
    return path


def main():
    args = sys.argv[1:]
    gui = '--gui' in args; build_only = '--build-only' in args
    out = '/tmp/claude-1000/s9_envs'
    if '--out' in args:
        out = args[args.index('--out') + 1]
    ids = [a for a in args if re.fullmatch(r'e\d\d', a)]
    todo = [e for e in ENVS if not ids or e[0] in ids]
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'manifest.txt'), 'w') as f:
        for eid, grp, desc, cfg in ENVS:
            f.write(f'{eid} [{grp}] {desc}  {cfg}\n')
    summ = os.path.join(out, 'summary.txt')
    for eid, grp, desc, cfg in todo:
        world = build(eid, cfg)
        if build_only:
            print(f'{eid} built: {world}'); continue
        d = os.path.join(out, eid); os.makedirs(os.path.join(d, 'logs'), exist_ok=True)
        env = dict(os.environ, S9_WORLD=world, S9_LAMP_OFFSET=str(cfg.get('lamp', 0.0)), S9_LOGS=os.path.join(d, 'logs'), ROBUST_RESULTS=d)
        if gui:
            env['IGVC_SIM_GUI'] = '1'
        w0 = time.time()
        with open(os.path.join(d, 'out.txt'), 'w') as f:
            rc = subprocess.call(['timeout', '4000', sys.executable, os.path.join(HERE, 's9_mission.py')], env=env, stdout=f, stderr=subprocess.STDOUT)
        txt = open(os.path.join(d, 'out.txt')).read()
        m = re.search(r'^\[(PASS|FAIL|SKIPPED)\] full mission: (.*)$', txt, re.M)
        line = f'{eid} [{grp}] {desc}: ' + (f'{m.group(1)} {m.group(2)[:150]}' if m else f'NO RESULT (exit {rc})') + f' wall={time.time() - w0:.0f}s'
        print(line, flush=True)
        with open(summ, 'a') as f:
            f.write(line + '\n')


if __name__ == '__main__':
    main()
