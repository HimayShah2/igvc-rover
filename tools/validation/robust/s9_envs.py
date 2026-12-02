#!/usr/bin/env python3
"""S9 environment set: the full mission (s9_mission.py) in 30 variants of the taped / carpeted arena, so every competition layer is used inside
the whole run (COMPETITION_COVERAGE section 5.C.2). The stage order and the waypoint table never change.

Each variant is a copy of igvc_arena.sdf with changes of these kinds (all built by tools/sim/s9_variant_lib.py):
  lane style   tape colours, carpet strips (no tape), carpet with one tape, a different style per leg, ground colour (ground-tint in 'lanes')
  position     cone / barrel / crate / sign shifts, payload shift, mover patrol x / ends / speed
  size, colour obstacle sizes, mover size, pedestal height, bridge / ramp / tunnel width, object colours (no red, no blue: payload / arrow detectors)
  complexity   extra cone / barrel / box off the lane, a second slow mover, removed crate / mover
  decision     QR text (BRANCH_LEFT / BRANCH_RIGHT / blank), speed sign value (20 / 30 / 50), lamp phase at start (S9_LAMP_OFFSET)
Level tags: easy (e00..e09), medium (e10..e19), hard (e20..e29). e30..e32 are 3 extra envs with RED lane marking on the payload legs (tag 'needs shape-based
payload detector': the payload detector still looks for red; --check does not apply the red rule to them; leave them out of detector-limited runs).

Usage: s9_envs.py [--check] [--maps] [--gui] [--build-only] [--out DIR] [--tag core|shape|multipick|all] [ids...]
  (ids: e00 e05 ...; none = the 30 core envs e00..e29. e30..e32 = red lane marking, tag 'shape'; e33..e35 = several payload objects, tag 'multipick'; both are
  left out of the default batch and picked with --tag or by id)
  --check       no Gazebo: build and parse every variant SDF, print the table and exit 1 if a rule breaks (see s9_variant_lib.check_variant);
                --maps also writes /tmp/claude-1000/s9_envs_maps/eNN.png (top-down map per env)
  --gui         set IGVC_SIM_GUI=1 (a Gazebo window); run one env with the window:  s9_envs.py --gui e12
Results: <out>/<id>/out.txt, <out>/summary.txt, <out>/manifest.txt. Variant SDFs: worlds/_variant_s9_<id>.sdf (git-ignored).
"""
import os, re, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
sys.path.insert(0, HERE)
import s9_variant_lib as V  # noqa: E402

W, Y = (0.95, 0.95, 0.95), (0.98, 0.85, 0.05)
G0 = V.DEFAULT_GROUND
DARK_G, TAN, LIGHT, LIGHT_G = (0.20, 0.30, 0.20), (0.62, 0.58, 0.48), (0.78, 0.78, 0.72), (0.68, 0.74, 0.62)
OR, PINK, DKGREEN, BLACK = (1.0, 0.5, 0.0), (1.0, 0.45, 0.70), (0.05, 0.50, 0.10), (0.05, 0.05, 0.05)


def tape(l, r, ground=G0):
    return {'all': ('tape', l, r), 'ground': ground}


def carpet(c, ground=G0, tape1=None):
    return {'all': ('carpet', c) if tape1 is None else ('ctape', c, tape1[0], tape1[1]), 'ground': ground}


# all-tape, non-default colours (8)
T_WW, T_YY = tape(W, W), tape(Y, Y)
T_OW, T_GW = tape(OR, W, DARK_G), tape(DKGREEN, W, TAN)
T_BK, T_PK = tape(BLACK, BLACK, LIGHT), tape(PINK, PINK, DARK_G)
T_WY, T_KW = tape(W, Y), tape(BLACK, W, LIGHT_G)
# all-carpet (9): grey/green, dark/light, light/dark, brown/green, green/grey low, grey/green low, sand/dark brown, grey/grey low, brown + one tape
C_GG = carpet((0.50, 0.50, 0.52))
C_DL = carpet((0.12, 0.12, 0.14), (0.75, 0.75, 0.68))
C_LD = carpet((0.80, 0.80, 0.78), (0.15, 0.25, 0.15))
C_BG = carpet((0.45, 0.30, 0.15))
C_GGL = carpet((0.38, 0.50, 0.38), (0.46, 0.48, 0.46))          # green on grey, low contrast
C_GRL = carpet((0.40, 0.56, 0.40))                              # green-grey on green, low contrast
C_SD = carpet((0.76, 0.68, 0.50), (0.30, 0.22, 0.15))
C_GLL = carpet((0.50, 0.50, 0.50), (0.53, 0.55, 0.53))          # grey on grey, very low contrast
C_BT = carpet((0.45, 0.30, 0.15), tape1=('R', W))
# mixed (7)
M_HALF = {'S0a': ('tape', W, W), 'S0b': ('tape', W, W), 'T1': ('tape', W, W), 'L2': ('tape', W, W), 'L3': ('tape', W, W), 'L4': ('tape', W, W),
          'L5_left': ('carpet', (0.50, 0.50, 0.52)), 'L5_right': ('carpet', (0.50, 0.50, 0.52)), 'L6': ('carpet', (0.50, 0.50, 0.52)),
          'L7': ('carpet', (0.50, 0.50, 0.52)), 'L8': ('carpet', (0.50, 0.50, 0.52)), 'ground': G0}
M_ONE = {'all': ('ctape', (0.45, 0.30, 0.15), 'L', W), 'S0a': ('tape', Y, W), 'T1': ('tape', Y, W), 'ground': G0}
M_COLS = {'S0a': ('carpet', (0.45, 0.30, 0.15)), 'S0b': ('carpet', (0.45, 0.30, 0.15)), 'T1': ('carpet', (0.12, 0.12, 0.14)), 'L2': ('carpet', (0.12, 0.12, 0.14)),
          'L3': ('carpet', (0.50, 0.50, 0.52)), 'L4': ('carpet', (0.50, 0.50, 0.52)), 'L5_left': ('carpet', (0.40, 0.25, 0.45)), 'L5_right': ('carpet', (0.12, 0.35, 0.30)),
          'L6': ('carpet', (0.45, 0.30, 0.15)), 'L7': ('carpet', (0.80, 0.80, 0.78)), 'L8': ('carpet', (0.12, 0.12, 0.14)), 'ground': (0.55, 0.60, 0.50)}
M_OTHER = {'S0a': ('carpet', (0.12, 0.12, 0.14)), 'S0b': ('carpet', (0.12, 0.12, 0.14)), 'T1': ('tape', PINK, PINK), 'L2': ('ctape', (0.50, 0.50, 0.52), 'R', W),
           'L3': ('tape', BLACK, BLACK), 'L4': ('carpet', (0.40, 0.56, 0.40)), 'L5_left': ('tape', OR, W), 'L5_right': ('carpet', (0.50, 0.50, 0.52)),
           'L6': ('tape', Y, Y), 'L7': ('carpet', (0.45, 0.30, 0.15)), 'L8': ('tape', W, W), 'ground': (0.25, 0.32, 0.25)}
M_END = {'L7': ('carpet', (0.45, 0.30, 0.15)), 'L8': ('carpet', (0.45, 0.30, 0.15)), 'L6': ('carpet', (0.45, 0.30, 0.15)), 'ground': G0}
M_BACK = {'S0a': ('carpet', (0.50, 0.50, 0.52)), 'S0b': ('carpet', (0.50, 0.50, 0.52)), 'T1': ('carpet', (0.50, 0.50, 0.52)), 'L2': ('carpet', (0.50, 0.50, 0.52)),
          'L3': ('carpet', (0.50, 0.50, 0.52)), 'L4': ('carpet', (0.50, 0.50, 0.52)), 'L5_left': ('tape', Y, W), 'L5_right': ('tape', Y, W), 'L6': ('tape', Y, W),
          'L7': ('tape', Y, W), 'L8': ('tape', Y, W), 'ground': G0}
M_LOWMIX = {'S0a': ('carpet', (0.38, 0.50, 0.38)), 'S0b': ('carpet', (0.38, 0.50, 0.38)), 'T1': ('tape', W, W), 'L2': ('tape', W, W), 'L3': ('carpet', (0.38, 0.50, 0.38)),
            'L4': ('carpet', (0.38, 0.50, 0.38)), 'L5_left': ('ctape', (0.38, 0.50, 0.38), 'L', Y), 'L5_right': ('ctape', (0.38, 0.50, 0.38), 'L', Y),
            'L6': ('carpet', (0.38, 0.50, 0.38)), 'L7': ('tape', W, W), 'L8': ('carpet', (0.38, 0.50, 0.38)), 'ground': (0.46, 0.48, 0.46)}

# red lane markings on the payload legs (needs the shape-based payload detector; the red rule is off for these envs only)
RED = (0.85, 0.10, 0.10)
PAYLOAD_LEGS = ('L5_left', 'L5_right', 'L6', 'L7')
SHAPE_TAG = 'needs shape-based payload detector'
MULTI_TAG = 'needs multi-pick'
R_TAPE = {n: ('tape', RED, RED) for n in PAYLOAD_LEGS}
R_CARPET = {n: ('carpet', RED) for n in PAYLOAD_LEGS}
R_ONE = {n: ('ctape', (0.50, 0.50, 0.52), 'L', RED) for n in PAYLOAD_LEGS}
R_ONE['ground'] = R_TAPE['ground'] = R_CARPET['ground'] = G0

# object colours (no red, no blue; orange / green / brown / grey / purple / teal / black)
OB_GREEN, OB_BROWN, OB_GREY, OB_PURPLE, OB_TEAL, OB_BLACK, OB_ORANGE = ((0.15, 0.45, 0.20), (0.40, 0.25, 0.10), (0.45, 0.45, 0.48), (0.50, 0.10, 0.60),
                                                                         (0.10, 0.55, 0.50), (0.10, 0.10, 0.10), (1.0, 0.55, 0.0))

# id, level, group, description, cfg.  cfg keys: see s9_variant_lib.build_variant.  Defaults: cone_1 (3.2,-0.35) cone_2 (14.2,3.55) barrel_1 (12.0,1.2)
# crate_1 (15.0,-1.0) speed sign (8.0,-1.2) stop sign (24.0,1.5) payload (35.0,0.0) mover x 16.5 y 2.0..-1.4 force 25, QR LEFT, speed 20, lamp 0.
ENVS = [
    # ---------------- easy
    ('e00', 'easy', 'base', 'unchanged arena (default tape, QR LEFT, speed 20)', {}),
    ('e01', 'easy', 'qr', 'QR RIGHT', dict(qr='BRANCH_RIGHT')),
    ('e02', 'easy', 'lane', 'white/white tape', dict(lanes=T_WW)),
    ('e03', 'easy', 'lane', 'grey carpet on green; speed sign 30', dict(lanes=C_GG, speed=30)),
    ('e04', 'easy', 'lane', 'yellow/yellow tape; QR RIGHT, speed sign 50', dict(lanes=T_YY, qr='BRANCH_RIGHT', speed=50)),
    ('e05', 'easy', 'obst', 'crate removed; barrel green; dark green/white tape on tan ground; lamp offset 5 s', dict(remove=['crate_1'], colors={'barrel_1': OB_GREEN}, lanes=T_GW, lamp=5.0)),
    ('e06', 'easy', 'payload', 'payload (35.08, 0.06); QR RIGHT', dict(payload=(35.08, 0.06), qr='BRANCH_RIGHT')),
    ('e07', 'easy', 'lane', 'brown carpet on green; cone_1 (3.6, -0.40)', dict(lanes=C_BG, moves={'cone_1': (3.6, -0.40)})),
    ('e08', 'easy', 'dyn', 'mover removed; QR RIGHT; lamp offset 20 s', dict(remove=['dynamic_obstacle'], qr='BRANCH_RIGHT', lamp=20.0)),
    ('e09', 'easy', 'lane', 'black/white tape on light ground; speed sign 30', dict(lanes=T_KW, speed=30)),
    # ---------------- medium
    ('e10', 'medium', 'obst', 'crate 0.5 m moved to (15.2, -1.2); crate grey; QR RIGHT', dict(sizes={'crate_1': ('box', 0.5, 0.5, 0.5)}, moves={'crate_1': (15.2, -1.2)}, colors={'crate_1': OB_GREY}, qr='BRANCH_RIGHT')),
    ('e11', 'medium', 'lane', 'dark carpet on light ground; cone_1 (2.9, -0.42) green', dict(lanes=C_DL, moves={'cone_1': (2.9, -0.42)}, colors={'cone_1': OB_GREEN})),
    ('e12', 'medium', 'obst', 'barrel r 0.25 h 1.0 at (11.7, 1.0), brown; orange/white tape on dark ground; QR RIGHT, lamp 15 s',
     dict(sizes={'barrel_1': ('cyl', 0.25, 1.0)}, moves={'barrel_1': (11.7, 1.0)}, colors={'barrel_1': OB_BROWN}, lanes=T_OW, qr='BRANCH_RIGHT', lamp=15.0)),
    ('e13', 'medium', 'payload', 'payload (34.9, 0.12), pedestal grey; light carpet on dark ground; speed sign 50', dict(payload=(34.9, 0.12), colors={'payload_pedestal': OB_GREY}, lanes=C_LD, speed=50)),
    ('e14', 'medium', 'dyn', 'mover force 15, patrol x 16.0 y 1.8..-1.2; pink/pink tape on dark ground; QR RIGHT', dict(dyn=dict(force=15.0, x=16.0, y0=1.8, y1=-1.2), lanes=T_PK, qr='BRANCH_RIGHT')),
    ('e15', 'medium', 'dyn', 'mover force 35, r 0.20 purple; sand carpet on dark brown; lamp offset 27 s', dict(dyn=dict(force=35.0, r=0.20, h=0.7, y1=-1.2, color=OB_PURPLE), lanes=C_SD, lamp=27.0)),
    ('e16', 'medium', 'terrain', 'bridge 1.1 m, ramp 1.4 m; white/yellow tape; QR RIGHT', dict(bridge_w=1.1, ramp_w=1.4, lanes=T_WY, qr='BRANCH_RIGHT')),
    ('e17', 'medium', 'terrain', 'tunnel 1.12 m; brown carpet with a white right tape; speed sign 30', dict(tunnel_w=1.12, lanes=C_BT, speed=30)),
    ('e18', 'medium', 'sign', 'stop sign (24.0, 1.7), speed sign (8.3, -1.4); payload (35.1, -0.10); tape half carpet half; QR RIGHT', dict(moves={'stop_sign': (24.0, 1.7), 'speed_limit_sign': (8.3, -1.4)}, payload=(35.1, -0.10), lanes=M_HALF, qr='BRANCH_RIGHT')),
    ('e19', 'medium', 'obst', 'cone_2 (14.6, 3.65) r 0.18; extra box off the lane; green on grey, low contrast', dict(sizes={'cone_2': ('cyl', 0.18, 0.6)}, moves={'cone_2': (14.6, 3.65)},
     add=[dict(name='extra_box_1', kind='box', x=3.0, y=2.0, size=(0.5, 0.5, 0.5), color=OB_TEAL)], lanes=C_GGL)),
    # ---------------- hard
    ('e20', 'hard', 'obst', 'cone_1, cone_2, barrel, crate shifted; crate 0.7 x 0.5; carpet with left tape one side; QR RIGHT, lamp 20 s',
     dict(moves={'cone_1': (2.8, -0.45), 'cone_2': (14.6, 3.65), 'barrel_1': (11.7, 1.0), 'crate_1': (15.3, -1.2)}, sizes={'crate_1': ('box', 0.7, 0.5, 0.6)}, lanes=M_ONE, qr='BRANCH_RIGHT', lamp=20.0)),
    ('e21', 'hard', 'complex', 'extra cone + extra barrel off the lane; payload (35.12, 0.10); grey on grey, very low contrast; speed sign 50',
     dict(add=[dict(name='extra_cone_1', kind='cyl', x=20.0, y=-0.2, r=0.15, h=0.6, color=OB_ORANGE), dict(name='extra_barrel_1', kind='cyl', x=19.0, y=-5.0, r=0.30, h=0.9, color=OB_GREEN)],
          payload=(35.12, 0.10), lanes=C_GLL, speed=50)),
    ('e22', 'hard', 'complex', 'second slow mover beside the return leg; colours changed; black/black tape on light ground; QR RIGHT',
     dict(dyn2=dict(x0=22.0, y0=-9.6, x1=27.0, y1=-9.6, force=12.0, r=0.2, h=0.7, color=OB_TEAL), colors={'cone_1': OB_GREEN, 'crate_1': OB_BLACK}, lanes=T_BK, qr='BRANCH_RIGHT')),
    ('e23', 'hard', 'dyn', 'mover r 0.30 force 40 x 17.0; crate removed; tape and carpet mixed per leg; lamp offset 27 s', dict(dyn=dict(force=40.0, x=17.0, r=0.30, h=0.9, y1=-1.1), remove=['crate_1'], lanes=M_BACK, lamp=27.0)),
    ('e24', 'hard', 'terrain', 'pedestal 0.35 high, payload (34.9, -0.10); ramp 1.6, tunnel 1.1; green on grey-green low contrast; QR RIGHT',
     dict(ped_h=0.35, payload=(34.9, -0.10), ramp_w=1.6, tunnel_w=1.10, lanes=C_GRL, qr='BRANCH_RIGHT')),
    ('e25', 'hard', 'qr', 'blank QR board (default RIGHT after 20 s); mover force 40; speed sign 30; carpet colour per leg', dict(qr='', dyn=dict(force=40.0, y1=-1.2), speed=30, lanes=M_COLS)),
    ('e26', 'hard', 'complex', 'second mover, barrel moved and resized, extra cone; several lane styles in one run; lamp offset 10 s',
     dict(dyn2=dict(x0=10.0, y0=-9.6, x1=15.0, y1=-9.6, force=10.0, r=0.25, h=0.8, color=OB_BROWN), moves={'barrel_1': (11.7, 1.0)}, sizes={'barrel_1': ('cyl', 0.30, 1.1)},
          add=[dict(name='extra_cone_1', kind='cyl', x=8.0, y=2.5, r=0.15, h=0.6, color=OB_ORANGE)], lanes=M_OTHER, lamp=10.0)),
    ('e27', 'hard', 'mixed', 'all obstacles shifted and resized, colours, payload (35.12, 0.10), bridge 1.05; sand carpet on dark brown; QR RIGHT; speed sign 50',
     dict(moves={'cone_1': (2.8, -0.45), 'cone_2': (14.6, 3.65), 'barrel_1': (11.7, 1.0), 'crate_1': (15.3, -1.2)}, sizes={'cone_2': ('cyl', 0.15, 0.7), 'crate_1': ('box', 0.5, 0.5, 0.5)},
          colors={'barrel_1': OB_BROWN, 'cone_1': OB_GREEN}, payload=(35.12, 0.10), bridge_w=1.05, lanes=C_SD, qr='BRANCH_RIGHT', speed=50)),
    ('e28', 'hard', 'mixed', 'bridge 1.05, tunnel 1.1, ramp 1.35; mover x 16.2; cone_1 (3.7, -0.38); low-contrast carpet mixed with tape; lamp offset 15 s; speed sign 30',
     dict(bridge_w=1.05, tunnel_w=1.10, ramp_w=1.35, dyn=dict(x=16.2, y0=1.6, y1=-1.2, force=30.0), moves={'cone_1': (3.7, -0.38)}, lanes=M_LOWMIX, lamp=15.0, speed=30)),
    ('e29', 'hard', 'mixed', 'second mover, extra cone and box, payload (35.0, 0.13), resized obstacles, colours; light carpet on dark; QR RIGHT; lamp offset 5 s; speed sign 50',
     dict(dyn2=dict(x0=22.0, y0=-9.6, x1=27.0, y1=-9.6, force=12.0, r=0.2, h=0.7, color=OB_TEAL), sizes={'cone_2': ('cyl', 0.18, 0.6), 'crate_1': ('box', 0.5, 0.5, 0.5)},
          moves={'crate_1': (15.2, -1.2), 'cone_2': (14.5, 3.65)}, colors={'crate_1': OB_BLACK, 'dynamic_obstacle': OB_PURPLE},
          add=[dict(name='extra_cone_1', kind='cyl', x=20.0, y=-0.2, r=0.15, h=0.6, color=OB_ORANGE), dict(name='extra_box_1', kind='box', x=3.0, y=2.0, size=(0.5, 0.5, 0.5), color=OB_TEAL)],
          payload=(35.0, 0.13), lanes=C_LD, qr='BRANCH_RIGHT', lamp=5.0, speed=50)),
    # ---------------- extra, outside the 30-env set rules: red lane marking on the payload legs (needs the shape-based payload detector)
    ('e30', 'hard', 'shape', 'RED tape on L5/L6/L7, payload red (default) [' + SHAPE_TAG + ']', dict(lanes=R_TAPE, needs_shape_detector=True)),
    ('e31', 'hard', 'shape', 'RED carpet on L5/L6/L7, payload green; QR RIGHT [' + SHAPE_TAG + ']', dict(lanes=R_CARPET, colors={'payload_object': OB_GREEN}, qr='BRANCH_RIGHT', needs_shape_detector=True)),
    ('e32', 'hard', 'shape', 'grey carpet with RED left tape on L5/L6/L7, payload teal; speed sign 30 [' + SHAPE_TAG + ']', dict(lanes=R_ONE, colors={'payload_object': OB_TEAL}, speed=30, needs_shape_detector=True)),
    # ---------------- extra, outside the 30-env set rules: 2 or 3 payload objects at the bay (the mission code picks only the first one: needs multi-pick)
    ('e33', 'hard', 'multi', 'two payload objects: cylinder + box 6 cm at (35.0, 0.30) [' + MULTI_TAG + ']',
     dict(payloads=[dict(kind='box', x=35.0, y=0.30, size=(0.06, 0.06, 0.10))], needs_multi_pick=True)),
    ('e34', 'hard', 'multi', 'three payload objects: cylinder, box (35.0, 0.32), short cylinder (34.72, 0.16); QR RIGHT [' + MULTI_TAG + ']',
     dict(payloads=[dict(kind='box', x=35.0, y=0.32, size=(0.06, 0.06, 0.10)), dict(kind='cyl', x=34.72, y=0.16, r=0.035, h=0.06)], qr='BRANCH_RIGHT', needs_multi_pick=True)),
    ('e35', 'hard', 'multi', 'two payload objects: cylinder + short cylinder 7 cm at (35.30, -0.10); grey carpet; speed sign 30 [' + MULTI_TAG + ']',
     dict(payloads=[dict(kind='cyl', x=35.30, y=-0.10, r=0.035, h=0.06)], lanes=C_GG, speed=30, needs_multi_pick=True)),
]

# Estimator speed source per env (optional cfg field 'speed_source': encoders (default) | flow | fused). 'flow' also starts the simulated optical-flow sensor
# (harness: IGVC_TEST_SPEED_SOURCE). About one env in five runs on flow, two more on fused, across the levels and lane styles. An IGVC_TEST_SPEED_SOURCE
# already set in the shell is kept for envs without the field.
SPEED_SOURCE = {'e02': 'flow', 'e07': 'flow', 'e12': 'flow', 'e17': 'flow', 'e22': 'flow', 'e27': 'flow', 'e32': 'flow', 'e04': 'fused', 'e29': 'fused'}
for _e in ENVS:
    if _e[0] in SPEED_SOURCE:
        _e[4]['speed_source'] = SPEED_SOURCE[_e[0]]


WORLDS = V.WORLDS
MAPS = '/tmp/claude-1000/s9_envs_maps'


def _special(cfg):
    return bool(cfg.get('needs_shape_detector') or cfg.get('needs_multi_pick'))


def _tag(cfg):
    return 'shape' if cfg.get('needs_shape_detector') else 'multipick' if cfg.get('needs_multi_pick') else 'core'


def build(env_id, cfg):
    text = V.build_variant(cfg, env_id)
    path = os.path.join(WORLDS, f'_variant_s9_{env_id}.sdf')
    open(path, 'w').write(text)
    return path


def lane_style_label(cfg, res):
    """(category, text) from the parsed variant: default / tape / carpet / mixed and the colours per leg."""
    lanes = cfg.get('lanes')
    def c(v):
        return '(%.2f %.2f %.2f)' % tuple(v)
    per = []
    for n in V.LANE_NAMES:
        L = res['legs'][n]
        if L['carpet'] and not L['tapes']:
            per.append(f'{n}:carpet{c(L["carpet"])}')
        elif L['carpet']:
            per.append(f'{n}:carpet{c(L["carpet"])}+tape' + ''.join(f'{k}{c(v[0])}' for k, v in sorted(L['tapes'].items())))
        else:
            per.append(f'{n}:tape' + ''.join(f'{k}{c(v[0])}' for k, v in sorted(L['tapes'].items())))
    if not lanes:
        return 'default', 'default tape (yellow left, white right)', per
    kinds = {x[0] for k, x in V._expand_lanes(lanes).items()}
    full = len(V._expand_lanes(lanes)) == len(V.LANE_NAMES)
    if 'all' in lanes and kinds == {'tape'}:
        a = lanes['all']
        return 'tape', f'all tape L{c(a[1])} R{c(a[2])}', per
    if 'all' in lanes and kinds <= {'carpet', 'ctape'}:
        a = lanes['all']
        return 'carpet', f'all carpet {c(a[1])}' + (f' + {a[2]} tape {c(a[3])}' if a[0] == 'ctape' else ''), per
    return 'mixed', 'mixed: ' + ' '.join(per), per


def draw_map(env_id, cfg, res, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    import math
    fig, ax = plt.subplots(figsize=(13, 6.5), dpi=70)
    g = res['ground']
    ax.add_patch(Rectangle((-8.5, -15), 62, 26, fc=g, ec='k', lw=1))
    for lane, d in res['rects'].items():
        for kind in ('carpet', 'tape'):
            for cx, cy, yaw, L, Wd, rgb in d[kind]:
                c, s = math.cos(yaw), math.sin(yaw)
                pts = [(cx + c * dx - s * dy, cy + s * dx + c * dy) for dx, dy in ((L / 2, Wd / 2), (-L / 2, Wd / 2), (-L / 2, -Wd / 2), (L / 2, -Wd / 2))]
                ax.add_patch(Polygon(pts, closed=True, fc=rgb, ec='none', zorder=2 if kind == 'carpet' else 3))
    for n, h in res['hulls'].items():
        if n == 'ground_plane':
            continue
        hot = n in res['changed']
        ax.add_patch(Polygon(h, closed=True, fc='#ff00ff' if hot else '#bbbbbb', ec='k' if hot else '#666666', lw=1.5 if hot else 0.5, alpha=0.9, zorder=5))
        if hot:
            cx, cy = sum(p[0] for p in h) / len(h), sum(p[1] for p in h) / len(h)
            ax.annotate(n, (cx, cy), xytext=(2, 6), textcoords='offset points', fontsize=7, zorder=6)
    for n, m in res['movers'].items():
        ax.add_patch(Polygon(m['hull'], closed=True, fc='none', ec='m', lw=2, ls='--', zorder=6))
    ax.set_aspect('equal'); ax.set_xlim(-9, 54); ax.set_ylim(-15.5, 11.5)
    ax.set_title(f'{env_id}: {cfg.get("_desc", "")[:150]}', fontsize=9)
    fig.tight_layout(); fig.savefig(path); plt.close(fig)


def run_check(todo, maps):
    import csv
    os.makedirs(MAPS, exist_ok=True)
    bad, rows, cats = 0, [], {}
    branches, speeds, sigs = {}, {}, {}
    detail = []
    for eid, level, grp, desc, cfg in todo:
        cfg = dict(cfg, _desc=desc)
        path = build(eid, cfg)
        res = V.check_variant(path, cfg)
        cat, label, per = lane_style_label(cfg, res)
        errs = list(res['errors'])
        # whole-set bookkeeping
        if cat == 'tape' and any(res['legs'][n]['carpet'] for n in V.LANE_NAMES):
            errs.append('style tape but a leg has a carpet')
        if cat == 'carpet' and any(len(res['legs'][n]['tapes']) == 2 for n in V.LANE_NAMES):
            errs.append('style carpet but a leg has two tapes')
        qr = res['qr']
        branch = {'BRANCH_LEFT': 'LEFT', 'BRANCH_RIGHT': 'RIGHT', '': 'none (RIGHT after 20 s)'}.get(qr, '?' + qr)
        if branch.startswith('?'):
            errs.append(f'QR text unreadable or unknown: {qr!r}')
        sig = repr(sorted((k, repr(v)) for k, v in cfg.items() if k != '_desc'))
        if sig in sigs:
            errs.append(f'identical to {sigs[sig]}')
        sigs[sig] = eid
        if not cfg and eid != 'e00':
            errs.append('no change')
        if not _special(cfg):          # e30..e35 are extra and do not count for the set rules
            cats[eid] = cat; branches[eid] = branch; speeds[eid] = res['speed']
        objs = [r for r in res['rows'] if r[0] != 'dynamic_obstacle'] or res['rows']
        mdc = min((r[1] for r in res['rows']), default=None)
        mte = min((r[2] for r in res['rows']), default=None)
        rows.append((eid, level, cat, desc, branch, res['speed'], mdc, mte, errs))
        detail.append((eid, level, desc, label, per, res, errs, cfg))
        if errs:
            bad += 1
        if maps:
            draw_map(eid, cfg, res, os.path.join(MAPS, f'{eid}.png'))
    # report
    print(f'{"id":4s} {"lvl":6s} {"lane":8s} {"branch":9s} {"spd":3s} {"min dc":>6s} {"min tape":>8s}  changes')
    for eid, level, cat, desc, branch, speed, mdc, mte, errs in rows:
        f = lambda v: '   -  ' if v is None else ('  >1.5' if v >= 8.9 else f'{v:6.2f}')
        print(f'{eid:4s} {level:6s} {cat:8s} {branch[:9]:9s} {speed:3d} {f(mdc)} {f(mte):>8s}  {desc}' + ('   <-- BROKEN' if errs else ''))
    print()
    for eid, level, desc, label, per, res, errs, cfg in detail:
        print(f'[{eid}] lane style: {label if len(label) < 200 else label[:200] + " ..."}')
        print(f'      ground {tuple(round(v, 2) for v in res["ground"])}  colour notes: {"; ".join(res["notes"]) or "none"}  ' +
              f'max marking gap {max(res["coverage"].values()):.2f} m  bridge {res["btr"]["bridge_clear"]} tunnel {res["btr"]["tunnel_clear"]} ramp {res["btr"]["ramp_w"][0]}')
        for r in res['rows']:
            print(f'      {r[0]:20s} centre-line dist {('>1.5' if r[1] >= 8.9 else f'{r[1]:.2f}'):>5s} m  tape edge clearance {('>1.5' if r[2] >= 8.9 else f'{r[2]:.2f}'):>5s} m  ({r[3]})')
        if res['removed']:
            print(f'      removed: {", ".join(res["removed"])}')
        for e in errs:
            print(f'      ERROR: {e}')
    n = lambda c: sum(1 for v in cats.values() if v == c)
    if len([e for e in todo if _tag(e[4]) == 'core']) == 30:
        print('\nextra envs outside the 30-env set and the default batch: red lane marking (needs shape-based payload detector): ' + ', '.join(e[0] for e in ENVS if e[4].get('needs_shape_detector')) +
              '; 2-3 payload objects (needs multi-pick): ' + ', '.join(e[0] for e in ENVS if e[4].get('needs_multi_pick')))
        print(f'\nlane styles: default {n("default")}, all-tape non-default {n("tape")}, all-carpet {n("carpet")}, mixed {n("mixed")}')
        nl = sum(1 for v in branches.values() if v == 'LEFT'); nr = sum(1 for v in branches.values() if v == 'RIGHT')
        print(f'QR branch: LEFT {nl}, RIGHT {nr}, blank {len(branches) - nl - nr}; speed values: {sorted(set(speeds.values()))}')
        setrules = []
        if n('tape') < 8: setrules.append('fewer than 8 all-tape envs')
        if n('carpet') < 8: setrules.append('fewer than 8 all-carpet envs')
        if n('mixed') < 6: setrules.append('fewer than 6 mixed envs')
        if nl < 8 or nr < 8: setrules.append('fewer than 8 envs on a QR branch')
        if {20, 30, 50} - set(speeds.values()): setrules.append('a speed value is never used')
        for e in setrules:
            print('SET ERROR:', e)
        bad += len(setrules)
    print(f'\nCHECK {"FAILED" if bad else "PASSED"}: {len(todo) - sum(1 for r in rows if r[-1])}/{len(todo)} envs clean' + (f', {bad} problem(s)' if bad else ''))
    return 1 if bad else 0


def main():
    args = sys.argv[1:]
    gui = '--gui' in args
    build_only = '--build-only' in args
    out = '/tmp/claude-1000/s9_envs'
    if '--out' in args:
        out = args[args.index('--out') + 1]
    ids = [a for a in args if re.fullmatch(r'e\d\d', a)]
    tag = args[args.index('--tag') + 1] if '--tag' in args else None       # --tag shape | multipick | core | all
    if ids:
        todo = [e for e in ENVS if e[0] in ids]
    elif tag == 'all' or ('--check' in args and not tag):          # --check lists every env, also the tagged extras
        todo = list(ENVS)
    elif tag:
        todo = [e for e in ENVS if _tag(e[4]) == tag]
    else:
        todo = [e for e in ENVS if _tag(e[4]) == 'core']                    # default batch: the 30 core envs
    if '--check' in args:
        sys.exit(run_check(todo, '--maps' in args))
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'manifest.txt'), 'w') as f:
        for eid, level, grp, desc, cfg in ENVS:
            f.write(f'{eid} [{level}/{grp}] {desc}\n')
    summ = os.path.join(out, 'summary.txt')
    for eid, level, grp, desc, cfg in todo:
        world = build(eid, cfg)
        if build_only:
            print(f'{eid} built: {world}')
            continue
        d = os.path.join(out, eid)
        os.makedirs(os.path.join(d, 'logs'), exist_ok=True)
        env = dict(os.environ, S9_WORLD=world, S9_LAMP_OFFSET=str(cfg.get('lamp', 0.0)), S9_LOGS=os.path.join(d, 'logs'), ROBUST_RESULTS=d)
        if cfg.get('speed_source'):
            env['IGVC_TEST_SPEED_SOURCE'] = cfg['speed_source']
        if gui:
            env['IGVC_SIM_GUI'] = '1'
        w0 = time.time()
        with open(os.path.join(d, 'out.txt'), 'w') as f:
            rc = subprocess.call(['timeout', '4000', sys.executable, os.path.join(HERE, 's9_mission.py')], env=env, stdout=f, stderr=subprocess.STDOUT)
        txt = open(os.path.join(d, 'out.txt')).read()
        m = re.search(r'^\[(PASS|FAIL|SKIPPED)\] full mission: (.*)$', txt, re.M)
        line = f'{eid} [{level}/{grp}] {desc}: ' + (f'{m.group(1)} {m.group(2)[:150]}' if m else f'NO RESULT (exit {rc})') + f' wall={time.time() - w0:.0f}s'
        print(line, flush=True)
        with open(summ, 'a') as f:
            f.write(line + '\n')
    if not build_only:
        try:
            import s9_failure_report
            s9_failure_report.main(out)
        except Exception as ex:       # the report must never hide the batch result
            print('failure report failed:', repr(ex))


if __name__ == '__main__':
    main()
