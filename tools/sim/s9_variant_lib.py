#!/usr/bin/env python3
"""Arena variant builder and static checker for the S9 environment set (tools/validation/robust/s9_envs.py). No Gazebo needed.

build_variant(cfg, env_id) -> SDF text:  the base arena with the changes of one env cfg:
  qr, speed, moves{model:(x,y)}, payload(x,y), ped_h, remove[models], sizes{model: ('cyl',r,h) | ('box',sx,sy,sz)},
  colors{model:(r,g,b)}, dyn{x,y0,y1,force,r,h,color}, dyn2{x0,y0,x1,y1,force,r,h,color}, add[{name,kind,x,y,...}],
  bridge_w, ramp_w, tunnel_w, lanes{...} (lane styles, see lane_styles()).
check_variant(world_path, cfg) -> dict with the lane style, the colours, the clearances and the list of broken rules.

Lane styles per leg (legs S0a S0b T1 L2 L3 L4 L5_left L5_right L6 L7 L8; S0a/S0b/T1 are the carpet and two-tape pieces of the base arena):
  ('tape', left_rgb, right_rgb)           two tapes, no carpet
  ('carpet', rgb)                          flat strip 1.76 m wide, no tape
  ('ctape', carpet_rgb, 'L'|'R', tape_rgb) carpet with one tape
Carpets are visual-only boxes (no collision) at z 0.002, thickness 0.004, below the tape (z 0.004).
"""
import colorsys
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_course_tape as gct  # noqa: E402
import preview_arena_map as pam  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
WORLDS = os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds')
ARENA = os.path.join(WORLDS, 'igvc_arena.sdf')
TEX = os.path.join(ROOT, 'src', 'igvc_simulation', 'textures')
HL = gct.HALF_LANE            # 0.88 m, tape centre line to lane centre line
TAPE_HALF = 0.045
GROUND = (-8.5, 53.5, -15.0, 11.0)       # x0, x1, y0, y1
DEFAULT_GROUND = (0.35, 0.55, 0.35)

# ----------------------------------------------------------------------------- lane geometry
S0A = gct.Leg('S0a', -0.2, 0.0, 0).line_to(6.2, 0.0)
S0B = gct.Leg('S0b', 5.933, -0.038, 0).line_to(12.567, 3.238)
T1 = gct.Leg('T1', 12.4, 3.2, 0).line_to(15.6, 3.2)
LANES = [S0A, S0B, T1] + list(gct.LEGS)
LANE_MODEL = {'S0a': 'carpet_straight_1', 'S0b': 'carpet_turn_left', 'T1': 'twotape_straight_1'}
for _l in gct.LEGS:
    LANE_MODEL[_l.name] = f'course_tape_{_l.name}'
LANE_NAMES = [l.name for l in LANES]
DEFAULT_TAPE = (gct.YELLOW, gct.WHITE)


def _densify(poly, step=0.02):
    out = []
    for (x0, y0), (x1, y1) in zip(poly, poly[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        out += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n)]
    out.append(poly[-1])
    return np.array(out)


def _lane_lines(leg):
    left, right = gct.tape_polylines(leg)
    return dict(c=_densify(gct.leg_polyline(leg)), l=_densify(left), r=_densify(right), cpoly=gct.leg_polyline(leg))


LANE_LINES = {l.name: _lane_lines(l) for l in LANES}


def lane_length(name):
    p = LANE_LINES[name]['cpoly']
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(p, p[1:]))


# ----------------------------------------------------------------------------- SDF text helpers
def _blk(s, name):
    i = s.index(f'<model name="{name}">')
    j = s.index('</model>', i) + len('</model>')
    return i, j


def _replace_block(s, name, text):
    i, j = _blk(s, name)
    return s[:i] + text.strip() + s[j:]


def _remove(s, name):
    i, j = _blk(s, name)
    return s[:i] + s[j:]


def make_qr_png(text, path):
    """A QR texture (same recipe as s2c_decision_zone); '' = a blank board."""
    import cv2
    if not text:
        cv2.imwrite(path, np.full((512, 512, 3), 245, dtype=np.uint8))
        return
    raw = cv2.QRCodeEncoder_create().encode(text)
    raw = cv2.copyMakeBorder(raw, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(path, cv2.cvtColor(cv2.resize(raw, (512, 512), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR))


def _setz(blk, z):
    a = blk.index('<pose>') + 6
    b = blk.index('</pose>', a)
    v = blk[a:b].split()
    v[2] = f'{z:.4f}'
    return blk[:a] + ' '.join(v) + blk[b:]


def _move_blk(blk, x, y):
    a = blk.index('<pose>') + 6
    b = blk.index('</pose>', a)
    v = blk[a:b].split()
    v[0], v[1] = f'{x:.3f}', f'{y:.3f}'
    return blk[:a] + ' '.join(v) + blk[b:]


def _edit(s, name, fn):
    i, j = _blk(s, name)
    return s[:i] + fn(s[i:j]) + s[j:]


def _rgb(c, a=1):
    return f'{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} {a}'


def _set_diffuse(blk, c):
    blk = re.sub(r'<ambient>[^<]*</ambient>', f'<ambient>{_rgb(c)}</ambient>', blk)       # payload / pedestal carry an ambient (the shaded face is black without it)
    return re.sub(r'<diffuse>[^<]*</diffuse>', f'<diffuse>{_rgb(c)}</diffuse>', blk)


def _resize(blk, spec):
    if spec[0] == 'cyl':
        _, r, h = spec
        blk = re.sub(r'<radius>[^<]*</radius><length>[^<]*</length>', f'<radius>{r:.3f}</radius><length>{h:.3f}</length>', blk)
        return _setz(blk, h / 2)
    _, sx, sy, sz = spec
    blk = re.sub(r'<size>[^<]*</size>', f'<size>{sx:.3f} {sy:.3f} {sz:.3f}</size>', blk)
    return _setz(blk, sz / 2)


def _static_model(name, kind, x, y, color, r=None, h=None, size=None):
    if kind == 'box':
        sx, sy, sz = size
        geom, z = f'<box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>', sz / 2
    else:
        geom, z = f'<cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder>', h / 2
    amb = f'<ambient>{_rgb(color)}</ambient>' if name.startswith('payload_') else ''
    return (f'    <model name="{name}">\n      <static>true</static>\n      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>\n      <link name="link">\n'
            f'        <collision name="c"><geometry>{geom}</geometry></collision>\n'
            f'        <visual name="v"><geometry>{geom}</geometry><material>{amb}<diffuse>{_rgb(color)}</diffuse></material></visual>\n'
            f'      </link>\n    </model>\n')


def _mover(base_blk, name, x0, y0, x1, y1, force, r, h, color):
    b = base_blk.replace('<model name="dynamic_obstacle">', f'<model name="{name}">')
    b = _move_blk(b, x0, y0)
    b = _resize(b, ('cyl', r, h))
    b = re.sub(r'<force>[\d.]+</force>', f'<force>{force:.1f}</force>', b)    # old TrajectoryFollower block only (no effect on <igvc:patrol>)
    # kinematic patrol (2026-12-23): the main mover 0.4 m/s, the others 0.3 m/s (the harness speeds); `force` is no longer used
    b = re.sub(r'<speed>[\d.]+</speed>', '<speed>%.2f</speed>' % (0.4 if name == 'dynamic_obstacle' else 0.3), b)
    b = re.sub(r'<waypoints>.*?</waypoints>', f'<waypoints>\n          <waypoint>{x0:.2f} {y0:.2f}</waypoint>\n          <waypoint>{x1:.2f} {y1:.2f}</waypoint>\n        </waypoints>', b, flags=re.S)
    if color:
        b = _set_diffuse(b, color)
    return b


# ----------------------------------------------------------------------------- lane models
def _segments(leg):
    """Merged straight segments [x0, y0, x1, y1, yaw] of a leg centre line, plus the joint half-angle extension (m) at both ends."""
    pts = leg.pts
    segs = []
    for (x0, y0, _), (x1, y1, _) in zip(pts, pts[1:]):
        if math.hypot(x1 - x0, y1 - y0) < 1e-6:
            continue
        yaw = math.atan2(y1 - y0, x1 - x0)
        if segs and abs(math.remainder(yaw - segs[-1][4], 2 * math.pi)) < 1e-6:
            segs[-1][2], segs[-1][3] = x1, y1
        else:
            segs.append([x0, y0, x1, y1, yaw])
    return segs


def _carpet_boxes(leg):
    segs = _segments(leg)
    out = []
    for i, (x0, y0, x1, y1, yaw) in enumerate(segs):
        e0 = e1 = 0.0
        if i > 0:
            e0 = HL * math.tan(abs(math.remainder(yaw - segs[i - 1][4], 2 * math.pi)) / 2) + 0.01
        if i + 1 < len(segs):
            e1 = HL * math.tan(abs(math.remainder(segs[i + 1][4] - yaw, 2 * math.pi)) / 2) + 0.01
        ln = math.hypot(x1 - x0, y1 - y0) + e0 + e1
        mx, my = (x0 + x1) / 2, (y0 + y1) / 2
        sh = (e1 - e0) / 2
        out.append((mx + sh * math.cos(yaw), my + sh * math.sin(yaw), yaw, ln))
    return out


def lane_model_sdf(name, leg, style):
    mname = LANE_MODEL[name]
    kind = style[0]
    z = 0.004 if kind == 'tape' else 0.002
    lines = [f'    <model name="{mname}">', '      <static>true</static>', f'      <pose>0 0 {z} 0 0 0</pose>', '      <link name="l">']
    if kind in ('carpet', 'ctape'):
        for i, (cx, cy, yaw, ln) in enumerate(_carpet_boxes(leg)):
            lines.append(f'        <visual name="carpet_{i:02d}"><pose>{cx:.4f} {cy:.4f} 0 0 0 {yaw:.5f}</pose><geometry><box><size>{ln:.4f} {2 * HL:.3f} 0.004</size></box></geometry>'
                         f'<material><diffuse>{_rgb(style[1])}</diffuse></material></visual>')
    left, right = gct.tape_polylines(leg)
    tapes = []
    if kind == 'tape':
        tapes = [('left', left, style[1]), ('right', right, style[2])]
    elif kind == 'ctape':
        tapes = [('left', left, style[3])] if style[2] == 'L' else [('right', right, style[3])]
    dz = 0.002 if kind == 'ctape' else 0.0
    for side, poly, col in tapes:
        for i, (cx, cy, yaw, ln) in enumerate(gct._boxes_leg(leg, poly)):
            lines.append(f'        <visual name="{side}_{i:02d}"><pose>{cx:.4f} {cy:.4f} {dz} 0 0 {yaw:.5f}</pose><geometry><box><size>{ln:.4f} {gct.TAPE_W} {gct.TAPE_T}</size></box></geometry>'
                         f'<material><diffuse>{_rgb(col)}</diffuse></material></visual>')
    lines += ['      </link>', '    </model>']
    return '\n'.join(lines)


def _expand_lanes(spec):
    """cfg['lanes'] = {'all': style} and/or {leg: style} -> {leg: style}; legs not named stay default."""
    out = {}
    if not spec:
        return out
    if 'all' in spec:
        out = {n: spec['all'] for n in LANE_NAMES}
    for k, v in spec.items():
        if k == 'ground':
            continue
        if k != 'all':
            out[k] = v
    return out


# ----------------------------------------------------------------------------- build
def build_variant(cfg, env_id):
    s = open(ARENA).read()
    base_mover = s[slice(*_blk(s, 'dynamic_obstacle'))]
    if 'qr' in cfg:
        tex = f'_tmp_s9_{env_id}.png'
        make_qr_png(cfg['qr'], os.path.join(TEX, tex))
        assert '../textures/qr_branch_left.png' in s
        s = s.replace('../textures/qr_branch_left.png', f'../textures/{tex}', 1)
    if 'speed' in cfg:
        assert '../textures/sign_speed_20.png' in s
        s = s.replace('../textures/sign_speed_20.png', f'../textures/sign_speed_{cfg["speed"]}.png', 1)
    for m in cfg.get('remove', []):
        s = _remove(s, m)
    for m, spec in cfg.get('sizes', {}).items():
        s = _edit(s, m, lambda b, spec=spec: _resize(b, spec))
    for m, (x, y) in cfg.get('moves', {}).items():
        s = _edit(s, m, lambda b, x=x, y=y: _move_blk(b, x, y))
    for m, c in cfg.get('colors', {}).items():
        s = _edit(s, m, lambda b, c=c: _set_diffuse(b, c))
    # payload and pedestal
    if 'payload' in cfg or 'ped_h' in cfg:
        px, py = cfg.get('payload', (35.0, 0.0))
        h = cfg.get('ped_h', 0.33)
        s = _edit(s, 'payload_pedestal', lambda b: _resize(_move_blk(b, px, py), ('cyl', 0.05, h)))
        s = _edit(s, 'payload_object', lambda b: _setz(_move_blk(b, px, py), h + 0.06))
    # extra payload objects (needs multi-pick: the mission code picks only the first one)
    extra_pl = ''
    for k, o in enumerate(cfg.get('payloads', []), start=2):
        h = cfg.get('ped_h', 0.33)
        extra_pl += _static_model(f'payload_pedestal_{k}', 'cyl', o['x'], o['y'], (0.2, 0.2, 0.2), r=0.05, h=h)
        g = (f'<box><size>{o["size"][0]:.3f} {o["size"][1]:.3f} {o["size"][2]:.3f}</size></box>' if o['kind'] == 'box' else
             f'<cylinder><radius>{o["r"]:.3f}</radius><length>{o["h"]:.3f}</length></cylinder>')
        oh = o['size'][2] if o['kind'] == 'box' else o['h']
        extra_pl += (f'    <model name="payload_object_{k}">\n      <pose>{o["x"]:.3f} {o["y"]:.3f} {h + oh / 2:.3f} 0 0 0</pose>\n      <link name="link">\n'
                     f'        <inertial><mass>0.15</mass><inertia><ixx>0.0002</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0002</iyy><iyz>0</iyz><izz>0.0002</izz></inertia></inertial>\n'
                     f'        <collision name="c"><geometry>{g}</geometry></collision>\n'
                     f'        <visual name="v"><geometry>{g}</geometry><material><ambient>{_rgb(o.get("color", (0.9, 0.1, 0.1)))}</ambient><diffuse>{_rgb(o.get("color", (0.9, 0.1, 0.1)))}</diffuse></material></visual>\n      </link>\n    </model>\n')
    # first mover
    d = cfg.get('dyn')
    if d and 'dynamic_obstacle' not in cfg.get('remove', []):
        def fn(b):
            x, y0, y1 = d.get('x', 20.0), d.get('y0', -10.0), d.get('y1', -13.2)   # L8 straight (user 2026-12-04: movers on straights)
            b = _mover(b, 'dynamic_obstacle', x, y0, x, y1, d.get('force', 25.0), d.get('r', 0.25), d.get('h', 0.8), d.get('color'))
            return b
        s = _edit(s, 'dynamic_obstacle', fn)
    d2 = cfg.get('dyn2')
    extra = extra_pl
    if d2:
        extra += '    ' + _mover(base_mover, 'dynamic_obstacle_2', d2['x0'], d2['y0'], d2['x1'], d2['y1'], d2.get('force', 12.0), d2.get('r', 0.25), d2.get('h', 0.8), d2.get('color')).strip() + '\n'
    for a in cfg.get('add', []):
        extra += _static_model(a['name'], a['kind'], a['x'], a['y'], a['color'], r=a.get('r'), h=a.get('h'), size=a.get('size'))
    if extra:
        k = s.rindex('</world>')
        s = s[:k] + extra + s[k:]
    # bridge, ramp, tunnel widths
    if 'bridge_w' in cfg:
        w = cfg['bridge_w']
        def br(b):
            b = b.replace('3.0 1.2 0.15', f'3.0 {w:.3f} 0.15').replace('0.8 1.2 0.06', f'0.8 {w:.3f} 0.06')
            return b.replace('<pose>0 0.65 0.11', f'<pose>0 {w / 2 + 0.05:.3f} 0.11').replace('<pose>0 -0.65 0.11', f'<pose>0 {-w / 2 - 0.05:.3f} 0.11')
        s = _edit(s, 'narrow_bridge', br)
    if 'ramp_w' in cfg:
        for m in ('ramp_up', 'ramp_plateau', 'ramp_down'):
            s = _edit(s, m, lambda b: b.replace(' 1.5 0.08', f' {cfg["ramp_w"]:.3f} 0.08'))
    if 'tunnel_w' in cfg:
        w = cfg['tunnel_w']
        s = _edit(s, 'tunnel_wall_left', lambda b: b.replace('26.5 -1.915', f'26.5 {-2.6 + w / 2 + 0.075:.4f}'))
        s = _edit(s, 'tunnel_wall_right', lambda b: b.replace('26.5 -3.285', f'26.5 {-2.6 - w / 2 - 0.075:.4f}'))
        s = _edit(s, 'tunnel_roof', lambda b: b.replace('4.6 1.52 0.1', f'4.6 {w + 0.3:.3f} 0.1'))
    # lanes and ground
    lanes = cfg.get('lanes') or {}
    for name, style in _expand_lanes(lanes).items():
        leg = next(l for l in LANES if l.name == name)
        s = _replace_block(s, LANE_MODEL[name], lane_model_sdf(name, leg, style))
    if 'ground' in lanes:
        g = lanes['ground']
        def gr(b):
            b = re.sub(r'<ambient>[^<]*</ambient>', f'<ambient>{_rgb([0.86 * v for v in g])}</ambient>', b)
            return re.sub(r'<diffuse>[^<]*</diffuse>', f'<diffuse>{_rgb(g)}</diffuse>', b)
        s = _edit(s, 'ground_plane', gr)
    return s


# ----------------------------------------------------------------------------- parse
def _pose(txt):
    v = [float(t) for t in (txt or '0 0 0 0 0 0').split()]
    return v + [0.0] * (6 - len(v))


def lane_rects(root):
    """Visual boxes of the lane models: {lane: {'carpet': [rect], 'tape': [rect]}} rect = (cx, cy, yaw, L, W, rgb)."""
    inv = {v: k for k, v in LANE_MODEL.items()}
    out = {n: {'carpet': [], 'tape': []} for n in LANE_NAMES}
    for model in root.iter('model'):
        lane = inv.get(model.get('name'))
        if lane is None:
            continue
        mp = _pose(model.findtext('pose'))
        for link in model.findall('link'):
            for vis in link.findall('visual'):
                vp = _pose(vis.findtext('pose'))
                box = vis.find('geometry/box')
                if box is None:
                    continue
                L, W, _ = [float(v) for v in box.findtext('size').split()]
                c, s = math.cos(mp[5]), math.sin(mp[5])
                cx, cy = mp[0] + c * vp[0] - s * vp[1], mp[1] + s * vp[0] + c * vp[1]
                rgb = tuple(float(v) for v in (vis.findtext('material/diffuse') or '0 0 0 1').split()[:3])
                kind = 'carpet' if vis.get('name').startswith('carpet') else 'tape'
                out[lane][kind].append((cx, cy, mp[5] + vp[5], L, W, rgb))
    return out


def _rect_dist(px, py, r):
    cx, cy, yaw, L, W, _ = r
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - cx, py - cy
    lx, ly = abs(c * dx + s * dy) - L / 2, abs(-s * dx + c * dy) - W / 2
    return math.hypot(max(lx, 0), max(ly, 0)) if (lx > 0 or ly > 0) else 0.0


class _Grid:
    def __init__(self, rects, cell=1.0):
        self.cell, self.d = cell, {}
        for r in rects:
            reach = (r[3] + r[4]) / 2 + 0.2
            for gx in range(int((r[0] - reach) // cell), int((r[0] + reach) // cell) + 1):
                for gy in range(int((r[1] - reach) // cell), int((r[1] + reach) // cell) + 1):
                    self.d.setdefault((gx, gy), []).append(r)

    def near(self, x, y):
        return self.d.get((int(x // self.cell), int(y // self.cell)), [])

    def dist(self, x, y):
        best = 9.0
        for r in self.near(x, y):
            best = min(best, _rect_dist(x, y, r))
            if best == 0.0:
                break
        return best


def coverage(rects):
    """Per lane: longest stretch (m) of the lane centre line with no marking, sampled every 0.1 m.
    A point is marked when a carpet box covers it, or when a tape box lies within 0.06 m of BOTH tape offset points (no carpet)."""
    carpets = _Grid([r for n in LANE_NAMES for r in rects[n]['carpet']])
    tapes = _Grid([r for n in LANE_NAMES for r in rects[n]['tape']])
    out = {}
    for leg in LANES:
        pts = leg.pts
        worst = run = 0.0
        for (x0, y0, h0), (x1, y1, h1) in zip(pts, pts[1:]):
            ln = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(ln / 0.1))
            for k in range(n):
                t = k / n
                x, y, h = x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, h0 + math.remainder(h1 - h0, 2 * math.pi) * t
                if carpets.dist(x, y) == 0.0:
                    ok = True
                else:
                    lx, ly = x - HL * math.sin(h), y + HL * math.cos(h)
                    rx, ry = x + HL * math.sin(h), y - HL * math.cos(h)
                    ok = tapes.dist(lx, ly) < 0.06 and tapes.dist(rx, ry) < 0.06
                if ok:
                    run = 0.0
                else:
                    run += ln / n
                    worst = max(worst, run)
        out[leg.name] = round(worst, 2)
    return out


def _hue_dist(h, target):
    d = abs(h - target) % 360
    return min(d, 360 - d)


def colour_issue(rgb, allow_red=False):
    """Text of the broken colour rule or ''. Pure red / blue hues (within 20 deg of 0 / 240 deg, saturated) are banned (payload and arrow detectors)."""
    h, sat, val = colorsys.rgb_to_hsv(*rgb)
    hd = h * 360
    if sat >= 0.4 and val >= 0.25:
        if not allow_red and _hue_dist(hd, 0) < 20:
            return f'red hue {hd:.0f} deg'
        if _hue_dist(hd, 240) < 25:
            return f'blue hue {hd:.0f} deg'
    return ''


def colour_note(rgb):
    h, sat, val = colorsys.rgb_to_hsv(*rgb)
    hd = h * 360
    if sat >= 0.4 and val >= 0.25:
        if _hue_dist(hd, 0) < 45:
            return f'reddish, {_hue_dist(hd, 0):.0f} deg from red'
        if _hue_dist(hd, 240) < 45:
            return f'bluish, {_hue_dist(hd, 240):.0f} deg from blue'
    return ''


def lum(c):
    return 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2]


# ----------------------------------------------------------------------------- geometry of objects
def model_hulls(world):
    models = {}
    for n, h in pam.footprints(world):
        if n == 'ground_plane' or n in LANE_MODEL.values() or n.startswith('traffic_signal_light'):
            continue
        models.setdefault(n, []).extend(h)
    return {n: pam.hull(p) for n, p in models.items()}


def _seg_d(P, A, B):
    """Distance of points P (n,2) to segments A-B (m,2): (n,m)."""
    ab = B - A
    t = np.clip(((P[:, None, :] - A[None]) * ab[None]).sum(-1) / np.maximum((ab * ab).sum(-1), 1e-12)[None], 0, 1)
    c = A[None] + t[..., None] * ab[None]
    return np.linalg.norm(P[:, None, :] - c, axis=-1)


def hull_to_line(hull, line):
    """Distance (m) between a convex hull polygon and a densified polyline (0 when it passes through the polygon)."""
    H = np.array(hull)
    lo, hi = H.min(0) - 1.5, H.max(0) + 1.5
    m = (line[:, 0] > lo[0]) & (line[:, 0] < hi[0]) & (line[:, 1] > lo[1]) & (line[:, 1] < hi[1])
    if not m.any():
        return 9.0
    Q = line[m]
    A, B = H, np.roll(H, -1, axis=0)
    d = _seg_d(Q, A, B).min(1)
    cr = ((B - A)[None, :, 0] * (Q[:, None, 1] - A[None, :, 1]) - (B - A)[None, :, 1] * (Q[:, None, 0] - A[None, :, 0]))
    inside = (cr >= -1e-9).all(1) | (cr <= 1e-9).all(1)
    d = np.where(inside, 0.0, d)
    return float(d.min())


def hull_to_hull(h1, h2):
    def edges(h):
        pts = []
        for (x0, y0), (x1, y1) in zip(h, h[1:] + h[:1]):
            pts += [(x0 + (x1 - x0) * k / 10, y0 + (y1 - y0) * k / 10) for k in range(10)]
        return np.array(pts)
    P1, P2 = edges(h1), edges(h2)
    d = float(np.linalg.norm(P1[:, None] - P2[None], axis=-1).min())
    for a, b in ((h1, h2), (h2, h1)):
        A = np.array(b)
        B = np.roll(A, -1, axis=0)
        P = np.array([(x, y) for x, y in a])
        cr = ((B - A)[None, :, 0] * (P[:, None, 1] - A[None, :, 1]) - (B - A)[None, :, 1] * (P[:, None, 0] - A[None, :, 0]))
        if ((cr >= -1e-9).all(1) | (cr <= 1e-9).all(1)).any():
            return 0.0
    return d


def circle_hull(x, y, r, n=16):
    return pam.hull([(x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n)) for k in range(n)])


def movers(root):
    """{name: dict(r, h, force, wp[(x,y)...], hull (swept capsule), color)}"""
    out = {}
    for model in root.iter('model'):
        n = model.get('name')
        if not n.startswith('dynamic_obstacle'):
            continue
        wp = [tuple(float(v) for v in w.text.split()) for w in model.iter('waypoint')]
        cyl = model.find('link/collision/geometry/cylinder')
        r, h = float(cyl.findtext('radius')), float(cyl.findtext('length'))
        pts = []
        for x, y in wp:
            pts += circle_hull(x, y, r)
        rgb = tuple(float(v) for v in model.findtext('link/visual/material/diffuse').split()[:3])
        out[n] = dict(r=r, h=h, force=float(model.findtext('.//force')), wp=wp, hull=pam.hull(pts), color=rgb)
    return out


def shapes(root):
    """{model: dict(kind, r, h) | dict(kind='box', size)} from the first collision, and the first visual diffuse."""
    out = {}
    for model in root.iter('model'):
        n = model.get('name')
        col = model.find('link/collision/geometry')
        if col is None:
            continue
        rgb = model.findtext('link/visual/material/diffuse')
        rgb = tuple(float(v) for v in rgb.split()[:3]) if rgb else None
        if col.find('cylinder') is not None:
            out[n] = dict(kind='cyl', r=float(col.findtext('cylinder/radius')), h=float(col.findtext('cylinder/length')), color=rgb)
        elif col.find('box') is not None:
            out[n] = dict(kind='box', size=[float(v) for v in col.findtext('box/size').split()], color=rgb)
    return out


def decode_qr(path):
    import cv2
    img = cv2.imread(path)
    if img is None:
        return '?'
    txt, _, _ = cv2.QRCodeDetector().detectAndDecode(img)
    return txt or ''


# ----------------------------------------------------------------------------- the check
SIZE_LIMITS = {   # prefix: (r_min, r_max, h_min, h_max) for cylinders; ('box', edge_min, edge_max, h_min, h_max)
    'cone': ('cyl', 0.12, 0.18, 0.50, 0.70), 'barrel': ('cyl', 0.25, 0.35, 0.80, 1.10),
    'crate': ('box', 0.50, 0.80, 0.50, 0.80), 'extra_box': ('box', 0.30, 0.80, 0.30, 0.80),
    'extra_cone': ('cyl', 0.12, 0.18, 0.50, 0.70), 'extra_barrel': ('cyl', 0.25, 0.35, 0.80, 1.10),
}
PASS_GAP = 1.0            # m clear beside an object inside a lane
WP_KEEPOUT = 0.7          # path envs: static extras stay this far (hull to point) from every waypoint (0.60 m footprint radius + 0.07 m margin)
PAYLOAD_STRIP = np.array([(35.0 + 1.6 * k / 40, 0.0) for k in range(41)])    # payload pedestal to the end of L6 (36.6, 0.0)
_WPS = []


def path_waypoints():
    """[(x, y, text)] of the default waypoint table and both decision branches (read from task_state_machine_node.py)."""
    if not _WPS:
        src = open(os.path.join(ROOT, 'src', 'igvc_planning', 'igvc_planning', 'task_state_machine_node.py')).read()
        for start in ('self.waypoints = [\n', 'self.branch_left_waypoints = [\n', 'self.branch_right_waypoints = [\n'):
            i = src.index(start); j = src.index(']', i)
            _WPS.extend((float(a), float(b), d) for a, b, d in re.findall(r'\(\s*(-?[\d.]+),\s*(-?[\d.]+),\s*"([^"]*)"\)', src[i:j]))
    return _WPS
INTENDED = re.compile(r'^(cone_|barrel_|crate_|speed_limit_sign|stop_sign|dynamic_obstacle)')
NOT_LANE_RULES = re.compile(r'^(narrow_bridge|ramp_|tunnel_|payload_object|ground_plane)')
_BASE = {}


def base_data():
    if not _BASE:
        root = ET.parse(ARENA).getroot()
        _BASE.update(hulls=model_hulls(ARENA), movers=movers(root), shapes=shapes(root), root=root)
    return _BASE


def _cen(h):
    return np.mean([p[0] for p in h]), np.mean([p[1] for p in h])


def _area(h):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(h, h[1:] + h[:1]))) / 2


def lane_dists(hull, skip=()):
    """{lane: (centre dist, left tape edge dist, right tape edge dist)}; tape edge dist = hull to tape centre line - tape half width."""
    out = {}
    for n in LANE_NAMES:
        if n in skip:
            continue
        ll = LANE_LINES[n]
        out[n] = (hull_to_line(hull, ll['c']), hull_to_line(hull, ll['l']) - TAPE_HALF, hull_to_line(hull, ll['r']) - TAPE_HALF)
    return out


def bridge_tunnel_ramp(root):
    out = {}
    for model in root.iter('model'):
        n = model.get('name')
        if n == 'narrow_bridge':
            for link in model.findall('link'):
                if link.get('name') == 'curb_left':
                    yl = _pose(link.findtext('pose'))[1]
                if link.get('name') == 'curb_right':
                    yr = _pose(link.findtext('pose'))[1]
            out['bridge_clear'] = round((yl - yr) - 0.1, 3)
        elif n in ('ramp_up', 'ramp_plateau', 'ramp_down'):
            out.setdefault('ramp_w', []).append(float(model.findtext('link/collision/geometry/box/size').split()[1]))
        elif n == 'tunnel_wall_left':
            ytl = _pose(model.findtext('pose'))[1]
        elif n == 'tunnel_wall_right':
            ytr = _pose(model.findtext('pose'))[1]
    out['tunnel_clear'] = round((ytl - ytr) - 0.15, 3)
    return out


def check_variant(world, cfg, text=None):
    """Static rules for one built variant. Returns dict(rows=[(object, dc, tape_edge, note)], errors=[...], style=..., ...)."""
    B = base_data()
    root = ET.parse(world).getroot()
    text = text if text is not None else open(world).read()
    hulls, mv, sh = model_hulls(world), movers(root), shapes(root)
    err, rows, changes = [], [], []
    # ---- what changed
    moved = {}
    for n, h in hulls.items():
        if n not in B['hulls']:
            moved[n] = 'added'
        else:
            c0, c1 = _cen(B['hulls'][n]), _cen(h)
            if math.hypot(c1[0] - c0[0], c1[1] - c0[1]) > 2e-3 or abs(_area(h) - _area(B['hulls'][n])) > 1e-4 * max(1, _area(h)):
                moved[n] = 'changed'
    removed = [n for n in B['hulls'] if n not in hulls and not n.startswith('dynamic_obstacle')]
    # a model whose hull is the same may still be recoloured: colour check below
    mv_changed = {}
    for n, m in mv.items():
        b = B['movers'].get(n)
        if b is None or b['wp'] != m['wp'] or abs(b['r'] - m['r']) > 1e-6 or abs(b['h'] - m['h']) > 1e-6:
            mv_changed[n] = 'added' if b is None else 'path/size'
    mv_removed = [n for n in B['movers'] if n not in mv]
    moved = {n: v for n, v in moved.items() if not n.startswith('dynamic_obstacle')}
    shift_of = {}
    for n in moved:
        if n in B['hulls']:
            c0, c1 = _cen(B['hulls'][n]), _cen(hulls[n])
            shift_of[n] = math.hypot(c1[0] - c0[0], c1[1] - c0[1])
    gx0, gx1, gy0, gy1 = GROUND
    # ---- ground limits for everything that changed
    def in_ground(h):
        return all(gx0 <= x <= gx1 and gy0 <= y <= gy1 for x, y in h)
    others = {n: h for n, h in hulls.items() if not n.startswith('payload_object')}
    def sep_check(n, h, thr_all=0.25):
        worst = (9.0, None)
        for m, h2 in others.items():
            if m == n or (n.startswith('payload_pedestal') and m.startswith('payload_pedestal')):
                continue
            if m.startswith('ramp_') and n.startswith('ramp_') or m.startswith('tunnel_') and n.startswith('tunnel_'):
                continue
            d = hull_to_hull(h, h2)
            b0 = B['hulls'].get(n) and B['hulls'].get(m) and hull_to_hull(B['hulls'][n], B['hulls'][m])
            lim = min(thr_all, b0) if b0 is not None and b0 is not False else thr_all
            if d < lim - 1e-6:
                err.append(f'{n} is {d:.2f} m from {m} (need {lim:.2f})')
            if d < worst[0]:
                worst = (d, m)
        for mn, m in mv.items():
            if mn == n:
                continue
            d = hull_to_hull(h, m['hull'])
            b0 = B['movers'].get(mn)
            lim = min(0.3, hull_to_hull(B['hulls'][n], b0['hull']) if (b0 and n in B['hulls']) else 0.3)
            if d < lim - 1e-6:
                err.append(f'{n} is {d:.2f} m from the patrol of {mn} (need {lim:.2f})')
        return worst
    for n in sorted(moved):
        h = hulls[n]
        note = moved[n] + (f', shift {shift_of[n]:.2f} m' if n in shift_of else '')
        if not in_ground(h):
            err.append(f'{n} outside the ground')
        if NOT_LANE_RULES.match(n) and not n.startswith('payload_pedestal'):
            continue
        ld = lane_dists(h)
        dc = min(v[0] for v in ld.values())
        te = min(min(v[1], v[2]) for v in ld.values())
        sep_check(n, h)
        if te < 0.03:
            err.append(f'{n} covers or touches tape (edge clearance {te:.3f} m)')
        if n.startswith('payload_pedestal'):
            if dc < 1.0:
                err.append(f'payload pedestal only {dc:.2f} m from a lane centre line (need 1.0)')
            if shift_of.get(n, 0) > 0.16 and n == 'payload_pedestal':
                err.append(f'payload moved {shift_of[n]:.2f} m (limit 0.16)')
        elif n.startswith('extra_') and cfg.get('path_env'):
            # path envs only: an extra may stand inside a lane (slalom, gate, chicane) under the same PASS_GAP rule as the intended objects
            for ln, (c, l, r) in ld.items():
                if c < HL - TAPE_HALF - 0.03 and max(l, r) < PASS_GAP:
                    err.append(f'{n} in lane {ln}: clear gap beside it {max(l, r):.2f} m (need {PASS_GAP})')
            for wx, wy, wd in path_waypoints():
                if hull_to_hull(h, circle_hull(wx, wy, 0.01)) < WP_KEEPOUT:
                    err.append(f'{n} is {hull_to_hull(h, circle_hull(wx, wy, 0.01)):.2f} m from waypoint "{wd[:24]}" (need {WP_KEEPOUT})')
            if 'payload_pedestal' in hulls:
                if hull_to_hull(h, hulls['payload_pedestal']) < 1.0 or hull_to_line(h, PAYLOAD_STRIP) < 1.0:
                    err.append(f'{n} is closer than 1.0 m to the payload pedestal or its approach strip')
        elif n.startswith('extra_'):
            if dc < HL + TAPE_HALF + 0.10:
                err.append(f'{n} is {dc:.2f} m from a lane centre line (distractors need {HL + TAPE_HALF + 0.10:.2f})')
        else:
            if shift_of.get(n, 0) > 0.61:
                err.append(f'{n} moved {shift_of[n]:.2f} m (limit 0.6)')
            for ln, (c, l, r) in ld.items():
                if c < HL - TAPE_HALF - 0.03 and max(l, r) < PASS_GAP:
                    err.append(f'{n} in lane {ln}: clear gap beside it {max(l, r):.2f} m (need {PASS_GAP})')
        rows.append((n, dc, te, note))
    if cfg.get('path_env'):
        # any two objects inside the same lane, at least one of them an extra, must leave a PASS_GAP between their hulls (a gate or slalom partner
        # must not count as free room)
        inl = {}
        for n, h in hulls.items():
            if NOT_LANE_RULES.match(n) or n.startswith(('payload_', 'dynamic_obstacle', 'course_', 'carpet_', 'twotape_')):
                continue
            for ln, (c, l, r) in lane_dists(h).items():
                if c < HL - TAPE_HALF - 0.03:
                    inl.setdefault(ln, []).append((n, h))
        for ln, objs in inl.items():
            for a in range(len(objs)):
                for b in range(a + 1, len(objs)):
                    if (objs[a][0].startswith('extra_') or objs[b][0].startswith('extra_')) and hull_to_hull(objs[a][1], objs[b][1]) < PASS_GAP - 1e-6:
                        err.append(f'lane {ln}: {objs[a][0]} and {objs[b][0]} are {hull_to_hull(objs[a][1], objs[b][1]):.2f} m apart (need {PASS_GAP})')
    # ---- movers
    for n in sorted(mv_changed):
        m = mv[n]
        x_ok = all(19.0 <= x <= 21.0 for x, _ in m['wp']) if n == 'dynamic_obstacle' else True
        if not x_ok:
            err.append(f'{n} patrol x outside 19.0..21.0 (L8 straight)')
        if not (0.20 <= m['r'] <= 0.30 and 0.6 <= m['h'] <= 1.0):
            err.append(f'{n} size r {m["r"]} h {m["h"]} outside 0.20..0.30 / 0.6..1.0')
        if not in_ground(m['hull']):
            err.append(f'{n} outside the ground')
        skip = ('L8',) if n == 'dynamic_obstacle' else ()
        if cfg.get('path_env') and n == 'dynamic_obstacle_2':
            skip = tuple(cfg['dyn2'].get('cross', ()))       # path envs: the slow mover may cross these lanes (a bend)
        ld = lane_dists(m['hull'], skip=skip)
        dc = min(v[0] for v in ld.values())
        te = min(min(v[1], v[2]) for v in ld.values())
        if te < 0.03:
            err.append(f'{n} swept path covers tape of another lane ({te:.3f} m)')
        if n != 'dynamic_obstacle':
            if dc < HL + TAPE_HALF + 0.10:
                err.append(f'{n} patrol {dc:.2f} m from a lane centre line (need {HL + TAPE_HALF + 0.10:.2f})')
            if m['force'] > 16.0:
                err.append(f'{n} force {m["force"]} is not slow (limit 16)')
        elif not 10.0 <= m['force'] <= 45.0:
            err.append(f'{n} force {m["force"]} outside 10..45')
        sep_check(n, m['hull'], 0.3)
        rows.append((n, dc, te, mv_changed[n] + f', force {m["force"]:.0f}, r {m["r"]}'))
    # ---- sizes and colours of everything that changed or was added
    for n in sorted(set(moved) | set(mv_changed)):
        s0 = sh.get(n)
        if s0 is None and n in mv:
            continue
        pref = next((p for p in SIZE_LIMITS if n.startswith(p)), None)
        if pref and s0 and n in sh and (n not in B['shapes'] or B['shapes'][n] != s0):
            lim = SIZE_LIMITS[pref]
            if lim[0] == 'cyl' and s0['kind'] == 'cyl':
                if not (lim[1] <= s0['r'] <= lim[2] and lim[3] <= s0['h'] <= lim[4]):
                    err.append(f'{n} size r {s0["r"]} h {s0["h"]} outside the limits')
            elif lim[0] == 'box' and s0['kind'] == 'box':
                sx, sy, sz = s0['size']
                if not (lim[1] <= min(sx, sy) and max(sx, sy) <= lim[2] and lim[3] <= sz <= lim[4]):
                    err.append(f'{n} size {sx}x{sy}x{sz} outside the limits')
    for n, s0 in sh.items():
        b = B['shapes'].get(n)
        if s0['color'] and (b is None or b['color'] != s0['color']):
            if n == 'payload_object':
                if not cfg.get('needs_shape_detector'):
                    err.append('payload colour changed')
                    continue
            if n in ('traffic_signal', 'speed_limit_sign') or n.startswith('sign_'):
                err.append(f'{n} colour changed')
            issue = colour_issue(s0['color'], allow_red=n.startswith('payload_object'))
            if issue:
                err.append(f'{n} colour {s0["color"]}: {issue}')
    for n, m in mv.items():
        b = B['movers'].get(n)
        if b is None or b['color'] != m['color']:
            issue = colour_issue(m['color'])
            if issue:
                err.append(f'{n} colour {m["color"]}: {issue}')
    if 'payload' in cfg and 'ped_h' in cfg and not 0.31 <= cfg['ped_h'] <= 0.35:
        err.append('pedestal height outside 0.31..0.35')
    pedh = sh.get('payload_pedestal', {}).get('h')
    if pedh is not None and not 0.31 <= pedh <= 0.35:
        err.append(f'pedestal height {pedh} outside 0.31..0.35')
    # ---- extra payload objects: size 5..8 cm across, pedestals 0.25..0.40 m apart, shapes differ
    pl = sorted(n for n in hulls if n.startswith('payload_pedestal'))
    if len(pl) > 1:
        cs = {n: _cen(hulls[n]) for n in pl}
        for a in range(len(pl)):
            for b in range(a + 1, len(pl)):
                dd = math.hypot(cs[pl[a]][0] - cs[pl[b]][0], cs[pl[a]][1] - cs[pl[b]][1])
                if not 0.25 <= dd <= 0.40:
                    err.append(f'{pl[a]} and {pl[b]} are {dd:.2f} m apart (need 0.25..0.40)')
        shp = set()
        for n, s0 in sh.items():
            if n.startswith('payload_object'):
                across = 2 * s0['r'] if s0['kind'] == 'cyl' else max(s0['size'][:2])
                if not 0.05 <= across <= 0.08:
                    err.append(f'{n} is {across * 100:.0f} cm across (need 5..8 cm)')
                shp.add((s0['kind'], tuple(round(v, 3) for v in ((s0['r'], s0['h']) if s0['kind'] == 'cyl' else s0['size']))))
        if len(shp) < len(pl):
            err.append('payload objects do not all differ in shape / size')
    # ---- bridge, ramp, tunnel
    btr = bridge_tunnel_ramp(root)
    if not 1.05 <= btr['bridge_clear'] <= 1.35:
        err.append(f'bridge clear width {btr["bridge_clear"]} outside 1.05..1.35')
    if not 1.05 <= btr['tunnel_clear'] <= 1.32:
        err.append(f'tunnel clear width {btr["tunnel_clear"]} outside 1.05..1.32')
    if any(not 1.3 <= w <= 1.6 for w in btr['ramp_w']):
        err.append(f'ramp width {btr["ramp_w"]} outside 1.3..1.6')
    # ---- lanes and ground
    rects = lane_rects(root)
    cov = coverage(rects)
    for n, g in cov.items():
        if g > 0.5:
            err.append(f'lane {n}: marking gap {g:.2f} m (limit 0.5)')
    gm = re.search(r'<model name="ground_plane">.*?<diffuse>([^<]*)</diffuse>', text, re.S)
    ground = tuple(float(v) for v in gm.group(1).split()[:3])
    gi = colour_issue(ground)
    if gi:
        err.append(f'ground colour {ground}: {gi}')
    legs = {}
    for n in LANE_NAMES:
        carpets, tapes = rects[n]['carpet'], rects[n]['tape']
        ccol = tuple(round(v, 2) for v in carpets[0][5]) if carpets else None
        sides = {}
        for r in tapes:
            ll = LANE_LINES[n]
            dl = np.linalg.norm(ll['l'] - np.array(r[:2]), axis=1).min()
            dr = np.linalg.norm(ll['r'] - np.array(r[:2]), axis=1).min()
            sides.setdefault('L' if dl < dr else 'R', set()).add(tuple(round(v, 2) for v in r[5]))
        legs[n] = dict(carpet=ccol, tapes={k: sorted(v) for k, v in sides.items()})
        for col in ([ccol] if ccol else []) + [c for v in sides.values() for c in v]:
            iss = colour_issue(col, allow_red=bool(cfg.get('needs_shape_detector')))
            if iss:
                err.append(f'lane {n} colour {col}: {iss}')
        mark = [c for c in ([ccol] if ccol else []) + [c for v in sides.values() for c in v]]
        if n in _expand_lanes(cfg.get('lanes')) and tapes and not carpets and mark:
            if min(abs(lum(c) - lum(ground)) for c in mark) < 0.12:
                err.append(f'lane {n}: tape too close to the ground colour')
        if carpets:
            pass
    # objects on carpet that are not intended obstacles
    for n in moved:
        if n.startswith(('extra_', 'payload_')):
            for ln in LANE_NAMES:
                for r in rects[ln]['carpet']:
                    pass
    notes = set()
    for n, v in legs.items():
        for c in ([v['carpet']] if v['carpet'] else []) + [c for t in v['tapes'].values() for c in t]:
            nt = colour_note(c)
            if nt:
                notes.add(f'{c}: {nt}')
    qr_tex = re.search(r'<model name="decision_signpost">.*?albedo_map>\.\./textures/([^<]*)<', text, re.S).group(1)
    qr_txt = decode_qr(os.path.join(TEX, qr_tex))
    speed = re.search(r'sign_speed_(\d+)\.png', text).group(1)
    return dict(rows=rows, errors=err, changed=sorted(moved) + sorted(mv_changed), removed=removed + mv_removed, legs=legs, coverage=cov,
                ground=ground, qr=qr_txt, speed=int(speed), notes=sorted(notes), btr=btr, rects=rects, hulls=hulls, movers=mv)
