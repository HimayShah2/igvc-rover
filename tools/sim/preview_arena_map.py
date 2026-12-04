#!/usr/bin/env python3
"""Top-down preview and static clearance check of the arena world (no simulator needed).

Parses igvc_arena.sdf (box / cylinder visuals, model + link + visual poses), draws the ground extent, every footprint, the tape lines of
tools/sim/gen_course_tape.py, the default S9 waypoints (read from task_state_machine_node.py) and the mover patrol line, and prints:
  - station models whose footprint lies inside a lane (between the two tapes) or touches a tape,
  - tape crossings between different legs,
  - the distance of every waypoint from the nearest lane centre line.
Usage: preview_arena_map.py [out.png] [--no-plot]
"""
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import gen_course_tape as gct  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
WORLD = os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
SM_SRC = os.path.join(ROOT, 'src', 'igvc_planning', 'igvc_planning', 'task_state_machine_node.py')
WP_RE = re.compile(r'\(\s*(-?[\d.]+)\s*,\s*(-?[\d.]+)\s*,\s*"([^"]+)"\s*\)')
SKIP = re.compile(r'^(ground_plane|course_tape_.*|carpet_.*|twotape_.*|traffic_signal_light_.*)$')


def _pose(txt):
    v = [float(t) for t in (txt or '0 0 0 0 0 0').split()]
    return v + [0.0] * (6 - len(v))


def _rot(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _tf(parent, child):
    """parent, child = (R 3x3, t 3) -> composed."""
    return parent[0] @ child[0], parent[0] @ child[1] + parent[1]


def _as_tf(p):
    return _rot(p[3], p[4], p[5]), np.array(p[:3])


def hull(points):
    pts = sorted(set((round(x, 6), round(y, 6)) for x, y in points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def footprints(world=WORLD):
    """[(model name, convex hull of the 2D footprint)] for every box / cylinder visual."""
    out = []
    root = ET.parse(world).getroot()
    for model in root.iter('model'):
        name = model.get('name')
        mt = _as_tf(_pose(model.findtext('pose')))
        for link in model.findall('link'):
            lt = _tf(mt, _as_tf(_pose(link.findtext('pose'))))
            for vis in link.findall('visual'):
                vt = _tf(lt, _as_tf(_pose(vis.findtext('pose'))))
                g = vis.find('geometry')
                if g.find('box') is not None:
                    sx, sy, sz = [float(v) for v in g.findtext('box/size').split()]
                    c = np.array([[a * sx / 2, b * sy / 2, d * sz / 2] for a in (-1, 1) for b in (-1, 1) for d in (-1, 1)])
                elif g.find('cylinder') is not None:
                    r, h = float(g.findtext('cylinder/radius')), float(g.findtext('cylinder/length'))
                    c = np.array([[r * math.cos(t), r * math.sin(t), d * h / 2] for t in np.linspace(0, 2 * math.pi, 16, endpoint=False) for d in (-1, 1)])
                else:
                    continue
                w = (vt[0] @ c.T).T + vt[1]
                out.append((name, hull([(p[0], p[1]) for p in w])))
    return out


def dist_to_polyline(p, poly):
    best = 1e9
    for (x0, y0), (x1, y1) in zip(poly, poly[1:]):
        dx, dy = x1 - x0, y1 - y0
        t = max(0.0, min(1.0, ((p[0] - x0) * dx + (p[1] - y0) * dy) / max(dx * dx + dy * dy, 1e-12)))
        best = min(best, math.hypot(p[0] - x0 - t * dx, p[1] - y0 - t * dy))
    return best


def boundary_samples(poly, n=10):
    pts = []
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        pts += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n)]
    return pts


def seg_intersect(a, b, c, d):
    def o(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return o(a, b, c) * o(a, b, d) < 0 and o(c, d, a) * o(c, d, b) < 0


def read_waypoints():
    src = open(SM_SRC).read()

    def block(start):
        i = src.index(start)
        j = src.index(']', i)
        return [(float(a), float(b), d) for a, b, d in WP_RE.findall(src[i:j])]
    return block('self.waypoints = [\n'), block('self.branch_left_waypoints = [\n'), block('self.branch_right_waypoints = [\n')


def analysis():
    lines = []
    fps = [(n, h) for n, h in footprints() if not SKIP.match(n)]
    models = {}
    for n, h in fps:
        models.setdefault(n, []).extend(h)
    lines.append('--- station models vs lanes (lane = within 0.88 m of a centre line) ---')
    for n in sorted(models):
        pts = models[n]
        h = hull(pts)
        cx, cy = np.mean([p[0] for p in h]), np.mean([p[1] for p in h])
        samples = boundary_samples(h) + [(cx, cy)]
        for leg in gct.LEGS:
            cl = gct.leg_polyline(leg)
            dmin = min(dist_to_polyline(s, cl) for s in samples)
            dcen = dist_to_polyline((cx, cy), cl)
            if dmin > gct.HALF_LANE + 0.3:
                continue
            # the lane region only counts away from the ends of a leg (the end caps are open)
            if dmin < gct.HALF_LANE - 0.05:
                state = 'INSIDE the lane' if dcen < gct.HALF_LANE else 'overlaps the lane edge / tape'
            elif dmin < gct.HALF_LANE + 0.05:
                state = 'touches a tape'
            else:
                state = f'near miss, {dmin - gct.HALF_LANE:.2f} m outside the tape'
            lines.append(f'  {n:24s} ({cx:6.2f},{cy:6.2f})  leg {leg.name:8s} centre-line dist min {dmin:.2f} / centre {dcen:.2f}  -> {state}')
    lines.append('--- tape crossings between different legs ---')
    tapes = []
    for leg in gct.LEGS:
        left, right = gct.tape_polylines(leg)
        tapes += [(leg.name, 'L', left), (leg.name, 'R', right)]
    found = {}
    for i, (na, sa, pa) in enumerate(tapes):
        for nb, sb, pb in tapes[i + 1:]:
            if na == nb:
                continue
            for a, b in zip(pa, pa[1:]):
                for c, d in zip(pb, pb[1:]):
                    if seg_intersect(a, b, c, d):
                        found.setdefault((na, sa, nb, sb), []).append(((a[0] + b[0]) / 2, (a[1] + b[1]) / 2))
    for k, v in sorted(found.items()):
        lines.append(f'  {k[0]} {k[1]} x {k[2]} {k[3]}: {len(v)} crossing(s), first near ({v[0][0]:.2f}, {v[0][1]:.2f})')
    if not found:
        lines.append('  none')
    lines.append('--- existing tape models vs generated tape (carpet_*, twotape_*) ---')
    return lines


def waypoint_report():
    wps, left, right = read_waypoints()
    lines = ['--- waypoint distance to the nearest lane centre line (m) ---']
    cls = [gct.leg_polyline(l) for l in gct.LEGS]
    ext = {'carpet_straight_1': [(-0.2, 0.0), (6.2, 0.0)], 'carpet_turn_left': [(6.0, 0.0), (12.5, 3.2)], 'twotape_straight_1': [(12.4, 3.2), (15.6, 3.2)]}
    for label, lst in (('main', wps), ('left', left), ('right', right)):
        for k, (x, y, d) in enumerate(lst):
            dd = min([dist_to_polyline((x, y), c) for c in cls] + [dist_to_polyline((x, y), c) for c in ext.values()])
            flag = '' if dd < 0.4 else '   <-- off the centre line'
            lines.append(f'  {label:5s}{k:2d} ({x:6.2f},{y:6.2f}) {dd:.2f}  {d[:40]}{flag}')
    return lines


def plot(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Rectangle
    fig, ax = plt.subplots(figsize=(26, 12.5), dpi=80)
    ax.add_patch(Rectangle((-8.5, -15), 62, 26, fc='#dff0d8', ec='k', lw=1.5, label='ground x -8.5..53.5, y -15..11'))
    for n, h in footprints():
        if n == 'ground_plane':
            continue
        if re.match(r'^(course_tape_.*)$', n):
            continue
        col = '#c8c8c8'
        if n.startswith(('carpet', 'twotape')):
            col = '#8a8a9a'
        ax.add_patch(Polygon(h, closed=True, fc=col, ec='#555555', lw=0.6, alpha=0.8))
    for leg in gct.LEGS:
        left, right = gct.tape_polylines(leg)
        ax.plot(*zip(*left), color='#e6b800', lw=1.6)
        ax.plot(*zip(*right), color='#9a9a9a', lw=1.6)
        ax.plot(*zip(*gct.leg_polyline(leg)), color='#444444', lw=0.5, ls=':')
        mid = leg.pts[len(leg.pts) // 2]
        ax.text(mid[0], mid[1], leg.name, fontsize=9, color='#000099', ha='center')
    ax.plot([20.0, 20.0], [-10.0, -13.4], color='m', lw=3, label='mover patrol x 20.0, y -10.0..-13.4 (L8 straight)')
    wps, left, right = read_waypoints()
    for k, (x, y, d) in enumerate(wps, 1):
        ax.plot(x, y, 'o', color='#d62728', ms=6)
        ax.annotate(str(k), (x, y), xytext=(3, 3), textcoords='offset points', fontsize=10, color='#d62728', weight='bold')
    for lst, c, t in ((left, '#1f77b4', 'L'), (right, '#2ca02c', 'R')):
        for k, (x, y, d) in enumerate(lst, 1):
            ax.plot(x, y, 's', color=c, ms=5)
            ax.annotate(f'{t}{k}', (x, y), xytext=(3, -10), textcoords='offset points', fontsize=9, color=c, weight='bold')
    for n, h in footprints():
        if not SKIP.match(n) and n not in ('start_gate_left', 'start_gate_right'):
            cx, cy = np.mean([p[0] for p in h]), np.mean([p[1] for p in h])
            if n in ('payload_pedestal', 'stop_sign', 'traffic_signal', 'decision_signpost', 'checkpoint_04', 'branch_divider', 'crate_1', 'barrel_1',
                     'narrow_bridge', 'tunnel_roof', 'speed_limit_sign', 'slick_tile_zone', 'rough_patch', 'underpass', 'cone_1', 'cone_2'):
                ax.annotate(n, (cx, cy), fontsize=7, color='#333333', xytext=(2, -8), textcoords='offset points')
    ax.plot([], [], 'o', color='#d62728', label='main waypoints (numbered in table order)')
    ax.plot([], [], 's', color='#1f77b4', label='left branch L1..')
    ax.plot([], [], 's', color='#2ca02c', label='right branch R1..')
    ax.plot([], [], color='#e6b800', label='yellow tape (left of travel)')
    ax.plot([], [], color='#9a9a9a', label='white tape (right of travel)')
    ax.set_aspect('equal')
    ax.set_xlim(-9, 54)
    ax.set_ylim(-15.5, 11.5)
    ax.set_xticks(range(-8, 54, 4))
    ax.set_yticks(range(-14, 12, 2))
    ax.grid(True, lw=0.3)
    ax.legend(loc='lower right', fontsize=9)
    ax.set_title('igvc_arena.sdf top view: footprints, course tape (generated), S9 waypoints (white tape drawn grey)')
    fig.tight_layout()
    fig.savefig(out)


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    for ln in analysis() + waypoint_report():
        print(ln)
    if '--no-plot' not in sys.argv:
        out = args[0] if args else '/tmp/claude-1000/arena_map_v2.png'
        os.makedirs(os.path.dirname(out), exist_ok=True)
        plot(out)
        print('wrote', out)
