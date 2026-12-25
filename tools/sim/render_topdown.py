#!/usr/bin/env python3
"""Top-down PNG of a Gazebo world, drawn with matplotlib from the SDF geometry alone (no Gazebo).

  python3 tools/sim/render_topdown.py WORLD.sdf OUT.png [--width 1200]

Draws every box, cylinder and plane visual from above (model pose + visual pose, yaw only), lowest first, in its diffuse colour. The route
comes from the `<!-- route NAME: x,y ... -->` comments of finale_maps.py worlds; other worlds: from <stem>_route.yaml beside the world or in
tools/real/routes. Start = green star, finish = black X (the last point of the main route)."""
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt                       # noqa: E402
from matplotlib.collections import PolyCollection          # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))


def _pose(el):
    p = el.find('pose') if el is not None else None
    v = [float(t) for t in p.text.split()] if p is not None else []
    return v + [0.0] * (6 - len(v))


def _colour(visual):
    d = visual.find('material/diffuse')
    if d is None:
        return (0.6, 0.6, 0.6)
    if visual.find('material/pbr') is not None:            # textured face (sign, QR board)
        return (0.85, 0.1, 0.6)
    return tuple(min(1.0, max(0.0, float(t))) for t in d.text.split()[:3])


def shapes(path):
    """[(top z, [(x, y), ...], rgb, model name)] of every visual."""
    out = []
    for model in ET.parse(path).getroot().iter('model'):
        mx, my, mz, mr, mp, myaw = _pose(model)
        for link in model.findall('link'):
            for vis in link.findall('visual'):
                vx, vy, vz, vr, vp, vyaw = _pose(vis)
                c, s = math.cos(myaw), math.sin(myaw)
                x, y, z, yaw = mx + c * vx - s * vy, my + s * vx + c * vy, mz + vz, myaw + vyaw
                size = vis.find('geometry/box/size')
                cyl, plane = vis.find('geometry/cylinder'), vis.find('geometry/plane/size')
                if size is not None:
                    sx, sy, sz = (float(t) for t in size.text.split())
                    if abs(mp + vp) > 1.2:                 # a thin face stood up (sign): seen from above as its edge
                        sx, sz = 0.06, sx
                    top = z + sz / 2
                elif plane is not None:
                    sx, sy = (float(t) for t in plane.text.split())
                    top = -1.0
                elif cyl is not None:
                    r, h = float(cyl.find('radius').text), float(cyl.find('length').text)
                    if abs(mr) > 1.2:                      # lying cylinder (speed breaker): a flat bar
                        sx, sy, top = 0.35, h, z + r
                    else:
                        pts = [(x + r * math.cos(k / 16 * math.tau), y + r * math.sin(k / 16 * math.tau)) for k in range(16)]
                        out.append((z + h / 2, pts, _colour(vis), model.get('name')))
                        continue
                else:
                    continue
                c, s = math.cos(yaw), math.sin(yaw)
                pts = [(x + c * a - s * b, y + s * a + c * b) for a, b in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
                out.append((top, pts, _colour(vis), model.get('name')))
    return out


def routes(path):
    """{name: [(x, y), ...]}; 'main' first."""
    text = open(path).read()
    found = {m.group(1): [tuple(float(v) for v in p.split(',')) for p in m.group(2).split()]
             for m in re.finditer(r'<!-- route ([\w ]+?):((?: -?[\d.]+,-?[\d.]+)+) -->', text)}
    if found:
        return found
    name = os.path.splitext(os.path.basename(path))[0] + '_route.yaml'
    for d in (os.path.dirname(os.path.abspath(path)), os.path.join(HERE, '..', 'real', 'routes')):
        if os.path.exists(os.path.join(d, name)):
            import yaml
            data = yaml.safe_load(open(os.path.join(d, name)))
            return dict(main=[(0.0, 0.0)] + [(w[0], w[1]) for w in data['waypoints']])
    return {}


def render(world, out, width=1200):
    sh = sorted(shapes(world), key=lambda t: t[0])
    solid = [p for _, pts, _, n in sh if n != 'ground_plane' for p in pts]
    xs, ys = [p[0] for p in solid], [p[1] for p in solid]
    x0, x1, y0, y1 = min(xs) - 0.5, max(xs) + 0.5, min(ys) - 0.5, max(ys) + 0.5
    height = max(300, int(width * (y1 - y0) / (x1 - x0)))
    fig = plt.figure(figsize=(width / 100, height / 100), dpi=100)
    ax = fig.add_axes((0, 0, 1, 1))
    ax.set_facecolor((0.8, 0.8, 0.8))
    ax.add_collection(PolyCollection([pts for _, pts, _, _ in sh], facecolors=[c for _, _, c, _ in sh], edgecolors='none', antialiaseds=True))
    r = routes(world)
    for k, (name, pts) in enumerate(r.items()):
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color='#00d5ff' if name == 'main' else '#ff8c00', lw=1.3,
                ls='-' if name == 'main' else '--', zorder=5)
    if r.get('main'):
        m = r['main']
        ax.plot(*m[0], marker='*', color='#00c000', ms=16, mec='black', zorder=6)
        ax.plot(*m[-1], marker='X', color='black', ms=11, mec='white', zorder=6)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_aspect('equal')
    ax.axis('off')
    ax.text(0.01, 0.99, f'{os.path.basename(world)}  {x1 - x0:.0f} x {y1 - y0:.0f} m', transform=ax.transAxes, va='top', fontsize=9,
            bbox=dict(fc='white', ec='none', alpha=0.85), zorder=7)
    ax.plot([x1 - 6.0, x1 - 1.0], [y0 + 0.6, y0 + 0.6], color='black', lw=3, zorder=7)
    ax.text(x1 - 3.5, y0 + 0.9, '5 m', ha='center', fontsize=9, zorder=7)
    fig.savefig(out, dpi=100)
    plt.close(fig)


if __name__ == '__main__':
    args = sys.argv[1:]
    width = int(args[args.index('--width') + 1]) if '--width' in args else 1200
    if len(args) < 2:
        raise SystemExit(__doc__)
    render(args[0], args[1], width)
