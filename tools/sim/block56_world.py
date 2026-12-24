#!/usr/bin/env python3
"""Block 5 / 6 test field (2026-12-23, ASSUMED layout, not from a rulebook): a lane that a barrier closes part-way, an alternate branch round
it, and a finish zone back near the start. World name igvc_arena (the harness expects it). World frame = route frame, spawn (0, 0) facing +x.

  python3 tools/sim/block56_world.py [--out DIR]     # writes block56_barrier.sdf, block56_open.sdf, block56_route.yaml, block56_map.yaml,
                                                     # block56_landmarks.yaml into DIR (default src/igvc_simulation/worlds + tools/real/routes)
Layout (m):
  main lane     y -1.0 .. 1.0 (2.0 m), x -1.5 .. 12.5, driven east              Main 1 (2, 0) -> Main 2 (5, 0) -> Main 3 (10, 0) -> Task end (11.2, 0)
  island wall   x 3.0 .. 9.0, y 1.0 .. 1.5, 0.5 m high (physical: the LiDAR sees it)
  north branch  y 1.5 .. 3.5 (centre 2.5): the alternate "North bypass" for Main 2 (Alt N0 (2.3, 0), Alt N1 (2.3, 2.5), Alt N2 (6.0, 2.5), Alt N3 (9.7, 2.5)), rejoins at Main 3
  median wall   x 1.5 .. 10.0, y -1.5 .. -1.0, 0.5 m high
  return lane   y -3.5 .. -1.5 (centre -2.5), driven west: Return 1 (11.4, -1.4), Return 2 (9.0, -2.5), Return 3 (4.0, -2.5)
  BARRIER       x 5.9 .. 6.1 across the main lane y -1.0 .. 1.0, 0.6 m high (block56_barrier.sdf only)
  FINISH zone   x -0.6 .. 1.2, y -3.3 .. -1.7 (1.8 x 1.6 m, yellow tape), target (0.3, -2.5); 3 posts (LiDAR landmarks) at (-1.3, -1.8), (-1.3, -3.3), (2.2, -3.45)
  hard boundary x -1.5 .. 12.5, y -3.6 .. 3.6 (planner boundary_polygon, margin 0.10 m)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
import competition_world as CW  # noqa: E402

ISLAND = (3.0, 1.0, 9.0, 1.5)
MEDIAN = (1.5, -1.5, 10.0, -1.0)
BARRIER = (5.9, -1.0, 6.1, 1.0)
FINISH = (-0.6, -3.3, 1.2, -1.7)
FINISH_TARGET = (0.3, -2.5)
BOUNDARY = (-1.5, -3.6, 12.5, 3.6)
WALL_H, BARRIER_H = 0.5, 0.6
POLES = [(-1.3, -1.8), (-1.3, -3.3), (2.2, -3.45)]       # 0.05 m radius posts round the finish zone: LiDAR landmark (pole mode) for the stop


def _box(name, b, h, rgb):
    x0, y0, x1, y1 = b
    return CW.box(name, (x0 + x1) / 2, (y0 + y1) / 2, h / 2, x1 - x0, y1 - y0, h, rgb)


def _tape(prefix, b):
    x0, y0, x1, y1 = b
    out = ''
    for k, (cx, cy, sx, sy) in enumerate([((x0 + x1) / 2, y0, x1 - x0 + 0.05, 0.05), ((x0 + x1) / 2, y1, x1 - x0 + 0.05, 0.05),
                                          (x0, (y0 + y1) / 2, 0.05, y1 - y0), (x1, (y0 + y1) / 2, 0.05, y1 - y0)]):
        out += (f'    <model name="{prefix}_{k}"><static>true</static><pose>{cx:.4f} {cy:.4f} 0.003 0 0 0</pose><link name="l">'
                f'<visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} 0.006</size></box></geometry>'
                f'<material><ambient>1 0.9 0 1</ambient><diffuse>1 0.9 0 1</diffuse></material></visual></link></model>\n')
    return out


def world(barrier):
    x0, y0, x1, y1 = BOUNDARY
    gx, gy, w, h = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 + 2.0, y1 - y0 + 2.0
    s = CW.HEAD
    s += (f'    <model name="ground_plane"><static>true</static><pose>{gx:.3f} {gy:.3f} 0 0 0 0</pose><link name="link">'
          f'<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{w} {h}</size></plane></geometry><surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>'
          f'<visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{w} {h}</size></plane></geometry><material><ambient>0.3 0.45 0.3 1</ambient><diffuse>0.35 0.55 0.35 1</diffuse></material></visual></link></model>\n')
    s += _box('island_wall', ISLAND, WALL_H, '0.55 0.55 0.6') + _box('median_wall', MEDIAN, WALL_H, '0.55 0.55 0.6')
    if barrier:
        s += _box('barrier_1', BARRIER, BARRIER_H, '0.85 0.15 0.1')
    for k, (px, py) in enumerate(POLES):
        s += (f'    <model name="finish_pole_{k + 1}"><static>true</static><pose>{px} {py} 0.5 0 0 0</pose><link name="l">'
              f'<collision name="c"><geometry><cylinder><radius>0.05</radius><length>1.0</length></cylinder></geometry></collision>'
              f'<visual name="v"><geometry><cylinder><radius>0.05</radius><length>1.0</length></cylinder></geometry><material><ambient>0.9 0.9 0.9 1</ambient><diffuse>0.9 0.9 0.9 1</diffuse></material></visual></link></model>\n')
    s += _tape('tape_finish', FINISH)
    return s + '  </world>\n</sdf>\n'


ROUTE = f'''# Block 5 / 6 test route (tools/sim/block56_world.py, ASSUMED layout). Route frame = odom, rover start (0, 0) facing +x.
# alternates: an alternate replaces main waypoints (alt_for / replaces) and rejoins the main route at `rejoin` (default: the next main waypoint).
# finish_zone: rect [x0, y0, x1, y1] (or corners), target [x, y(, yaw_deg)], via = return route (none = grid route over the map).
waypoints:
  - [2.0, 0.0, "Main 1"]
  - [5.0, 0.0, "Main 2"]
  - [10.0, 0.0, "Main 3"]
  - [11.2, 0.0, "Task end dwell=2"]
alternates:
  - name: North bypass
    alt_for: "Main 2"
    rejoin: "Main 3"
    waypoints:
      - [2.3, 0.0, "Alt N0 back to the gap"]
      - [2.3, 2.5, "Alt N1"]
      - [6.0, 2.5, "Alt N2"]
      - [9.7, 2.5, "Alt N3"]
finish_zone:
  rect: [{FINISH[0]}, {FINISH[1]}, {FINISH[2]}, {FINISH[3]}]
  target: [{FINISH_TARGET[0]}, {FINISH_TARGET[1]}]
  via:
    - [11.4, -1.4, "Return 1"]
    - [9.0, -2.5, "Return 2"]
    - [4.0, -2.5, "Return 3"]
'''


def _rect_segs(b):
    x0, y0, x1, y1 = b
    return [[x0, y0, x1, y0], [x1, y0, x1, y1], [x1, y1, x0, y1], [x0, y1, x0, y0]]     # counter-clockwise, outward normal (dy, -dx)


def map_yaml():
    x0, y0, x1, y1 = BOUNDARY
    segs = _rect_segs(ISLAND) + _rect_segs(MEDIAN)
    out = '# Venue map of the Block 5 / 6 test field (route frame; origin 0, 0). boundary = hard cut; segments = the two walls (soft; LiDAR keeps the veto).\n'
    out += 'origin: [0.0, 0.0]\nboundary:\n' + ''.join(f'  - [{x}, {y}]\n' for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
    out += 'segments:\n' + ''.join(f'  - [{a}, {b}, {c}, {d}]\n' for a, b, c, d in segs)
    return out


def landmarks_yaml():
    segs = _rect_segs(ISLAND) + _rect_segs(MEDIAN)
    return ('# LiDAR landmarks of the Block 5 / 6 test field: the island and median wall faces (counter-clockwise, outward normal). The barrier is NOT a landmark.\n'
            'origin: [0.0, 0.0]\nsegments:\n' + ''.join(f'  - [{a}, {b}, {c}, {d}]\n' for a, b, c, d in segs)
            + 'circles:                      # finish-zone posts, radius 0.05 m\n' + ''.join(f'  - [{x}, {y}, 0.05]\n' for x, y in POLES))


def write(out_world=None, out_route=None):
    ow = out_world or os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds')
    orr = out_route or os.path.join(ROOT, 'tools', 'real', 'routes')
    files = {os.path.join(ow, 'block56_barrier.sdf'): world(True), os.path.join(ow, 'block56_open.sdf'): world(False),
             os.path.join(orr, 'block56_route.yaml'): ROUTE, os.path.join(orr, 'block56_map.yaml'): map_yaml(),
             os.path.join(orr, 'block56_landmarks.yaml'): landmarks_yaml()}
    for p, txt in files.items():
        with open(p, 'w') as f:
            f.write(txt)
    return list(files)


if __name__ == '__main__':
    a = sys.argv[1:]
    d = a[a.index('--out') + 1] if '--out' in a else None
    for p in write(d, d):
        print('wrote', p)
