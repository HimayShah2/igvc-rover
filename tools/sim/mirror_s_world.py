#!/usr/bin/env python3
"""Mirror-S course for Gazebo (owner 2026-12-20; world name igvc_arena, as every harness expects). ASSUMED from the owner's drawing, NOT surveyed.

  python3 tools/sim/mirror_s_world.py        # writes src/igvc_simulation/worlds/mirror_s.sdf

World frame = odom frame of tools/real/routes/mirror_s_route.yaml (rover start (0, 0) facing +x). Lane 1.76 m, tape (5 cm yellow, flat) at +-0.88 m from the
centreline, U-turn radius 1.5 m. Three 0.2 m cubes (collidable), a ramp on leg 3 (150 mm; 14 deg slopes because only 1.5 m are free: ASSUMED, steeper than a real
ramp), a 'P' sign at (10, -6). Select it: ros2 launch igvc_simulation simulation.launch.py world_file:=<path>/mirror_s.sdf
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import competition_world as CW   # noqa: E402

OUT = os.path.join(HERE, '..', '..', 'src', 'igvc_simulation', 'worlds', 'mirror_s.sdf')
HW, R = 0.88, 1.5
CUBES = [(2.5, 0.35), (4.0, -0.35), (3.5, -3.3)]       # centres (x, y), 0.2 m cubes
RAMP = dict(x0=3.0, x1=4.5, cy=-6.0, w=1.4, h=0.15, up=0.6, flat=0.3)
SIGN = (10.0, -6.0)


def tape_strip(name, x0, y0, x1, y1):
    L = math.hypot(x1 - x0, y1 - y0) + 0.01
    return (f'    <model name="{name}"><static>true</static><pose>{(x0 + x1) / 2:.4f} {(y0 + y1) / 2:.4f} {CW.TAPE_H / 2:.4f} 0 0 {math.atan2(y1 - y0, x1 - x0):.5f}</pose>'
            f'<link name="l"><visual name="v"><geometry><box><size>{L:.4f} {CW.TAPE_W} {CW.TAPE_H}</size></box></geometry>'
            f'<material><ambient>{CW.TAPE_RGB}</ambient><diffuse>{CW.TAPE_RGB}</diffuse></material></visual></link></model>\n')


def arc(cx, cy, r, a0, a1, step=10):
    n = max(1, int(round(abs(a1 - a0) / step)))
    return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)), cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]


def tape_lines():
    lines = []
    for s in (1.0, -1.0):          # s = +1 left tape of travel, -1 right tape of travel
        lines.append([(-1.0, s * HW), (6.0, s * HW)])
        lines.append(arc(6, -1.5, R + s * HW, 90, -90))              # CW turn: left = outer
        lines.append([(6.0, -3 - s * HW), (1.5, -3 - s * HW)])
        lines.append(arc(1.5, -4.5, R - s * HW, 90, 270))            # CCW turn: left = inner
        lines.append([(1.5, -6 + s * HW), (10.5, -6 + s * HW)])
    return lines


def ramp():
    r = RAMP
    h, up, flat = r['h'], r['up'], r['flat']
    down = (r['x1'] - r['x0']) - up - flat
    t = 0.10
    th, th2 = math.atan2(h, up), math.atan2(h, down)
    x0, x1, cy, w = r['x0'], r['x1'], r['cy'], r['w']
    s = CW.box('ramp_up', x0 + up / 2 + (t / 2) * math.sin(th), cy, h / 2 - (t / 2) * math.cos(th), math.hypot(up, h), w, t, '0.45 0.50 0.60', pitch=-th)
    s += CW.box('ramp_top', x0 + up + flat / 2, cy, h - t / 2, flat, w, t, '0.55 0.60 0.70')
    s += CW.box('ramp_down', x1 - down / 2 - (t / 2) * math.sin(th2), cy, h / 2 - (t / 2) * math.cos(th2), math.hypot(down, h), w, t, '0.45 0.50 0.60', pitch=th2)
    return s


def p_sign():
    sx, sy = SIGN
    # white 0.5 m square board on a pole, black 'P' made of three bars (no texture file needed), facing -x (toward the approaching rover)
    s = (f'    <model name="p_sign"><static>true</static><pose>{sx} {sy} 0 0 0 0</pose><link name="l">'
         f'<collision name="c"><pose>0 0 0.6 0 0 0</pose><geometry><cylinder><radius>0.03</radius><length>1.2</length></cylinder></geometry></collision>'
         f'<visual name="pole"><pose>0 0 0.6 0 0 0</pose><geometry><cylinder><radius>0.03</radius><length>1.2</length></cylinder></geometry><material><diffuse>0.6 0.6 0.6 1</diffuse></material></visual>'
         f'<visual name="board"><pose>-0.04 0 1.0 0 0 0</pose><geometry><box><size>0.02 0.5 0.5</size></box></geometry><material><ambient>0.1 0.3 0.9 1</ambient><diffuse>0.1 0.3 0.9 1</diffuse></material></visual>')
    for nm, y, z, sy_, sz in (('stem', -0.10, 1.0, 0.07, 0.34), ('top', 0.0, 1.135, 0.27, 0.07), ('mid', 0.0, 1.0, 0.27, 0.07), ('bowl', 0.10, 1.07, 0.07, 0.14)):
        s += (f'<visual name="{nm}"><pose>-0.055 {y} {z} 0 0 0</pose><geometry><box><size>0.01 {sy_} {sz}</size></box></geometry>'
              f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material></visual>')
    return s + '</link></model>\n'


def build():
    s = CW.HEAD
    s += ('    <model name="ground_plane"><static>true</static><pose>5 -3 0 0 0 0</pose><link name="link">'
          '<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>20 14</size></plane></geometry><surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>'
          '<visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 14</size></plane></geometry><material><ambient>0.3 0.45 0.3 1</ambient><diffuse>0.35 0.55 0.35 1</diffuse></material></visual></link></model>\n')
    k = 0
    for pl in tape_lines():
        for a, b in zip(pl, pl[1:]):
            s += tape_strip(f'tape_{k}', a[0], a[1], b[0], b[1])
            k += 1
    for i, (cx, cy) in enumerate(CUBES):
        s += CW.box(f'cube_{i + 1}', cx, cy, 0.1, 0.2, 0.2, 0.2, '0.75 0.2 0.15')
    s += ramp() + p_sign() + '  </world>\n</sdf>\n'
    return s


if __name__ == '__main__':
    with open(OUT, 'w') as f:
        f.write(build())
    print('wrote', os.path.abspath(OUT))
