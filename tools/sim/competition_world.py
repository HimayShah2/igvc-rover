#!/usr/bin/env python3
"""Competition field 2026 for Gazebo (world name igvc_arena, as every harness expects). ASSUMED: from the owner's drawing, NOT surveyed.

  python3 tools/sim/competition_world.py            # writes src/igvc_simulation/worlds/competition_2026.sdf
  python3 tools/sim/competition_world.py --check    # prints the layout in the route frame

FRAME: the world frame IS the route frame: origin = START box centre = drawing (1.5, 1.5) m, +x = drawing +x. World = drawing - (1.5, 1.5).
There are NO physical walls round the arena (the real arena has none; walls would give the LiDAR false landmarks). The 12 x 8 m field is
only a ground plane with a 1 m buffer; the hard boundary and the soft walls live in the map YAML (tools/real/routes/competition_2026_map.yaml).
Everything below is in DRAWING metres in DRAWING and converted once by d2w().
  START box 2x2 centre (1.5, 1.5); 01 NAV STOP 2x2 centre (5.5, 1.5); PARK 2.5 x 2.0 centre (10.3, 6.9): thin YELLOW tape outlines (5 cm), flat, no collision.
  02 STATIC BOX 0.6 x 0.6 x 0.8 at (8.0, 1.5).
  03 RAMP x 5.3-8.5 (3.2 m), y 3.3-5.3, +150 mm: 1.2 m up, 0.8 m flat top, 1.2 m down (ASSUMED split; 7.1 deg slopes).
  UNEVEN x 3.1-4.6, y 3.4-5.2: 4 blocks of 30 mm, staggered across the patch (ASSUMED layout).
  STOP sign: 0.60 m red octagon (0.675 m textured face) on a pole at (7.0, 7.7), face centre 0.8 m, turned toward the approaching rover (see SIGN_YAW).
"""
import math
import os
import sys

ORIGIN = (1.5, 1.5)
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', '..', 'src', 'igvc_simulation', 'worlds', 'competition_2026.sdf')

FIELD = (0.0, 0.0, 12.0, 8.0)                 # drawing
START_BOX = (0.5, 0.5, 2.5, 2.5)
NAV_BOX = (4.5, 0.5, 6.5, 2.5)
PARK_BOX = (9.05, 5.9, 11.55, 7.9)
BOX_DY = float(os.environ.get('COMP_BOX_DY', '0'))     # test variant box_vs_softwall: the static box moved this many m in +y (toward the detour side)
STATIC_BOX = dict(cx=8.0, cy=1.5 + BOX_DY, sx=0.6, sy=0.6, h=0.8)
RAMP = dict(x0=5.3, x1=8.5, y0=3.3, y1=5.3, h=0.15, up=1.2, flat=0.8)    # down = 3.2 - 1.2 - 0.8
UNEVEN = dict(x0=3.1, x1=4.6, y0=3.4, y1=5.2, h=0.03)
SIGN = dict(x=7.0, y=7.7, size=0.675, face_z=0.8, pole_h=1.15)     # face box 0.675 m: the texture octagon fills 89 % of it = a 0.60 m octagon
SIGN_YAW = math.atan2(0.8, 4.0)               # face normal points at the rover track 4 m before the sign (track y 6.9, sign y 7.7): yaw 0 = face toward -x
TAPE_W, TAPE_H = 0.05, 0.006
TAPE_RGB = '1 0.9 0 1'


def d2w(x, y):
    return x - ORIGIN[0], y - ORIGIN[1]


def box(name, cx, cy, cz, sx, sy, sz, rgb, yaw=0.0, pitch=0.0, collide=True, mu=0.7):
    col = (f'<collision name="c"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
           f'<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>') if collide else ''
    return (f'    <model name="{name}"><static>true</static><pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 {pitch:.5f} {yaw:.5f}</pose>'
            f'<link name="link">{col}<visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
            f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse></material></visual></link></model>\n')


def tape_box(prefix, b):
    """Rectangle outline (drawing box x0, y0, x1, y1) as four flat tape strips centred on the outline."""
    x0, y0, x1, y1 = b
    out = ''
    for k, (ax, ay, bx, by) in enumerate([(x0, y0, x1, y0), (x0, y1, x1, y1), (x0, y0, x0, y1), (x1, y0, x1, y1)]):
        cx, cy = d2w((ax + bx) / 2, (ay + by) / 2)
        sx, sy = abs(bx - ax) + (TAPE_W if ay == by else 0.0), abs(by - ay) + (TAPE_W if ax == bx else 0.0)
        sx, sy = (sx if ay == by else TAPE_W), (sy if ax == bx else TAPE_W)
        out += (f'    <model name="{prefix}_{k}"><static>true</static><pose>{cx:.4f} {cy:.4f} {TAPE_H / 2:.4f} 0 0 0</pose><link name="l">'
                f'<visual name="v"><geometry><box><size>{sx:.4f} {sy:.4f} {TAPE_H}</size></box></geometry>'
                f'<material><ambient>{TAPE_RGB}</ambient><diffuse>{TAPE_RGB}</diffuse></material></visual></link></model>\n')
    return out


def ramp_parts():
    """Up slope, flat top, down slope along x (world frame). Returns list of box() strings. The top surface of each part is the ramp profile."""
    r = RAMP
    x0, _ = d2w(r['x0'], 0)
    x1, _ = d2w(r['x1'], 0)
    _, y0 = d2w(0, r['y0'])
    _, y1 = d2w(0, r['y1'])
    cy, wy = (y0 + y1) / 2, (y1 - y0)
    h, up, flat = r['h'], r['up'], r['flat']
    down = (x1 - x0) - up - flat
    t = 0.10
    th = math.atan2(h, up)
    s = ''
    # up slope: top line from (x0, 0) to (x0 + up, h); box centre = line midpoint - normal * t/2, normal (-sin, cos)
    mx, mz = x0 + up / 2, h / 2
    s += box('ramp_up', mx + (t / 2) * math.sin(th), cy, mz - (t / 2) * math.cos(th), math.hypot(up, h), wy, t, '0.45 0.50 0.60', pitch=-th)
    s += box('ramp_top', x0 + up + flat / 2, cy, h - t / 2, flat, wy, t, '0.55 0.60 0.70')
    th2 = math.atan2(h, down)
    mx2, mz2 = x1 - down / 2, h / 2
    s += box('ramp_down', mx2 - (t / 2) * math.sin(th2), cy, mz2 - (t / 2) * math.cos(th2), math.hypot(down, h), wy, t, '0.45 0.50 0.60', pitch=th2)
    return s, dict(x0=x0, x1=x1, y0=y0, y1=y1, up=up, flat=flat, down=down, h=h)


def uneven_parts():
    u = UNEVEN
    x0, y0 = d2w(u['x0'], u['y0'])
    x1, y1 = d2w(u['x1'], u['y1'])
    n, L, ymid = 4, (x1 - x0) / 4, (y0 + y1) / 2
    s = ''
    blocks = []
    for i in range(n):
        lo = (i % 2 == 0)                          # staggered: blocks alternate between the two halves of the patch
        ya, yb = (y0, ymid) if lo else (ymid, y1)
        cx, cy = x0 + L * (i + 0.5), (ya + yb) / 2
        s += box(f'uneven_{i + 1}', cx, cy, u['h'] / 2, L, yb - ya, u['h'], '0.62 0.42 0.22', mu=0.9)
        blocks.append((cx - L / 2, ya, cx + L / 2, yb))
    return s, blocks


def sign_model():
    sx, sy = d2w(SIGN['x'], SIGN['y'])
    z0 = SIGN['pole_h'] / 2
    dz = SIGN['face_z'] - z0
    return (f'    <model name="stop_sign_1"><static>true</static><pose>{sx:.4f} {sy:.4f} {z0:.4f} 0 0 {SIGN_YAW:.5f}</pose>\n'
            f'      <link name="post">\n'
            f'        <collision name="c"><geometry><cylinder><radius>0.045</radius><length>{SIGN["pole_h"]}</length></cylinder></geometry></collision>\n'
            f'        <collision name="base_c"><pose>0 0 {-z0 + 0.015:.3f} 0 0 0</pose><geometry><box><size>0.35 0.35 0.03</size></box></geometry></collision>\n'
            f'        <visual name="base_v"><pose>0 0 {-z0 + 0.015:.3f} 0 0 0</pose><geometry><box><size>0.35 0.35 0.03</size></box></geometry><material><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>\n'
            f'        <visual name="v"><geometry><cylinder><radius>0.045</radius><length>{SIGN["pole_h"]}</length></cylinder></geometry><material><diffuse>0.7 0.7 0.7 1</diffuse></material></visual>\n'
            f'        <visual name="face"><pose>-0.06 0 {dz:.3f} 0 1.57 0</pose><geometry><box><size>{SIGN["size"]} {SIGN["size"]} 0.02</size></box></geometry>\n'
            f'          <material><diffuse>1 1 1 1</diffuse><pbr><metal><albedo_map>../textures/sign_stop.png</albedo_map></metal></pbr></material></visual>\n'
            f'      </link></model>\n')


HEAD = '''<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="igvc_arena">
    <physics name="2ms" type="ignored"><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre</render_engine></plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene><ambient>0.65 0.65 0.65 1</ambient><background>0.70 0.82 0.95 1</background><shadows>true</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>0.95 0.95 0.92 1</diffuse><specular>0.3 0.3 0.3 1</specular><direction>0.4 -0.25 -0.85</direction></light>
'''


def build():
    gx, gy = d2w((FIELD[0] + FIELD[2]) / 2, (FIELD[1] + FIELD[3]) / 2)
    w, h = FIELD[2] - FIELD[0] + 2.0, FIELD[3] - FIELD[1] + 2.0          # 1 m buffer on every side
    s = HEAD
    s += (f'    <!-- Ground only: active field {FIELD[2]-FIELD[0]:.0f} x {FIELD[3]-FIELD[1]:.0f} m + 1 m buffer. NO walls (the real arena has none). -->\n'
          f'    <model name="ground_plane"><static>true</static><pose>{gx:.3f} {gy:.3f} 0 0 0 0</pose><link name="link">'
          f'<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{w} {h}</size></plane></geometry><surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface></collision>'
          f'<visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{w} {h}</size></plane></geometry><material><ambient>0.3 0.45 0.3 1</ambient><diffuse>0.35 0.55 0.35 1</diffuse></material></visual></link></model>\n')
    s += tape_box('tape_start', START_BOX) + tape_box('tape_nav', NAV_BOX) + tape_box('tape_park', PARK_BOX)
    b = STATIC_BOX
    cx, cy = d2w(b['cx'], b['cy'])
    s += box('static_box_02', cx, cy, b['h'] / 2, b['sx'], b['sy'], b['h'], '0.55 0.25 0.15')
    rs, _ = ramp_parts()
    us, _ = uneven_parts()
    s += rs + us + sign_model() + '  </world>\n</sdf>\n'
    return s


def geometry():
    """Everything the judge needs, in the route frame."""
    def wb(b):
        x0, y0 = d2w(b[0], b[1])
        x1, y1 = d2w(b[2], b[3])
        return (x0, y0, x1, y1)
    _, rp = ramp_parts()
    _, blocks = uneven_parts()
    b = STATIC_BOX
    cx, cy = d2w(b['cx'], b['cy'])
    sx, sy = d2w(SIGN['x'], SIGN['y'])
    return dict(field=wb(FIELD), start=wb(START_BOX), nav=wb(NAV_BOX), park=wb(PARK_BOX),
                box=(cx - b['sx'] / 2, cy - b['sy'] / 2, cx + b['sx'] / 2, cy + b['sy'] / 2), ramp=rp, uneven=blocks, sign=(sx, sy), sign_yaw=SIGN_YAW)


def main():
    if '--check' in sys.argv:
        for k, v in geometry().items():
            print(k, v)
        return
    with open(OUT, 'w') as f:
        f.write(build())
    print('wrote', os.path.abspath(OUT))


if __name__ == '__main__':
    main()
