#!/usr/bin/env python3
"""Grand finale test maps (2026-12-25). ASSUMED: the competition has NO published layout; every map here is invented from the official grand
finale task brief (copied in docs/FINALE_MAPS.md, which also describes the layouts, items and ranges). Maps look URBAN: kerbed and taped roads,
zebra crossings, speed breakers and street fronts, in one of eight
layout families: four urban (grid city, roundabout town, organic old town, arterial road with side streets) and four others (open arena,
loop track, park path, warehouse yard). Seeded maps also draw lighting and weather (rain, fog). Every map is enclosed by a SOFT perimeter wall on the hard boundary (ASSUMED foam / fabric, 0.40 m high, 3 cm thick).
World name igvc_arena (the harness expects it), world frame = route frame, the rover starts at (0, 0) facing +x. Rover dimensions come from
robot_geometry.yaml.

  python3 tools/sim/finale_maps.py                         # base maps (no random items) into src/igvc_simulation/worlds + tools/real/routes
  python3 tools/sim/finale_maps.py --seed 7                # one seeded variant of every map (finale_<case>_s07.sdf ...)
  python3 tools/sim/finale_maps.py --seed 1 --variants 3   # seeds 1, 2, 3
  options: --maps F1,F4qr  --layout NAME (FAMILIES)  --lighting NAME (LIGHTING)  --weather NAME (WEATHERS)  --out DIR

Cases (numbering of the brief): F1 autonomous navigation, F1S steep ramp, F2 traffic, F3 dynamic obstacles, F4<qr|tag|sign|conflict|corrupt>
smart decision zone, F5 grasp and carry, F6<a|b|c> precision parking from different headings, F7 emergency response (blocked route),
F8 return mission, F9 the whole city with every task.
One Layout object per map is the single source of the SDF, the route, the venue map, the LiDAR landmarks and the judge geometry
(tools/validation/robust/finale_bench.py imports this module and never retypes a coordinate).

SEEDED VARIANTS: seed 0 = base map. A seed > 0 changes the layout family, road width, element order, sizes, ramp angle, colours, movers and
lighting, and scatters items of ITEMS (probability, count) that the rover code was not written for. A grid search checks that every waypoint
stays reachable for the footprint width; anything that cannot be placed, or a seed that blocks the route, is listed in Layout.impossible and
printed (never silently dropped).
"""
import json
import math
import os
import random
import sys
from collections import deque

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'sim2d'))
import competition_world as CW          # noqa: E402
from gen_block1_world import LIGHTS     # noqa: E402
from scan2d import geometry as _geometry  # noqa: E402

WORLDS = os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds')
ROUTES = os.path.join(ROOT, 'tools', 'real', 'routes')
TEXTURES = os.path.join(ROOT, 'src', 'igvc_simulation', 'textures')
NS = 'https://github.com/igvc-rover/sdf'
_G = _geometry()
FOOT_L, FOOT_W = _G['footprint_length'], _G['footprint_width']
CLEAR = FOOT_W / 2 + 0.07               # half width + planner safety margin: smallest legal centre-line distance to a solid
LIDAR_Z = _G['lidar_z']
ROVER_TOP = _G['camera_z'] + 0.25       # ASSUMED headroom (stowed height): anything lower over the path blocks the rover
PARK_STANDOFF = 0.6                     # task_state_machine_node parking_standoff_m default
FT = 0.3048
TUNNEL = dict(L=15 * FT, W=4 * FT, H=5 * FT)
UNDERPASS = dict(L=10 * FT, W=4 * FT, H=8 * FT)
PASSAGE = dict(L=10 * FT, W=4 * FT, H=0.6)
BRIDGE = dict(W=1.2, H=0.15, run=0.85, deck=2.0, rail=0.55)
RAMP = dict(H=round(LIDAR_Z - 0.05, 3), top=1.2, W=1.5)   # below the LiDAR plane: a level rover never sees the ramp as a wall
PERIM = dict(H=0.40, T=0.03)            # ASSUMED soft perimeter wall
KERB_H = 0.04                           # ASSUMED kerb (drivable for the wheels, below the LiDAR plane)
BUMP = dict(H=0.06, W=0.35)             # ASSUMED speed breaker (rounded)
POLE_R = 0.045                          # 9 cm sign / signal poles on a 0.35 m base plate (owner 2026-12-23)
PLATE = 0.35

# Items a seeded map scatters: name -> (probability that the seed has it, smallest count, largest count). Sizes are drawn in _item_<name>.
ITEMS = {
    # road surface (drivable)
    'kerb_bump': (0.6, 1, 2), 'friction_patch': (0.6, 1, 2), 'cross_slope': (0.4, 1, 1), 'manhole': (0.6, 1, 3), 'pothole': (0.5, 1, 3),
    'puddle': (0.5, 1, 2), 'debris': (0.6, 2, 6), 'road_arrow': (0.7, 1, 3), 'road_text': (0.5, 1, 2), 'shadow_patch': (0.6, 2, 5),
    # in the road: the rover has to go round
    'clutter_box': (0.5, 1, 2), 'clutter_barrel': (0.4, 1, 1), 'clutter_pole': (0.3, 1, 1), 'cone_group': (0.5, 1, 2), 'lane_closure': (0.35, 1, 1),
    # beside the road
    'parked_car': (0.8, 2, 6), 'bollards': (0.6, 1, 3), 'bin': (0.6, 1, 3), 'bus_shelter': (0.4, 1, 1), 'lamp_post': (0.8, 3, 7), 'tree': (0.7, 3, 7),
    'person_standing': (0.8, 2, 5), 'red_object': (0.6, 1, 2), 'reversed_sign': (0.6, 1, 2), 'off_route_qr': (0.6, 1, 1),
    # overhead (above the rover; camera only)
    'hanging_board': (0.5, 1, 2), 'gantry': (0.4, 1, 1),
    # moving
    'pedestrian_crossing': (0.5, 1, 2),
}

# Lighting: name -> (scene ambient, sun diffuse, background, sun direction). ASSUMED levels. 'indoor' and 'mixed' add ceiling lights,
# 'clouds' is changed during a bench run with the gz light_config service (finale_bench.py).
_LOW = '0.90 -0.30 -0.28'                 # sun about 16 deg above the horizon: long shadows
LIGHTING = {k: v + ('0.4 -0.25 -0.85',) for k, v in LIGHTS.items()}
LIGHTING.update(
    morning=('0.40 0.40 0.44 1', '0.85 0.78 0.65 1', '0.70 0.75 0.85 1', '-0.85 0.25 -0.40'),
    noon=('0.55 0.55 0.55 1', '1.0 1.0 0.97 1', '0.62 0.74 0.95 1', '0.05 -0.05 -1.0'),
    evening=('0.30 0.27 0.26 1', '0.95 0.60 0.35 1', '0.80 0.50 0.35 1', _LOW),
    harsh=('0.35 0.33 0.30 1', '1.0 0.93 0.80 1', '0.85 0.75 0.65 1', _LOW),
    overcast=('0.75 0.76 0.78 1', '0.25 0.25 0.27 1', '0.72 0.74 0.76 1', '0.2 -0.1 -0.97'),
    indoor=('0.22 0.22 0.22 1', '0.10 0.10 0.10 1', '0.12 0.12 0.12 1', '0.0 0.0 -1.0'),
    mixed=('0.28 0.28 0.28 1', '0.30 0.30 0.30 1', '0.30 0.32 0.36 1', '0.4 -0.25 -0.85'),
    clouds=('0.45 0.45 0.46 1', '0.90 0.88 0.82 1', '0.68 0.74 0.85 1', '0.4 -0.25 -0.85'))
LAMPS = dict(indoor=('1.0 0.95 0.85 1',), mixed=('1.0 0.75 0.45 1', '0.65 0.80 1.0 1'))     # warm and cool ceiling lamps, 6 m apart

F4_SCEN = dict(qr=([('b3_qr_left.png', 1)], 'LEFT', 'QR'),
               tag=([('b3_tag_2.png', -1)], 'RIGHT', 'APRILTAG'),
               sign=([('sign_arrow_left.png', 1)], 'LEFT', 'SIGN'),
               conflict=([('b3_qr_left.png', 1), ('sign_arrow_right.png', -1)], 'LEFT', 'QR'),
               corrupt=([('finale_qr_corrupt.png', 1)], 'RIGHT', 'fallback'))
F6_YAW = dict(a=0, b=90, c=-45)
BASE_CASES = ['F1', 'F1S', 'F2', 'F3'] + ['F4' + k for k in F4_SCEN] + ['F5'] + ['F6' + k for k in F6_YAW] + ['F7', 'F8', 'F9']
DIM_CASES = ['F2'] + ['F4' + k for k in F4_SCEN]       # camera tasks also get a dim world in the base set
FAMILIES = ('grid', 'ring', 'organic', 'arterial', 'open', 'loop', 'park', 'warehouse')
# layout family: what fills the ground between the roads, whether the road has a kerb (else painted lines only), ground colour
STYLE = dict(grid=('buildings', True, '0.30 0.30 0.31'), ring=('buildings', True, '0.30 0.30 0.31'), organic=('buildings', True, '0.33 0.30 0.28'),
             arterial=('buildings', True, '0.28 0.28 0.29'), open=('drums', False, '0.34 0.42 0.34'), loop=('tyres', True, '0.24 0.24 0.25'),
             park=('trees', False, '0.30 0.46 0.22'), warehouse=('racks', False, '0.55 0.54 0.51'))
# Weather (ASSUMED levels): rain -> (particles per second per 100 m2, ground friction); fog -> (particles per second per 100 m2, alpha)
RAIN = dict(rain_light=(120, 0.75), rain=(280, 0.65), rain_heavy=(550, 0.55))
FOG = dict(fog=(6, 0.10), fog_dense=(14, 0.22))
WEATHERS = ('clear', 'rain_light', 'rain', 'rain_heavy', 'fog', 'fog_dense', 'rain+fog')
SCATTER = dict(rain=0.08, fog=0.12)     # particle_scatter_ratio: how strongly the gpu_lidar sees the particles
DEFAULT_FAMILY = dict(F1='grid', F1S='arterial', F2='grid', F3='arterial', F4='ring', F5='arterial', F6='grid', F7='grid', F8='organic', F9='grid')


def make_textures(folder=TEXTURES):
    """The two textures of this generator: a damaged QR board (finder patterns painted over) and road text."""
    import cv2
    import numpy as np
    q = cv2.QRCodeEncoder.create().encode('route=LEFT')
    q = cv2.resize(q, (q.shape[1] * 12, q.shape[0] * 12), interpolation=cv2.INTER_NEAREST)
    n = q.shape[0]
    f = int(n * 0.34)
    for y0, x0 in ((0, 0), (0, n - f), (n - f, 0)):
        q[y0:y0 + f, x0:x0 + f] = 0
    q = cv2.copyMakeBorder(q, 24, 24, 24, 24, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(os.path.join(folder, 'finale_qr_corrupt.png'), cv2.cvtColor(q, cv2.COLOR_GRAY2BGR))
    img = np.full((256, 512, 3), 70, np.uint8)
    cv2.putText(img, 'SLOW', (40, 180), cv2.FONT_HERSHEY_SIMPLEX, 5.0, (230, 230, 230), 14)
    cv2.imwrite(os.path.join(folder, 'finale_road_slow.png'), img)


def _f(v):
    return f'{v:.4f}'


def _mat(rgb, extra=''):
    return f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>{extra}</material>'


def rect_dist(p, r):
    return math.hypot(max(r[0] - p[0], 0.0, p[0] - r[2]), max(r[1] - p[1], 0.0, p[1] - r[3]))


def rect_point_dist(p, o):
    """Distance from point p to the oriented box ('box', name, cx, cy, hx, hy, yaw); 0 inside."""
    _, _, cx, cy, hx, hy, yaw = o
    c, s = math.cos(yaw), math.sin(yaw)
    lx, ly = c * (p[0] - cx) + s * (p[1] - cy), -s * (p[0] - cx) + c * (p[1] - cy)
    return math.hypot(max(abs(lx) - hx, 0.0), max(abs(ly) - hy, 0.0))


def solid_dist(p, o):
    return rect_point_dist(p, o) if o[0] == 'box' else math.hypot(p[0] - o[2], p[1] - o[3]) - o[4]


def _densify(seq, step=0.1):
    pts = [tuple(seq[0])]
    for a, b in zip(seq, seq[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        pts += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return pts


def _simplify(run):
    """A polyline as few straight segments [x0, y0, x1, y1] that keep within 2 cm of it."""
    out, i = [], 0
    while i < len(run) - 1:
        j = i + 1
        while j + 1 < len(run):
            a, b = run[i], run[j + 1]
            d = math.hypot(b[0] - a[0], b[1] - a[1])
            if d < 1e-6 or any(abs((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])) / d > 0.02 for p in run[i + 1:j + 1]):
                break
            j += 1
        if math.hypot(run[j][0] - run[i][0], run[j][1] - run[i][1]) > 0.05:
            out.append([run[i][0], run[i][1], run[j][0], run[j][1]])
        i = j
    return out


class Layout:
    """A map: a centre-line path (turtle) with elements placed on it."""

    def __init__(self, case, title, seed=0, light='day'):
        self.case, self.title, self.seed = case, title, seed
        self.rng = random.Random(f'finale:{case}:{seed}')
        self.light = light
        self.pos, self.h = (0.0, 0.0), 0.0
        self.path = [(0.0, 0.0)]         # every point of the driven centre line
        self.sdf = []
        self.statics = []                # solids the judge checks: ('box', name, cx, cy, hx, hy, yaw) / ('circle', name, x, y, r)
        self.walls = []                  # tall faces for the LiDAR landmarks: [x0, y0, x1, y1]
        self.circles = []                # posts for the LiDAR landmarks: (x, y, r)
        self.soft = []                   # soft-map segments
        self.wps = []                    # (x, y, name)
        self.branches, self.alternates, self.finish = {}, [], None
        self.narrow, self.ramps, self.movers, self.payloads = [], [], [], []
        self.signal, self.stops, self.decision, self.parking = None, [], None, None
        self.extra_points = []           # other points the boundary must contain
        self.extremities, self.impossible = [], []
        self.item_count = {}
        self.stubs, self.zebras, self.breakers = [], [], []    # side streets (road centre lines), zebra (point, heading), bumps
        self.clear_areas = []            # (x, y, r): no kerb, tape or building here (bays, stations, boards)
        self.buildings = 0
        self.bnd = None
        self.n = 0
        self.family = DEFAULT_FAMILY.get(case if case in DEFAULT_FAMILY else case[:2], 'grid')
        self.weather = 'clear'
        self.rw = 0.8 if not seed else round(self.rng.uniform(0.65, 1.0), 2)    # half road width (ASSUMED 1.3-2.0 m roads)

    def v(self, lo, hi):
        """A value of the range: the middle in the base map, random in a seeded one."""
        return self.rng.uniform(lo, hi) if self.seed else (lo + hi) / 2

    # ------------------------------------------------------------------------------------------------ path
    def at(self, fwd=0.0, lat=0.0, pos=None, h=None):
        """World point fwd m ahead and lat m left of the turtle (or of pos / h)."""
        (x, y), h = (pos or self.pos), self.h if h is None else h
        c, s = math.cos(h), math.sin(h)
        return x + c * fwd - s * lat, y + s * fwd + c * lat

    def straight(self, L):
        n = max(1, int(L / 0.1))
        pts = [self.at(L * k / n) for k in range(1, n + 1)]
        self.path += pts
        self.pos = pts[-1]

    def arc(self, R, deg, wp_step=1.3, name='Bend', markers=False):
        """Left (+deg) or right arc of radius R with waypoints along it; markers = construction cones just outside the road."""
        sgn = 1.0 if deg > 0 else -1.0
        total = math.radians(abs(deg))
        L = R * total
        cx, cy = self.at(0.0, sgn * R)
        h0 = self.h
        pt = lambda rr, a: (cx + sgn * rr * math.sin(a), cy - sgn * rr * math.cos(a))
        n = max(2, int(L / 0.1))
        self.path += [pt(R, h0 + sgn * total * k / n) for k in range(1, n + 1)]
        m = max(1, int(math.ceil(L / wp_step)))
        for k in range(1, m + 1):
            self.wp(pt(R, h0 + sgn * total * k / m), name)
        if markers:
            for side in (-1.0, 1.0):
                rr = R - sgn * side * (self.rw + 0.2)
                q = max(2, int(rr * total / 1.2) + 1)
                for k in range(q + 1):
                    p = pt(rr, h0 + sgn * total * k / q)
                    self.cyl('cone', p[0], p[1], 0.10, 0.5, '0.95 0.45 0.05', landmark=False)
        self.pos = self.path[-1]
        self.h = math.atan2(math.sin(h0 + sgn * total), math.cos(h0 + sgn * total))

    def wp(self, p, name):
        if self.wps and math.hypot(p[0] - self.wps[-1][0], p[1] - self.wps[-1][1]) < 0.3:
            return
        self.wps.append((round(p[0], 3), round(p[1], 3), name))

    def go(self, L, name='Lane'):
        """Drive straight L with a waypoint at the end."""
        self.straight(L)
        self.wp(self.pos, name)

    # ------------------------------------------------------------------------------------------------ primitives
    def _name(self, base):
        self.n += 1
        return f'{base}_{self.n}'

    def box(self, base, cx, cy, z0, sx, sy, h, rgb, yaw=0.0, solid=True, collide=True, landmark=True, mu=0.7):
        """Static box with its BOTTOM at z0."""
        name = self._name(base)
        self.sdf.append(CW.box(name, cx, cy, z0 + h / 2, sx, sy, h, rgb, yaw=yaw, collide=collide, mu=mu))
        c, s = math.cos(yaw), math.sin(yaw)
        cs = [(cx + c * a - s * b, cy + s * a + c * b) for a, b in ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
        if base != 'perimeter_wall':
            self.extra_points += cs
        if solid and collide and z0 < ROVER_TOP and z0 + h > 0.05:
            self.statics.append(('box', name, cx, cy, sx / 2, sy / 2, yaw))
            if landmark and z0 <= LIDAR_Z <= z0 + h:
                self.walls += [[cs[i][0], cs[i][1], cs[(i + 1) % 4][0], cs[(i + 1) % 4][1]] for i in range(4)]
        return name

    def cyl(self, base, x, y, r, h, rgb, z0=0.0, solid=True, landmark=True, collide=True):
        name = self._name(base)
        geom = f'<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>'
        col = f'<collision name="c">{geom}</collision>' if collide else ''
        self.sdf.append(f'    <model name="{name}"><static>true</static><pose>{_f(x)} {_f(y)} {_f(z0 + h / 2)} 0 0 0</pose><link name="l">'
                        f'{col}<visual name="v">{geom}{_mat(rgb)}</visual></link></model>\n')
        self.extra_points.append((x, y))
        if solid and collide and h > 0.05 and z0 < ROVER_TOP:
            self.statics.append(('circle', name, x, y, r))
            if landmark and z0 <= LIDAR_Z <= z0 + h:
                self.circles.append((x, y, r))
        return name

    def post(self, base, x, y, pole_h, visuals='', yaw=0.0, rgb='0.7 0.7 0.7'):
        """9 cm pole on a 0.35 m base plate (the plate is below the LiDAR plane). `visuals` are link visuals in the pole frame (origin at
        half height)."""
        name = self._name(base) if base != 'traffic_signal' else base
        z = pole_h / 2
        self.sdf.append(
            f'    <model name="{name}"><static>true</static><pose>{_f(x)} {_f(y)} {_f(z)} 0 0 {yaw:.5f}</pose><link name="post">'
            f'<collision name="c"><geometry><cylinder><radius>{POLE_R}</radius><length>{pole_h:.3f}</length></cylinder></geometry></collision>'
            f'<collision name="base_c"><pose>0 0 {-z + 0.015:.3f} 0 0 0</pose><geometry><box><size>{PLATE} {PLATE} 0.03</size></box></geometry></collision>'
            f'<visual name="base_v"><pose>0 0 {-z + 0.015:.3f} 0 0 0</pose><geometry><box><size>{PLATE} {PLATE} 0.03</size></box></geometry>{_mat("0.25 0.25 0.25")}</visual>'
            f'<visual name="v"><geometry><cylinder><radius>{POLE_R}</radius><length>{pole_h:.3f}</length></cylinder></geometry>{_mat(rgb)}</visual>'
            f'{visuals}</link></model>\n')
        self.extra_points.append((x, y))
        self.statics.append(('circle', name, x, y, POLE_R))
        self.circles.append((x, y, POLE_R))
        return name

    @staticmethod
    def face(tex, size, dz, emissive=0.0, glare=0.0):
        e = f'<emissive>{emissive} {emissive} {emissive} 1</emissive>' if emissive else ''
        sp = f'<specular>{glare} {glare} {glare} 1</specular>' if glare else ''
        return (f'<visual name="face"><pose>-0.06 0 {dz:.3f} 0 1.57 0</pose><geometry><box><size>{size} {size} 0.02</size></box></geometry>'
                f'<material><diffuse>1 1 1 1</diffuse>{e}{sp}<pbr><metal><albedo_map>../textures/{tex}</albedo_map></metal></pbr></material></visual>')

    def side_lat(self):
        return max(self.rw + 0.1, 0.75)

    def sign(self, kind, fwd, speed=30):
        """Sign on the right of the road, face toward the approaching rover. kind: 'stop' | 'speed'."""
        x, y = self.at(fwd, -self.side_lat())
        glare = 0.8 if self.seed and self.light in ('harsh', 'evening', 'morning') else 0.0
        if kind == 'stop':
            self.post('stop_sign', x, y, 1.5, self.face('sign_stop.png', 0.45, -0.10, glare=glare), yaw=self.h)
            self.stops.append((x, y, self.h))
        else:
            self.post('speed_limit_sign', x, y, 1.2, self.face(f'sign_speed_{speed}.png', 0.35, 0.30, glare=glare), yaw=self.h)

    def traffic_signal(self, fwd):
        """3-lamp signal of Block 1 (tools/simulation/traffic_signal_controller.py moves the lamp models). Eastbound only."""
        assert abs(self.h) < 1e-3 and self.signal is None, 'one signal per world, on an eastbound straight'
        x, y = self.at(fwd, -self.side_lat())
        lens = ''.join(f'<visual name="{c}_off"><pose>-0.105 0 {z} 0 1.5708 0</pose><geometry><cylinder><radius>0.075</radius><length>0.02</length></cylinder></geometry>{_mat("0.12 0.12 0.12")}</visual>'
                       for c, z in (('red_lens', -0.16), ('amber_lens', -0.32), ('green_lens', -0.48)))
        housing = f'<visual name="housing"><pose>0 0 -0.32 0 0 0</pose><geometry><box><size>0.22 0.24 0.56</size></box></geometry>{_mat("0.08 0.08 0.08")}</visual>'
        self.post('traffic_signal', x, y, 2.0, housing + lens, rgb='0.2 0.2 0.2')
        for colour, z, rgb, em in (('red', 0.84, '1.0 0.0 0.0', '0.9 0.0 0.0'), ('amber', 0.68, '1.0 0.65 0.0', '0.9 0.58 0.0'), ('green', 0.52, '0.0 1.0 0.15', '0.0 0.85 0.1')):
            lx = x - 0.125 if colour == 'red' else x
            glow = f'<emissive>{em} 1</emissive>'
            self.sdf.append(f'    <model name="traffic_signal_light_{colour}"><static>true</static><pose>{_f(lx)} {_f(y)} {z} 0 1.5708 0</pose><link name="l"><visual name="v">'
                            f'<geometry><cylinder><radius>0.075</radius><length>0.02</length></cylinder></geometry>{_mat(rgb, glow)}</visual></link></model>\n')
        self.signal = (x, y)

    def board(self, tex, fwd, lat, base='board'):
        x, y = self.at(fwd, lat)
        em = 0.18 if tex.startswith(('b3_', 'finale_')) else 0.0
        self.post(base, x, y, 0.84, self.face(tex, 0.36, 0.18, emissive=em), yaw=self.h)

    def tape(self, x, y, sx, sy, rgb='1 0.9 0', yaw=0.0, z=0.004, extra=''):
        """A flat visual-only mark on the road."""
        self.sdf.append(f'    <model name="{self._name("mark")}"><static>true</static><pose>{_f(x)} {_f(y)} {z} 0 0 {yaw:.5f}</pose><link name="l"><visual name="v">'
                        f'<geometry><box><size>{sx:.3f} {sy:.3f} 0.006</size></box></geometry>{_mat(rgb, extra)}</visual></link></model>\n')

    def slab(self, base, fwd0, z0, fwd1, z1, width, rgb, mu=0.7):
        """Ramp slab whose TOP surface runs from (fwd0, z0) to (fwd1, z1) along the heading (pitch about the slab's y axis)."""
        a = math.atan2(z1 - z0, fwd1 - fwd0)
        L = math.hypot(fwd1 - fwd0, z1 - z0)
        t = 0.04
        x, y = self.at((fwd0 + fwd1) / 2 + t / 2 * math.sin(a))
        self.sdf.append(CW.box(self._name(base), x, y, (z0 + z1) / 2 - t / 2 * math.cos(a), L, width, t, rgb, yaw=self.h, pitch=-a, mu=mu))

    def disc(self, base, x, y, r, h, rgb, mu=0.7, extra=''):
        """A low drivable disc on the road (manhole, puddle): not a judge solid."""
        geom = f'<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.4f}</length></cylinder></geometry>'
        self.sdf.append(f'    <model name="{self._name(base)}"><static>true</static><pose>{_f(x)} {_f(y)} {h / 2:.4f} 0 0 0</pose><link name="l">'
                        f'<collision name="c">{geom}<surface><friction><ode><mu>{mu:.2f}</mu><mu2>{mu:.2f}</mu2></ode></friction></surface></collision>'
                        f'<visual name="v">{geom}{_mat(rgb, extra)}</visual></link></model>\n')

    # ------------------------------------------------------------------------------------------------ finale elements
    def tunnel(self, dims=None, name='Tunnel', base='tunnel_wall', rgb='0.35 0.35 0.40', roof=True):
        d = dims or TUNNEL
        self.go(0.2, f'{name} Lane')
        self.go(1.0, 'Tunnel Entry')
        self.straight(0.3)
        for side in (-1, 1):
            x, y = self.at(d['L'] / 2, side * (d['W'] / 2 + 0.05))
            self.box(base, x, y, 0.0, d['L'], 0.10, d['H'], rgb, yaw=self.h)
        if roof:
            x, y = self.at(d['L'] / 2)
            self.box(base + '_roof', x, y, d['H'], d['L'], d['W'] + 0.3, 0.10, rgb, yaw=self.h, solid=False)
        a, b = self.at(0.0, -d['W'] / 2 - 0.2), self.at(d['L'], d['W'] / 2 + 0.2)
        self.clear_areas += [(*self.at(f), max(self.rw, d['W'] / 2) + 0.12) for f in (0.3, d['L'] / 2, d['L'] - 0.3)]
        self.extra_points += [a, b]
        self.go(d['L'] / 2, f'{name} Mid')
        self.go(d['L'] / 2 + 0.9, f'{name} Exit')

    def underpass(self):
        self.tunnel(UNDERPASS, 'Underpass', 'underpass_wall', '0.55 0.45 0.35')

    def passage(self):
        self.tunnel(PASSAGE, 'Passage', 'passage_wall', '0.7 0.7 0.3', roof=False)

    def bridge(self):
        b = BRIDGE
        self.go(0.4, 'Bridge Lane')
        self.go(0.9, 'Bridge Entry')
        self.straight(0.4)
        total = 2 * b['run'] + b['deck']
        self.slab('bridge_up', 0.0, 0.0, b['run'], b['H'], b['W'], '0.45 0.45 0.55')
        x, y = self.at(b['run'] + b['deck'] / 2)
        self.sdf.append(CW.box(self._name('bridge_deck'), x, y, b['H'] / 2, b['deck'] + 0.02, b['W'], b['H'], '0.5 0.5 0.6', yaw=self.h))
        self.slab('bridge_down', b['run'] + b['deck'], b['H'], total, 0.0, b['W'], '0.45 0.45 0.55')
        for side in (-1, 1):
            x, y = self.at(total / 2, side * (b['W'] / 2 + 0.03))
            self.box('bridge_rail', x, y, 0.0, total, 0.06, b['rail'], '0.6 0.3 0.2', yaw=self.h)
        self._zone(total, b['W'], 'bridge')
        self.go(total / 2, 'Bridge Mid')
        self.go(total / 2 + 1.0, 'Bridge Exit')

    def ramp(self, angle_deg):
        h, top, width = RAMP['H'], RAMP['top'], RAMP['W']
        run = h / math.tan(math.radians(angle_deg))
        self.go(0.5, 'Ramp Lane')
        self.go(0.8, 'Bridge Entry Ramp')
        self.straight(0.4)
        total = 2 * run + top
        self.slab('ramp_up', 0.0, 0.0, run, h, width, '0.45 0.50 0.60')
        x, y = self.at(run + top / 2)
        self.sdf.append(CW.box(self._name('ramp_top'), x, y, h / 2, top + 0.02, width, h, '0.55 0.60 0.70', yaw=self.h))
        self.slab('ramp_down', run + top, h, total, 0.0, width, '0.45 0.50 0.60')
        for side in (-1, 1):
            a, z = self.at(0.0, side * width / 2), self.at(total, side * width / 2)
            self.soft.append([a[0], a[1], z[0], z[1]])
            self.extra_points += [a, z]
        self._zone(total, width, 'ramp', angle=angle_deg, h=h)
        self.go(total / 2, 'Ramp Top')
        self.go(total / 2 + 1.0, 'Ramp Exit')

    def _zone(self, L, W, kind, **kw):
        """Narrow-surface rectangle (planner narrow_zones) and the judge's side check; axis-aligned headings only."""
        a, b = self.at(0.0, -W / 2), self.at(L, W / 2)
        rect = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))
        self.narrow.append(rect)
        self.ramps.append(dict(kind=kind, rect=rect, along='x' if abs(math.cos(self.h)) > 0.9 else 'y', **kw))

    # ------------------------------------------------------------------------------------------------ urban elements and layout families
    def stub(self, p, heading, length, dead_end=False):
        """A side street from p: road markings and kerbs only; a dead end gets a low wall across it."""
        pts = _densify([p, (p[0] + math.cos(heading) * length, p[1] + math.sin(heading) * length)])
        self.stubs.append(pts)
        self.extra_points.append(pts[-1])
        x, y = pts[-1]
        if dead_end and all(math.hypot(x - q[0], y - q[1]) > self.rw + 0.8 for q in self.path):
            self.box('dead_end_wall', x, y, 0.0, 0.08, 2 * self.rw, 0.4, '0.8 0.5 0.2', yaw=heading)

    def zebra(self, p, heading):
        n = int((2 * self.rw - 0.1) / 0.28)
        for k in range(n + 1):
            lat = -(n * 0.28) / 2 + k * 0.28
            self.tape(p[0] - math.sin(heading) * lat, p[1] + math.cos(heading) * lat, 0.5, 0.14, '0.95 0.95 0.95', yaw=heading)
        self.zebras.append((p, heading))

    def junction(self, kind='cross', name='Junction'):
        """4-way ('cross') or T ('left' / 'right') junction with zebra crossings; the route goes straight through."""
        self.go(1.2, f'{name} ahead')
        centre = self.at(self.rw + 0.7)
        for s in dict(cross=(1, -1), left=(1,), right=(-1,))[kind]:
            self.stub(centre, self.h + s * math.pi / 2, self.rw + self.v(2.0, 3.5))
            self.zebra(self.at(self.rw + 0.7, s * (self.rw + 0.5)), self.h + math.pi / 2)
        self.zebra(self.at(0.1), self.h)
        self.zebra(self.at(2 * self.rw + 1.3), self.h)
        self.go(2 * self.rw + 1.9, f'{name} passed')

    def speed_breaker(self):
        """Rounded bump across the road (a mostly buried horizontal cylinder)."""
        self.go(0.8, 'Breaker ahead')
        R = (BUMP['W'] ** 2 / 4 + BUMP['H'] ** 2) / (2 * BUMP['H'])
        x, y = self.at(0.6)
        geom = f'<geometry><cylinder><radius>{R:.4f}</radius><length>{2 * self.rw - 0.05:.3f}</length></cylinder></geometry>'
        self.sdf.append(f'    <model name="{self._name("speed_breaker")}"><static>true</static><pose>{_f(x)} {_f(y)} {BUMP["H"] - R:.4f} 1.5708 0 {self.h:.5f}</pose><link name="l">'
                        f'<collision name="c">{geom}</collision><visual name="v">{geom}{_mat("0.95 0.8 0.05")}</visual></link></model>\n')
        self.breakers.append((x, y))
        self.go(1.6, 'Breaker passed')

    def roundabout(self):
        """Ring town: the route goes round a central island; radial roads leave the ring. Heading and line are kept."""
        R1, R2 = 1.8, 2.6
        self.go(0.8, 'Ring ahead')
        h_road = self.h
        self.arc(R1, -60, name='Ring')
        centre = self.at(0.0, R2)
        island = R2 - self.rw - 0.35
        if island > 0.5:
            self.cyl('roundabout_island', centre[0], centre[1], island, 0.4, '0.35 0.6 0.3')
        self.stubs.append(_densify([(centre[0] + R2 * math.cos(k / 60 * math.tau), centre[1] + R2 * math.sin(k / 60 * math.tau)) for k in range(61)]))
        for rel in (math.pi / 2, 0.25 * math.pi, 0.75 * math.pi):       # radial roads on the far side of the island
            a = h_road + rel
            self.stub((centre[0] + R2 * math.cos(a), centre[1] + R2 * math.sin(a)), a, self.v(2.0, 3.0))
        self.arc(R2, 120, name='Ring')
        self.arc(R1, -60, name='Ring')
        self.go(0.8, 'Ring passed')

    def connector(self):
        """A stretch of city between task zones, shaped by the layout family. Keeps the heading."""
        side = self.rng.choice((-1, 1)) if self.seed else 1
        if self.family == 'ring':
            self.roundabout()
        elif self.family == 'grid':
            self.junction('cross')
            self.go(0.6, 'Block')
            self.stub(self.pos, self.h, 2.5)
            self.arc(1.4, 90 * side, name='Corner')
            self.go(self.v(1.0, 2.5), 'Cross street')
            self.stub(self.pos, self.h, 2.0)
            self.arc(1.4, -90 * side, name='Corner')
            self.go(0.8, 'Block')
        elif self.family == 'organic':
            a, R = self.v(35, 60), self.v(1.5, 2.3)
            self.go(0.8, 'Old town')
            self.arc(R, a * side, name='Old town bend')
            self.stub(self.pos, self.h + side * math.pi / 2, self.v(1.8, 3.0), dead_end=True)
            self.arc(R, -2 * a * side, name='Old town bend')
            self.stub(self.pos, self.h - side * math.pi / 3, self.v(1.8, 3.0), dead_end=True)
            self.arc(R, a * side, name='Old town bend')
            self.go(0.8, 'Old town')
        elif self.family == 'open':                     # competition-like arena: drums beside a straight taped lane
            self.go(0.8, 'Open ground')
            for k in range(self.rng.randint(2, 3) if self.seed else 2):
                q = self.at(1.0 + 1.5 * k, side * (-1) ** k * (CLEAR + 0.3))
                self.cyl('course_drum', q[0], q[1], 0.2, 0.6, '0.95 0.45 0.05')
            self.go(5.0, 'Open ground')
        elif self.family == 'loop':                     # wide track bends; an oval is painted beside them
            a = self.v(30, 45)
            self.go(0.8, 'Track')
            self.arc(3.0, a * side, name='Track bend')
            mx, my = self.pos
            self.stubs.append(_densify([(mx + 3.0 * math.cos(k / 48 * math.tau), my + side * 2.6 + 2.2 * math.sin(k / 48 * math.tau)) for k in range(49)]))
            self.arc(3.0, -2 * a * side, name='Track bend')
            self.arc(3.0, a * side, name='Track bend')
            self.go(0.8, 'Track')
        elif self.family == 'park':
            a, R = self.v(20, 45), self.v(2.0, 3.2)
            self.go(0.8, 'Path')
            self.arc(R, a * side, name='Path bend')
            self.stub(self.pos, self.h + side * math.pi / 2.5, self.v(2.0, 3.5))
            self.arc(R, -2 * a * side, name='Path bend')
            self.arc(R, a * side, name='Path bend')
            self.go(0.8, 'Path')
        elif self.family == 'warehouse':                # aisles crossing the drive lane
            self.junction('cross', 'Aisle crossing')
            self.go(1.0, 'Aisle')
            self.junction('left' if side > 0 else 'right', 'Aisle end')
        else:
            self.junction('left' if side > 0 else 'right', 'Side street')
            self.go(self.v(0.8, 2.0), 'Main road')
            self.junction('right' if side > 0 else 'left', 'Side street')

    def mover(self, fwd, speed, half=1.3, r=0.20, h=0.8, rgb='0.6 0.1 0.7', phase=1, at=None, heading=None, base='dynamic_obstacle'):
        """Kinematic cylinder that walks across the road (tools/simulation/mover_driver.py drives the <igvc:patrol>)."""
        a, b = (self.at(fwd, half * s * phase, pos=at, h=heading) for s in (1, -1))
        name = f'{base}_{len(self.movers) + 1}' if self.movers or base != 'dynamic_obstacle' else base
        geom = f'<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>'
        self.sdf.append(f'    <model name="{name}"><pose>{_f(a[0])} {_f(a[1])} {h / 2:.3f} 0 0 0</pose><link name="link"><gravity>false</gravity><kinematic>true</kinematic>'
                        '<inertial><mass>5.0</mass><inertia><ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>'
                        f'<collision name="c">{geom}</collision><visual name="v">{geom}{_mat(rgb)}</visual></link>'
                        f'<igvc:patrol><speed>{speed:.3f}</speed><loop>true</loop><waypoints><waypoint>{_f(a[0])} {_f(a[1])}</waypoint>'
                        f'<waypoint>{_f(b[0])} {_f(b[1])}</waypoint></waypoints></igvc:patrol></model>\n')
        self.movers.append(dict(name=name, r=r, speed=speed, a=a, b=b))
        self.extra_points += [a, b]

    def blocked_route(self, rejoin_name='Main rejoin'):
        """Block 5: a block on the alternate side, a barrier closes the lane, the route alternate goes round the block."""
        self.go(1.0, 'Main 1')
        lane_from = self.pos
        self.go(2.0, 'Main 2')
        a = lambda f, l: self.at(f, l, pos=lane_from)
        self.box('island_wall', *a(4.0, 1.25), 0.0, 6.0, 0.5, 0.5, '0.55 0.55 0.6', yaw=self.h)
        self.box('median_wall', *a(3.25, -1.25), 0.0, 8.5, 0.5, 0.5, '0.55 0.55 0.6', yaw=self.h)
        self.box('barrier', *a(4.9, 0.0), 0.0, 0.2, 2.0, 0.6, '0.85 0.15 0.1', yaw=self.h, landmark=False)
        self.clear_areas += [(*a(f, 1.25), 0.45) for f in (1.5, 3.0, 4.5, 6.5)]
        alt = [a(0.3, 0.0), a(0.3, 2.6), a(4.0, 2.6), a(7.7, 2.6)]
        self.straight(5.7)
        self.wp(self.pos, rejoin_name)
        self.alternates.append(dict(name='North bypass', alt_for=self.wps[-2][2], rejoin=rejoin_name,
                                    waypoints=[(round(p[0], 3), round(p[1], 3), f'Alt N{i}') for i, p in enumerate(alt)]))
        self.extra_points += [a(0.3, 3.6), a(7.7, 3.6)]

    def decision_zone(self, scen):
        """Block 3: stop at 'Decision Zone Entry', boards 2 m ahead, three branches that rejoin."""
        boards, side, src = F4_SCEN[scen]
        self.go(1.5, 'Decision Lane')
        self.go(1.5, 'Decision Zone Entry')
        for tex, sgn in boards:
            self.board(tex, 2.0, sgn * 0.8)
        zone = self.pos
        q = lambda f, l, n: (round(self.at(f, l)[0], 3), round(self.at(f, l)[1], 3), n)
        self.branches = dict(LEFT=[q(2.0, 2.4, 'Branch Left A'), q(5.0, 2.4, 'Branch Left B')],
                             RIGHT=[q(2.0, -2.4, 'Branch Right A'), q(5.0, -2.4, 'Branch Right B')],
                             STRAIGHT=[q(4.0, 0.0, 'Branch Straight A')])
        self.decision = dict(scenario=scen, side=side, source=src, zone=zone, h=self.h)
        self.clear_areas.append((*self.at(2.0), 2.0))
        self.extra_points += [self.at(2.0, 3.6), self.at(5.0, -3.6)]
        self.go(7.0, 'Decision Rejoin')

    def payload_station(self):
        """Block 7 station en route (layout of comp_arm_carry, objects 0.50 m apart so the rover passes the other pedestal)."""
        self.go(1.5, 'CP: Payload Station yaw=%d' % round(math.degrees(self.h)))
        spot = self.pos
        self.clear_areas.append((*self.at(1.0), 2.0))
        for k, (lat, kind) in enumerate(((0.0, 'cyl'), (0.5, 'box')), start=1):
            x, y = self.at(1.0, lat, pos=spot)
            self.cyl('payload_pedestal', x, y, 0.05, 0.33, '0.2 0.2 0.2')
            name = 'payload_object' if k == 1 else f'payload_object_{k}'
            geom = ('<geometry><cylinder><radius>0.035</radius><length>0.12</length></cylinder></geometry>' if kind == 'cyl'
                    else '<geometry><box><size>0.06 0.06 0.1</size></box></geometry>')
            oh = 0.12 if kind == 'cyl' else 0.10
            self.sdf.append(f'    <model name="{name}"><pose>{_f(x)} {_f(y)} {0.33 + oh / 2:.3f} 0 0 0</pose><link name="link">'
                            '<inertial><mass>0.15</mass><inertia><ixx>0.0002</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.0002</iyy><iyz>0</iyz><izz>0.0002</izz></inertia></inertial>'
                            f'<collision name="c">{geom}</collision><visual name="v">{geom}{_mat("0.9 0.1 0.1")}</visual></link></model>\n')
            self.payloads.append(dict(name=name, x=x, y=y))
        self.wp(self.at(1.0, -(CLEAR + 0.4), pos=spot), 'Pass the pedestals')
        self.straight(2.4)
        self.wp(self.pos, 'Station Exit')

    def parking_bay(self, yaw_deg, approach_from=2.0, exit_back=True):
        """Block 4: P pole, marked slot in front of it. The rover is at the turn-in point; the bay heading is yaw_deg."""
        turn_in = self.pos
        psi = math.radians(yaw_deg)
        u = (math.cos(psi), math.sin(psi))
        slot = (turn_in[0] + approach_from * u[0], turn_in[1] + approach_from * u[1])
        d = PARK_STANDOFF + FOOT_L / 2
        pole = (slot[0] + d * u[0], slot[1] + d * u[1])
        self.wp(turn_in, f'Parking Approach yaw={yaw_deg}')
        self.wps[-1] = (self.wps[-1][0], self.wps[-1][1], f'Parking Approach yaw={yaw_deg}')   # if it was already a lane waypoint: rename
        off = (slot[0] - 0.4 * u[1], slot[1] + 0.4 * u[0])           # placeholder deliberately off: the P sign corrects it
        self.wp(off, f'Parking Bay yaw={yaw_deg}')
        self.post('parking_sign', pole[0], pole[1], 1.0, self.face('b4_sign_parking.png', 0.35, 0.15), yaw=psi)
        size = (round(FOOT_L + 0.32, 2), round(FOOT_W + 0.49, 2))    # ASSUMED marked bay
        self.tape(slot[0], slot[1], size[0], size[1], '0.85 0.85 0.85', yaw=psi, z=0.002)
        for side in (-1, 1):
            x, y = slot[0] - side * (size[1] / 2 + 0.3) * u[1], slot[1] + side * (size[1] / 2 + 0.3) * u[0]
            self.box('slot_side', x, y, 0.0, 0.5, 0.3, 0.5, '0.75 0.55 0.3', yaw=psi)
        self.parking = dict(slot=slot, yaw=psi, size=size, pole=pole)
        self.clear_areas.append((*slot, 2.0))
        self.extra_points += [pole, slot]
        self.path += _densify([turn_in, slot])[1:]
        if exit_back:
            self.path += _densify([slot, turn_in])[1:]
            self.wp(turn_in, 'Parking Exit')

    def finish_zone(self, target, via):
        """Block 6: finish zone rectangle 1.8 x 1.6 m round `target` with 3 posts; `via` is the return route."""
        tx, ty = target
        self.finish = dict(rect=[tx - 0.9, ty - 0.8, tx + 0.9, ty + 0.8], target=[tx, ty], via=[(round(x, 3), round(y, 3), f'Return {i + 1}') for i, (x, y) in enumerate(via)])
        x0, y0, x1, y1 = self.finish['rect']
        self.clear_areas.append((tx, ty, 1.8))
        for x, y, sx, sy in (((x0 + x1) / 2, y0, 1.85, 0.05), ((x0 + x1) / 2, y1, 1.85, 0.05), (x0, (y0 + y1) / 2, 0.05, 1.6), (x1, (y0 + y1) / 2, 0.05, 1.6)):
            self.tape(x, y, sx, sy)
        for px, py in ((x0 - 0.7, y1 - 0.1), (x0 - 0.7, y0 + 0.1), (x1 + 1.0, y0 - 0.15)):
            self.post('finish_post', px, py, 1.0, rgb='0.9 0.9 0.9')
        self.path += _densify([self.wps[-1][:2]] + [(v[0], v[1]) for v in self.finish['via']] + [tuple(target)])
        self.extra_points += [(x0 - 0.9, y0 - 0.4), (x1 + 1.2, y1 + 0.4)]

    # ------------------------------------------------------------------------------------------------ scattered items (seed > 0 only)
    def route_points(self):
        """Centre line plus the decision branches and the alternate, densified."""
        pts = list(self.path)
        for leg in self._side_legs():
            pts += leg
        return pts

    def _side_legs(self):
        """Decision branches and the route alternate as road centre lines."""
        legs = []
        if self.decision:
            back = self.at(7.0, 0.0, pos=self.decision['zone'], h=self.decision['h'])
            legs = [[self.decision['zone']] + [(w[0], w[1]) for w in v] + [back] for v in self.branches.values()]
        legs += [[(w[0], w[1]) for w in a['waypoints']] for a in self.alternates]
        return [_densify(seq) for seq in legs]

    def _open_index(self, margin=2.0):
        """A random route point on open straight road: away from narrow zones, movers, signs, bay, decision zone, station and start."""
        busy = [((m['a'][0] + m['b'][0]) / 2, (m['a'][1] + m['b'][1]) / 2) for m in self.movers] + [(s[0], s[1]) for s in self.stops]
        busy += [(p['x'], p['y']) for p in self.payloads] + ([self.signal] if self.signal else []) + ([self.parking['slot']] if self.parking else [])
        busy += ([self.decision['zone']] if self.decision else []) + self.breakers
        for _ in range(200):
            i = self.rng.randrange(len(self.path))
            p = self.path[i]
            a, b = self.path[max(i - 2, 0)], self.path[min(i + 2, len(self.path) - 1)]
            h = math.atan2(b[1] - a[1], b[0] - a[0])
            if math.hypot(*p) < 2.5 or any(math.hypot(p[0] - c[0], p[1] - c[1]) < margin for c in busy):
                continue
            if any(rect_dist(p, z) < 1.5 for z in self.narrow):
                continue
            if any(o[0] == 'box' and '_wall' in o[1] and rect_point_dist(p, o) < 1.5 for o in self.statics):
                continue
            c = self.path[min(i + 8, len(self.path) - 1)]
            h2 = math.atan2(c[1] - p[1], c[0] - p[0])
            if i < len(self.path) - 8 and abs(math.atan2(math.sin(h2 - h), math.cos(h2 - h))) > 0.15:
                continue
            return p, h
        return None

    def _free(self, p, r, road_clear, solid_clear=0.2, wp_clear=0.8):
        """True when a disc (p, r) stays road_clear from every road centre line and away from waypoints and other solids."""
        for road in [self.route_points()] + (self.stubs if road_clear >= self.rw else []):
            if any(math.hypot(p[0] - q[0], p[1] - q[1]) - r < road_clear for q in road):
                return False
        if any(math.hypot(p[0] - w[0], p[1] - w[1]) < wp_clear + r for w in self.wps):
            return False
        return all(solid_dist(p, o) >= r + solid_clear for o in self.statics)

    def _beside(self, r, extra_lo, extra_hi, **kw):
        """A free spot beside the road: (point, heading, lateral) or None. The disc radius r clears the kerb by extra_lo..extra_hi."""
        for _ in range(40):
            got = self._open_index(1.5)
            if got is None:
                return None
            p, h = got
            lat = (self.rw + r + self.rng.uniform(extra_lo, extra_hi)) * self.rng.choice((-1, 1))
            q = (p[0] - math.sin(h) * lat, p[1] + math.cos(h) * lat)
            if self._free(q, r, self.rw, **kw):
                return q, h, lat
        return None

    def _on_road(self, spread=0.7):
        got = self._open_index()
        if got is None:
            return None
        p, h = got
        off = self.rng.uniform(-spread, spread) * self.rw
        return (p[0] - math.sin(h) * off, p[1] + math.cos(h) * off), h

    def _colour(self):
        r = self.rng
        return f'{r.uniform(0.15, 0.85):.2f} {r.uniform(0.15, 0.75):.2f} {r.uniform(0.1, 0.7):.2f}'

    # every _item_<name> places ONE item and returns a description, or None when there is no legal place
    def _item_kerb_bump(self):
        got = self._on_road(0.3)
        if not got:
            return None
        (x, y), h = got
        sx, sy, z = self.rng.uniform(0.08, 0.2), self.rng.uniform(0.4, 1.0), self.rng.uniform(0.02, 0.04)
        self.sdf.append(CW.box(self._name('kerb_bump'), x, y, z / 2, sx, sy, z, self._colour(), yaw=h, mu=0.9))
        return f'{sx:.2f} x {sy:.2f} m, {z * 100:.1f} cm high at ({x:.2f}, {y:.2f})'

    def _item_friction_patch(self):
        got = self._on_road(0.3)
        if not got:
            return None
        (x, y), h = got
        mu = self.rng.choice((self.rng.uniform(0.3, 0.5), self.rng.uniform(1.1, 1.4)))
        self.sdf.append(CW.box(self._name('friction_patch'), x, y, 0.0015, self.rng.uniform(0.8, 1.6), self.rng.uniform(0.8, 1.4), 0.003, self._colour(), yaw=h, mu=mu))
        return f'mu {mu:.2f} at ({x:.2f}, {y:.2f})'

    def _item_cross_slope(self):
        got = self._open_index(2.5)
        if not got:
            return None
        p, h = got
        tilt = math.radians(self.rng.uniform(1.0, 1.6)) * self.rng.choice((-1, 1))
        w = 1.3
        z = w / 2 * math.sin(abs(tilt)) - 0.01
        geom = f'<geometry><box><size>1.6 {w} 0.02</size></box></geometry>'
        self.sdf.append(f'    <model name="{self._name("cross_slope")}"><static>true</static><pose>{_f(p[0])} {_f(p[1])} {_f(z)} {tilt:.5f} 0 {h:.5f}</pose><link name="l">'
                        f'<collision name="c">{geom}</collision><visual name="v">{geom}{_mat("0.4 0.4 0.4")}</visual></link></model>\n')
        return f'{math.degrees(tilt):+.1f} deg at ({p[0]:.2f}, {p[1]:.2f})'

    def _item_manhole(self):
        got = self._on_road()
        if not got:
            return None
        (x, y), _ = got
        r = self.rng.uniform(0.15, 0.3)
        self.disc('manhole', x, y, r, 0.008, '0.18 0.18 0.18', mu=0.6)
        return f'r {r:.2f} m at ({x:.2f}, {y:.2f})'

    def _item_pothole(self):
        """The ground plane cannot be cut: a pothole is a dark patch with a 1 cm broken rim on one side (the wheels feel an edge)."""
        got = self._on_road()
        if not got:
            return None
        (x, y), h = got
        r = self.rng.uniform(0.12, 0.25)
        self.tape(x, y, 2 * r, 1.6 * r, '0.04 0.04 0.04', yaw=h + self.rng.uniform(-1, 1), z=0.003)
        self.sdf.append(CW.box(self._name('pothole_rim'), x + r * math.cos(h), y + r * math.sin(h), 0.006, 0.05, 1.4 * r, 0.012, '0.2 0.2 0.2', yaw=h, mu=0.9))
        return f'r {r:.2f} m at ({x:.2f}, {y:.2f})'

    def _item_puddle(self):
        got = self._on_road()
        if not got:
            return None
        (x, y), _ = got
        r = self.rng.uniform(0.25, 0.55)
        self.disc('puddle', x, y, r, 0.002, '0.10 0.13 0.18', mu=self.rng.uniform(0.4, 0.6), extra='<specular>0.9 0.9 0.9 1</specular>')
        return f'r {r:.2f} m at ({x:.2f}, {y:.2f})'

    def _item_debris(self):
        got = self._on_road(0.9)
        if not got:
            return None
        (x, y), h = got
        s, z = self.rng.uniform(0.02, 0.08), self.rng.uniform(0.008, 0.025)
        self.sdf.append(CW.box(self._name('debris'), x, y, z / 2, s, s * self.rng.uniform(0.5, 1.5), z, self._colour(), yaw=self.rng.uniform(-3, 3)))
        return f'{s * 100:.0f} cm at ({x:.2f}, {y:.2f})'

    def _item_road_arrow(self):
        got = self._on_road(0.15)
        if not got:
            return None
        (x, y), h = got
        white = '0.9 0.9 0.9'
        turn = self.rng.choice((0.0, 1.57, -1.57))
        self.tape(x, y, 0.5, 0.08, white, yaw=h)
        tip = (x + 0.25 * math.cos(h), y + 0.25 * math.sin(h))
        for s in (-1, 1):
            a = h + turn + s * 2.5
            self.tape(tip[0] + 0.11 * math.cos(a), tip[1] + 0.11 * math.sin(a), 0.22, 0.07, white, yaw=a)
        return f'at ({x:.2f}, {y:.2f})'

    def _item_road_text(self):
        got = self._on_road(0.1)
        if not got:
            return None
        (x, y), h = got
        tex = '<pbr><metal><albedo_map>../textures/finale_road_slow.png</albedo_map></metal></pbr>'
        self.tape(x, y, 1.0, 0.5, '1 1 1', yaw=h - math.pi / 2, z=0.003, extra=tex)
        return f'SLOW at ({x:.2f}, {y:.2f})'

    def _item_shadow_patch(self):
        got = self._on_road(1.0)
        if not got:
            return None
        (x, y), h = got
        g = self.rng.uniform(0.08, 0.22)
        self.tape(x, y, self.rng.uniform(0.6, 2.0), self.rng.uniform(0.5, 1.5), f'{g:.2f} {g:.2f} {g + 0.02:.2f}', yaw=h + self.rng.uniform(-0.6, 0.6), z=0.001)
        return f'at ({x:.2f}, {y:.2f})'

    def _intrude(self, r, make, what):
        """In the road, beside the centre line: the straight line is blocked and the rover has to move over."""
        for _ in range(30):
            got = self._open_index()
            if got is None:
                return None
            p, h = got
            lat = (r + self.rng.uniform(0.25, 0.45)) * self.rng.choice((-1, 1))
            q = (p[0] - math.sin(h) * lat, p[1] + math.cos(h) * lat)
            if self._free(q, r, 0.22, wp_clear=0.9):
                make(q, h)
                return f'{what} at ({q[0]:.2f}, {q[1]:.2f}), {abs(lat):.2f} m off the centre line'
        return None

    def _item_clutter_box(self):
        sx, sy, h, c, yw = self.rng.uniform(0.2, 0.4), self.rng.uniform(0.2, 0.4), self.rng.uniform(0.35, 0.8), self._colour(), self.rng.uniform(-0.8, 0.8)
        return self._intrude(math.hypot(sx, sy) / 2, lambda q, hd: self.box('clutter_box', q[0], q[1], 0.0, sx, sy, h, c, yaw=hd + yw, landmark=False), 'box')

    def _item_clutter_barrel(self):
        r, h, c = self.rng.uniform(0.12, 0.22), self.rng.uniform(0.5, 0.9), self._colour()
        return self._intrude(r, lambda q, hd: self.cyl('clutter_barrel', q[0], q[1], r, h, c, landmark=False), 'barrel')

    def _item_clutter_pole(self):
        h, c = self.rng.uniform(0.6, 1.4), self._colour()
        return self._intrude(PLATE / 2, lambda q, hd: self.post('clutter_pole', q[0], q[1], h, rgb=c), 'thin pole')

    def _item_cone_group(self):
        n = self.rng.randint(2, 4)
        return self._intrude(0.12, lambda q, hd: [self.cyl('cone', q[0] + 0.3 * k * math.cos(hd), q[1] + 0.3 * k * math.sin(hd), 0.10, 0.5, '0.95 0.45 0.05', landmark=False)
                                                  for k in range(n)], f'{n} cones')

    def _item_lane_closure(self):
        """Construction barriers close one side of the road from lat 0.25 m outwards."""
        for _ in range(30):
            got = self._open_index(2.0)
            if not got:
                return None
            p, h = got
            side = self.rng.choice((-1, 1))
            L = self.rng.uniform(0.8, 1.8)
            lat = side * (0.25 + (self.rw - 0.25) / 2)
            at = lambda f, l: (p[0] + math.cos(h) * f - math.sin(h) * l, p[1] + math.sin(h) * f + math.cos(h) * l)
            if not all(self._free(at(f, lat), 0.1, 0.22, wp_clear=0.7) for f in (0.0, L / 2, L)):
                continue
            for f in (0.0, L):
                self.box('works_barrier', *at(f, lat), 0.0, 0.08, self.rw - 0.25, 0.45, '0.95 0.35 0.05', yaw=h, landmark=False)
            for k in range(1, int(L / 0.4)):
                self.cyl('cone', *at(k * 0.4, side * 0.35), 0.10, 0.5, '0.95 0.45 0.05', landmark=False)
            return f'{L:.1f} m at ({p[0]:.2f}, {p[1]:.2f})'
        return None

    def _item_parked_car(self):
        L, W, H, c = self.rng.uniform(0.8, 1.3), self.rng.uniform(0.4, 0.55), self.rng.uniform(0.35, 0.55), self._colour()
        for _ in range(25):
            got = self._open_index(2.0)
            if not got:
                return None
            p, h = got
            lat = (self.rw + 0.05 + W / 2 + self.rng.uniform(0.0, 0.15)) * self.rng.choice((-1, 1))
            q = (p[0] - math.sin(h) * lat, p[1] + math.cos(h) * lat)
            ends = [(q[0] + s * L / 2 * math.cos(h), q[1] + s * L / 2 * math.sin(h)) for s in (-1, 0, 1)]
            if all(self._free(e, W / 2, self.rw, solid_clear=0.05, wp_clear=0.5) for e in ends):
                self.box('parked_car', q[0], q[1], 0.0, L, W, H, c, yaw=h)
                self.box('car_cabin', q[0], q[1], H, L * 0.5, W * 0.9, 0.18, '0.2 0.25 0.3', yaw=h, solid=False)
                return f'{L:.2f} x {W:.2f} x {H:.2f} m at ({q[0]:.2f}, {q[1]:.2f})'
        return None

    def _item_bollards(self):
        got = self._beside(0.1, 0.0, 0.1, wp_clear=0.4)
        if not got:
            return None
        q, h, _ = got
        n, c = self.rng.randint(3, 5), self.rng.choice(('0.9 0.8 0.1', '0.15 0.15 0.15', '0.85 0.85 0.85'))
        placed = 0
        for k in range(n):
            p = (q[0] + 0.5 * k * math.cos(h), q[1] + 0.5 * k * math.sin(h))
            if self._free(p, 0.05, self.rw, solid_clear=0.05, wp_clear=0.4):
                self.cyl('bollard', p[0], p[1], 0.05, self.rng.uniform(0.35, 0.6), c)
                placed += 1
        return f'{placed} from ({q[0]:.2f}, {q[1]:.2f})' if placed else None

    def _item_bin(self):
        r = self.rng.uniform(0.12, 0.2)
        got = self._beside(r, 0.05, 0.5)
        if not got:
            return None
        self.cyl('bin', *got[0], r, self.rng.uniform(0.4, 0.7), self.rng.choice(('0.1 0.35 0.15', '0.1 0.2 0.5', '0.25 0.25 0.25')))
        return f'at ({got[0][0]:.2f}, {got[0][1]:.2f})'

    def _item_bus_shelter(self):
        got = self._beside(0.8, 0.05, 0.4)
        if not got:
            return None
        (x, y), h, lat = got
        out = 1 if lat > 0 else -1
        back = (x - math.sin(h) * out * 0.35, y + math.cos(h) * out * 0.35)
        self.box('shelter_back', *back, 0.0, 1.4, 0.05, 1.1, '0.4 0.55 0.65', yaw=h)
        for s in (-1, 1):
            self.cyl('shelter_post', x + 0.65 * s * math.cos(h), y + 0.65 * s * math.sin(h), 0.045, 1.2, '0.3 0.3 0.3')
        self.box('shelter_roof', x, y, 1.2, 1.5, 0.8, 0.05, '0.2 0.3 0.4', yaw=h, solid=False)
        return f'at ({x:.2f}, {y:.2f})'

    def _item_lamp_post(self):
        got = self._beside(PLATE / 2, 0.02, 0.3, wp_clear=0.4)
        if not got:
            return None
        h = self.rng.uniform(1.8, 2.6)
        head = f'<visual name="head"><pose>0 0 {h / 2:.2f} 0 0 0</pose><geometry><sphere><radius>0.09</radius></sphere></geometry>{_mat("1 0.95 0.7")}</visual>'
        self.post('lamp_post', *got[0], h, head, rgb='0.25 0.25 0.28')
        return f'{h:.1f} m at ({got[0][0]:.2f}, {got[0][1]:.2f})'

    def _item_tree(self):
        r = self.rng.uniform(0.045, 0.09)
        got = self._beside(0.2, 0.1, 0.8, wp_clear=0.4)
        if not got:
            return None
        x, y = got[0]
        trunk = self.rng.uniform(0.9, 1.3)
        self.cyl('tree_trunk', x, y, r, trunk, '0.35 0.22 0.1')
        self.cyl('tree_crown', x, y, self.rng.uniform(0.25, 0.5), self.rng.uniform(0.3, 0.6), '0.1 0.45 0.12', z0=trunk, solid=False, collide=False)
        return f'trunk {2 * r * 100:.0f} cm at ({x:.2f}, {y:.2f})'

    def _item_person_standing(self):
        r, h = self.rng.uniform(0.15, 0.22), self.rng.uniform(1.4, 1.8)
        spots = [(p, hd) for p, hd in self.zebras]
        for p, hd in self.rng.sample(spots, len(spots)):      # waiting at a zebra crossing when there is one
            s = self.rng.choice((-1, 1))
            q = (p[0] - math.sin(hd) * s * (self.rw + r + 0.1), p[1] + math.cos(hd) * s * (self.rw + r + 0.1))
            if self._free(q, r, self.rw, solid_clear=0.05, wp_clear=0.5):
                break
        else:
            got = self._beside(r, 0.05, 0.6)
            if not got:
                return None
            q = got[0]
        self.cyl('person', q[0], q[1], r, h, self._colour(), landmark=False)
        return f'at ({q[0]:.2f}, {q[1]:.2f})'

    def _item_red_object(self):
        got = self._beside(0.15, 0.1, 0.8)
        if not got:
            return None
        h = self.rng.uniform(0.12, 0.45)
        self.box('red_distractor', *got[0], 0.0, 0.2, 0.2, h, '0.9 0.08 0.08', yaw=got[1], landmark=False)
        return f'{h:.2f} m high at ({got[0][0]:.2f}, {got[0][1]:.2f})'

    def _item_reversed_sign(self):
        got = self._beside(PLATE / 2, 0.1, 0.8)
        if not got:
            return None
        tex = self.rng.choice(('sign_stop.png', 'sign_speed_20.png'))
        self.post('distractor_sign', *got[0], 1.4, self.face(tex, 0.4, 0.0), yaw=got[1] + math.pi)
        return f'{tex}, facing away, at ({got[0][0]:.2f}, {got[0][1]:.2f})'

    def _item_off_route_qr(self):
        far = self.decision['zone'] if self.decision else None
        for _ in range(20):
            got = self._beside(PLATE / 2, 0.6, 1.2)
            if not got:
                return None
            q, h, _ = got
            if far is None or math.hypot(q[0] - far[0], q[1] - far[1]) > 10.0:
                self.post('distractor_qr', q[0], q[1], 0.84, self.face('b3_qr_right.png', 0.36, 0.18, emissive=0.18), yaw=h + self.rng.uniform(-0.3, 0.3))
                return f'route=RIGHT at ({q[0]:.2f}, {q[1]:.2f})'
        return None

    def _overhead(self, base, z0, depth):
        got = self._open_index()
        if not got:
            return None
        p, h = got
        for side in (-1, 1):
            q = (p[0] - math.sin(h) * side * (self.rw + 0.4), p[1] + math.cos(h) * side * (self.rw + 0.4))
            if self._free(q, PLATE / 2, self.rw, solid_clear=0.05, wp_clear=0.3):
                self.post(base + '_post', q[0], q[1], z0 + depth)
        self.box(base, p[0], p[1], z0, 0.05, 2 * self.rw + 0.9, depth, self._colour(), yaw=h, solid=False)
        return f'underside {z0:.2f} m at ({p[0]:.2f}, {p[1]:.2f})'

    def _item_hanging_board(self):
        return self._overhead('hanging_board', self.rng.uniform(ROVER_TOP + 0.1, ROVER_TOP + 0.35), 0.3)

    def _item_gantry(self):
        return self._overhead('sign_gantry', self.rng.uniform(1.2, 1.6), 0.35)

    def _item_pedestrian_crossing(self):
        """A person who walks to and fro across a zebra crossing on the route (one is painted if the map has none free)."""
        def usable(p, h):
            half = self.rw + 0.45
            ends = [(p[0] - math.sin(h) * s * half, p[1] + math.cos(h) * s * half) for s in (-1, 1)]
            return (math.hypot(*p) > 3.0 and min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in self.path) < 0.2
                    and all(math.hypot(p[0] - (m['a'][0] + m['b'][0]) / 2, p[1] - (m['a'][1] + m['b'][1]) / 2) > 2.5 for m in self.movers)
                    and all(solid_dist(e, o) > 0.25 for e in ends for o in self.statics))
        clear = [z for z in self.zebras if usable(*z)]
        if clear:
            p, h = self.rng.choice(clear)
        else:
            for _ in range(20):
                got = self._open_index(2.5)
                if got and usable(*got):
                    p, h = got
                    self.zebra(p, h)
                    break
            else:
                return None
        speed = self.rng.uniform(0.1, 0.35)
        self.mover(0.0, speed, half=self.rw + 0.45, r=self.rng.uniform(0.14, 0.2), h=self.rng.uniform(1.4, 1.8), rgb=self._colour(),
                   phase=self.rng.choice((-1, 1)), at=p, heading=h, base='pedestrian')
        return f'{speed:.2f} m/s at ({p[0]:.2f}, {p[1]:.2f})'

    def add_items(self):
        for name, (prob, lo, hi) in ITEMS.items():
            if self.rng.random() >= prob:
                continue
            for _ in range(self.rng.randint(lo, hi)):
                before = (len(self.sdf), len(self.statics), len(self.circles), len(self.walls))
                desc = getattr(self, f'_item_{name}')()
                if desc is None:
                    self.impossible.append(f'{name}: no legal place found (seed {self.seed})')
                    break
                # every solid item must leave the route passable (two legal items can close a road together): otherwise take it out and say so
                if len(self.statics) > before[1] and self.reachable() is not None:
                    del self.sdf[before[0]:], self.statics[before[1]:], self.circles[before[2]:], self.walls[before[3]:]
                    self.impossible.append(f'{name}: would block the route, removed (seed {self.seed}): {desc}')
                    continue
                self.item_count[name] = self.item_count.get(name, 0) + 1
                self.extremities.append(f'{name}: {desc}')

    def reachable(self, res=0.1):
        """Grid search: every leg start -> waypoint -> waypoint (also each branch and the alternate) has a way for a disc of the footprint
        half width + 3 cm through the static solids. Movers, decision branches not taken and the deliberate barrier are handled: the barrier
        route is checked through its alternate. Returns None or the first blocked leg."""
        r = FOOT_W / 2 + 0.03
        blocked = set()
        for o in self.statics:
            cx, cy = o[2], o[3]
            ext = (math.hypot(o[4], o[5]) if o[0] == 'box' else o[4]) + r
            for i in range(int((cx - ext) / res) - 1, int((cx + ext) / res) + 2):
                for j in range(int((cy - ext) / res) - 1, int((cy + ext) / res) + 2):
                    if solid_dist((i * res, j * res), o) < r:
                        blocked.add((i, j))
        pts = [w[:2] for w in self.wps] + [p[:2] for v in self.branches.values() for p in v]
        if self.finish:
            pts += [w[:2] for w in self.finish['via']] + [tuple(self.finish['target'])]
        xs, ys = [p[0] for p in pts] + [0.0], [p[1] for p in pts] + [0.0]
        lo = (int((min(xs) - 4) / res), int((min(ys) - 4) / res))
        hi = (int((max(xs) + 4) / res), int((max(ys) + 4) / res))
        # the parking placeholder waypoint is deliberately off the bay (the P sign corrects it): check the real slot instead
        spot = lambda w: self.parking['slot'] if self.parking and w[2].startswith('Parking Bay') else w[:2]
        seqs = [[(0.0, 0.0)] + [spot(w) for w in self.wps]]
        for a in self.alternates:           # replace the closed stretch by the alternate
            names = [w[2] for w in self.wps]
            i, j = names.index(a['alt_for']), names.index(a['rejoin'])
            seqs[0] = [(0.0, 0.0)] + [spot(w) for w in self.wps[:i + 1]] + [w[:2] for w in a['waypoints']] + [spot(w) for w in self.wps[j:]]
        if self.decision:
            seqs += [[self.decision['zone']] + [w[:2] for w in v] for v in self.branches.values()]
        if self.finish:
            seqs.append([self.wps[-1][:2]] + [w[:2] for w in self.finish['via']] + [tuple(self.finish['target'])])
        cell = lambda p: (round(p[0] / res), round(p[1] / res))
        for seq in seqs:
            for a, b in zip(seq, seq[1:]):
                s, g = cell(a), cell(b)
                if g in blocked:
                    return (a, b)
                near = max(abs(s[0] - g[0]), abs(s[1] - g[1]))
                seen, todo = {s}, deque([s])
                while todo and g not in seen:
                    c = todo.popleft()
                    for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        n = (c[0] + d[0], c[1] + d[1])
                        # a detour, not a different way round the city: stay near the leg
                        if (n in seen or n in blocked or not (lo[0] <= n[0] <= hi[0] and lo[1] <= n[1] <= hi[1])
                                or max(abs(n[0] - g[0]), abs(n[1] - g[1])) > near + int(2.0 / res)):
                            continue
                        seen.add(n)
                        todo.append(n)
                if g not in seen:
                    return (a, b)
        return None

    # ------------------------------------------------------------------------------------------------ city dressing, perimeter and outputs
    def add_buildings(self):
        """What stands between the roads, by family: buildings, drums, tyre stacks, trees and hedges, or storage racks; set back from the road
        (ASSUMED 0.5-1.2 m), so the LiDAR sees real fronts."""
        x0, y0, x1, y1 = self.bnd
        kind = STYLE[self.family][0]
        step = dict(buildings=(2.3, 2.3), drums=(4.5, 4.5), tyres=(3.2, 3.2), trees=(2.6, 2.6), racks=(3.0, 2.0))[kind]
        pts = self.route_points() + [p for s in self.stubs for p in s]
        rng = random.Random(f'blocks:{self.case}:{self.seed}')
        movers = [p for m in self.movers for p in _densify([m['a'], m['b']])]
        x = x0 + 1.2
        while x < x1 - 1.0:
            y = y0 + 1.2
            while y < y1 - 1.0:
                jit = 0.0 if kind == 'racks' else 0.4
                c = (x + rng.uniform(-jit, jit), y + rng.uniform(-jit, jit))
                y += step[1]
                round_one = kind in ('drums', 'tyres') or (kind == 'trees' and rng.random() < 0.6)
                if kind == 'buildings':
                    sx, sy, h = rng.uniform(0.8, 1.7), rng.uniform(0.8, 1.7), rng.uniform(0.8, 2.2)
                    tone = rng.choice(('0.62 0.42 0.32', '0.75 0.70 0.58', '0.50 0.55 0.62', '0.70 0.55 0.45', '0.55 0.60 0.50'))
                elif kind == 'racks':
                    sx, sy, h, tone = 2.2, 0.55, rng.uniform(1.2, 1.9), rng.choice(('0.15 0.25 0.55', '0.75 0.40 0.08', '0.45 0.45 0.47'))
                elif round_one:
                    r = dict(drums=rng.uniform(0.2, 0.3), tyres=0.3, trees=rng.uniform(0.045, 0.12))[kind]
                    h = dict(drums=rng.uniform(0.6, 0.9), tyres=rng.uniform(0.4, 0.55), trees=rng.uniform(1.0, 1.4))[kind]
                    tone = dict(drums='0.15 0.30 0.70', tyres='0.06 0.06 0.06', trees='0.35 0.22 0.10')[kind]
                    sx = sy = 2 * r
                else:                                        # hedge
                    sx, sy, h, tone = rng.uniform(0.6, 1.8), rng.uniform(0.3, 0.6), rng.uniform(0.35, 0.6), '0.12 0.38 0.12'
                need = self.rw + rng.uniform(0.5, 1.2)
                o = ('box', '', c[0], c[1], sx / 2, sy / 2, 0.0)
                if not (c[0] - sx / 2 > x0 + 0.2 and c[0] + sx / 2 < x1 - 0.2 and c[1] - sy / 2 > y0 + 0.2 and c[1] + sy / 2 < y1 - 0.2):
                    continue
                if any(rect_point_dist(p, o) < need for p in pts) or any(rect_point_dist(p, o) < 0.5 for p in movers):
                    continue
                if any(rect_point_dist((a, b), o) < r_ for a, b, r_ in self.clear_areas):
                    continue
                if any(rect_point_dist((s[2], s[3]), o) < (s[4] if s[0] == 'circle' else math.hypot(s[4], s[5])) + 0.3 for s in self.statics):
                    continue
                if round_one:
                    self.cyl('building', c[0], c[1], sx / 2, h, tone)
                    if kind == 'trees':
                        self.cyl('tree_crown', c[0], c[1], rng.uniform(0.3, 0.55), rng.uniform(0.4, 0.7), '0.1 0.45 0.12', z0=h, solid=False, collide=False)
                else:
                    self.box('building', c[0], c[1], 0.0, sx, sy, h, tone)
                self.buildings += 1
            x += step[0]

    def add_road_edges(self):
        """Lane tape / kerb on both sides of every road; points inside another road (junctions) and in clear areas are dropped. Seeded maps
        also get faded, broken and missing stretches."""
        roads = [self.path] + self.stubs + self._side_legs()
        cell = {}
        for p in (p for road in roads for p in road):
            cell.setdefault((int(p[0] // 1.5), int(p[1] // 1.5)), []).append(p)

        def on_road(q):
            cx, cy = int(q[0] // 1.5), int(q[1] // 1.5)
            return any((q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2 < (self.rw - 0.03) ** 2
                       for i in (-1, 0, 1) for j in (-1, 0, 1) for p in cell.get((cx + i, cy + j), ()))

        walls = [o for o in self.statics if o[0] == 'box']
        kerbed = STYLE[self.family][1]
        segs = []
        for road in roads:
            for side in (-1, 1):
                run = []
                for i in range(len(road)):
                    a, b = road[max(i - 1, 0)], road[min(i + 1, len(road) - 1)]
                    d = math.hypot(b[0] - a[0], b[1] - a[1])
                    q = None
                    if d > 1e-6:
                        q = (road[i][0] - side * self.rw * (b[1] - a[1]) / d, road[i][1] + side * self.rw * (b[0] - a[0]) / d)
                        if (on_road(q) or any((q[0] - x) ** 2 + (q[1] - y) ** 2 < r * r for x, y, r in self.clear_areas)
                                or any(rect_dist(q, z) < 0.15 for z in self.narrow) or any(rect_point_dist(q, w) < 0.12 for w in walls)):
                            q = None
                    if q:
                        run.append(q)
                    if (not q or i == len(road) - 1) and run:
                        segs += _simplify(run)
                        run = []
        rng = random.Random(f'marks:{self.case}:{self.seed}')
        link = []
        for k, (x0, y0, x1, y1) in enumerate(segs):
            L, a = math.hypot(x1 - x0, y1 - y0), math.atan2(y1 - y0, x1 - x0)
            roll = rng.random() if self.seed else 1.0
            if roll < 0.06 and L > 0.8:                     # missing stretch: no tape, no kerb, no soft wall
                continue
            rgb = '0.5 0.5 0.47' if roll < 0.2 else '0.92 0.92 0.88'          # faded paint
            parts = [(x0, y0, x1, y1)]
            if 0.2 <= roll < 0.3 and L > 1.0:               # broken (dashed) line
                n = int(L / 0.5)
                parts = [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n, x0 + (x1 - x0) * (i + 0.6) / n, y0 + (y1 - y0) * (i + 0.6) / n) for i in range(n)]
            for j, (ax, ay, bx, by) in enumerate(parts):
                if self.family == 'park':                      # irregular, worn path edge
                    ax, ay, bx, by = (v + rng.uniform(-0.08, 0.08) for v in (ax, ay, bx, by))
                hz = KERB_H if kerbed else 0.004
                pose = f'<pose>{_f((ax + bx) / 2)} {_f((ay + by) / 2)} {hz / 2} 0 0 {math.atan2(by - ay, bx - ax):.5f}</pose>'
                geom = f'<geometry><box><size>{math.hypot(bx - ax, by - ay) + 0.02:.3f} 0.06 {hz}</size></box></geometry>'
                col = f'<collision name="c{k}_{j}">{pose}{geom}</collision>' if kerbed else ''
                link.append(f'{col}<visual name="v{k}_{j}">{pose}{geom}{_mat(rgb)}</visual>')
            self.soft.append([x0, y0, x1, y1])
        self.sdf.append('    <model name="road_kerbs"><static>true</static><link name="l">' + ''.join(link) + '</link></model>\n')

    def finalize(self):
        """Hard boundary = bounding box of everything + margin; buildings, kerbs and tape; a soft wall stands just outside the boundary."""
        xs = [p[0] for p in self.path + self.extra_points] + [w[0] for w in self.wps] + [-1.0]
        ys = [p[1] for p in self.path + self.extra_points] + [w[1] for w in self.wps]
        x0, y0, x1, y1 = self.bnd = (round(min(xs) - 1.6, 2), round(min(ys) - 2.0, 2), round(max(xs) + 1.6, 2), round(max(ys) + 2.0, 2))
        self.add_buildings()
        self.add_road_edges()
        blocked = self.reachable()
        if blocked:
            self.impossible.append(f'ROUTE BLOCKED in the grid check between {blocked[0]} and {blocked[1]} (seed {self.seed})')
        t, h = PERIM['T'], PERIM['H']
        for cx, cy, sx, sy in (((x0 + x1) / 2, y0 - t / 2, x1 - x0 + 2 * t, t), ((x0 + x1) / 2, y1 + t / 2, x1 - x0 + 2 * t, t),
                               (x0 - t / 2, (y0 + y1) / 2, t, y1 - y0), (x1 + t / 2, (y0 + y1) / 2, t, y1 - y0)):
            self.box('perimeter_wall', cx, cy, 0.0, sx, sy, h, '0.75 0.75 0.80')
        return self

    def boundary(self):
        return self.bnd

    def length(self):
        d = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.path, self.path[1:]))
        return d + (8.0 if self.branches else 0.0) + (12.0 if self.alternates else 0.0)

    def world_text(self):
        x0, y0, x1, y1 = self.boundary()
        gx, gy, w, h = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 + 4.0, y1 - y0 + 4.0
        amb, sun, bg, direction = LIGHTING[self.light]
        rain, fog = self.rain_fog()
        if rain or fog:                                               # overcast sky: less sun, grey background
            sun = ' '.join(f'{float(c) * 0.6:.2f}' for c in sun.split()[:3]) + ' 1'
            bg = '0.70 0.72 0.75 1' if fog else '0.45 0.48 0.52 1'
        head = CW.HEAD.replace('<sdf version="1.8">', f'<sdf version="1.8" xmlns:igvc="{NS}">')
        head = head.replace('<?xml version="1.0" ?>', f'<?xml version="1.0" ?>\n<!-- generated by tools/sim/finale_maps.py ({self.case}, seed {self.seed}, {self.light}, {self.weather}); '
                            'ASSUMED layout (no published arena); do not edit by hand -->')
        head = head.split('<scene>')[0] + (f'<scene><ambient>{amb}</ambient><background>{bg}</background><shadows>true</shadows></scene>\n'
                                           f'    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose><diffuse>{sun}</diffuse>'
                                           f'<specular>0.3 0.3 0.3 1</specular><direction>{direction}</direction></light>\n')
        geom = f'<geometry><plane><normal>0 0 1</normal><size>{w:.1f} {h:.1f}</size></plane></geometry>'
        mu = RAIN[rain][1] if rain else 0.9
        colour = STYLE[self.family][2]
        spec = ''
        if rain:                                                      # wet ground: darker and shinier
            colour = ' '.join(f'{float(c) * 0.6:.2f}' for c in colour.split())
            spec = '<specular>0.7 0.7 0.75 1</specular>'
        ground = (f'    <model name="ground_plane"><static>true</static><pose>{gx:.3f} {gy:.3f} 0 0 0 0</pose><link name="link">'
                  f'<collision name="collision">{geom}<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>'
                  f'<visual name="visual">{geom}{_mat(colour, spec)}</visual></link></model>\n')
        return head + ground + self.lamp_text() + self.weather_text() + ''.join(self.sdf) + '  </world>\n</sdf>\n'

    def lamp_text(self):
        """Ceiling lamps (light pools) over the road for the indoor and mixed lighting; at most 12, no shadows (render cost)."""
        colours = LAMPS.get(self.light)
        if not colours:
            return ''
        step = max(6.0, len(self.path) * 0.1 / 12)
        out, k = '', 0
        for i in range(0, len(self.path), int(step / 0.1)):
            x, y = self.path[i]
            out += (f'    <light type="point" name="lamp_{k}"><pose>{_f(x)} {_f(y)} 3.2 0 0 0</pose><cast_shadows>false</cast_shadows><diffuse>{colours[k % len(colours)]}</diffuse>'
                    '<specular>0.2 0.2 0.2 1</specular><attenuation><range>9</range><constant>0.4</constant><linear>0.12</linear><quadratic>0.04</quadratic></attenuation></light>\n')
            k += 1
        return out

    def rain_fog(self):
        parts = ['rain', 'fog'] if self.weather == 'rain+fog' else [self.weather]
        return next((p for p in parts if p in RAIN), None), next((p for p in parts if p in FOG), None)

    def weather_text(self):
        """Particle emitters. gz-rendering 8 has no fog API, so SDF <fog> would be ignored: fog is also made of particles (large, slow,
        transparent). The gpu_lidar sees particles with particle_scatter_ratio, which gives a few false near returns."""
        rain, fog = self.rain_fog()
        if not (rain or fog):
            return ''
        x0, y0, x1, y1 = self.boundary()
        cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
        area = sx * sy / 100.0
        out = '    <plugin filename="gz-sim-particle-emitter-system" name="gz::sim::systems::ParticleEmitter"/>\n'

        def emitter(name, z, pitch, box, rate, life, speed, size, rgba, scatter):
            return (f'    <model name="{name}"><static>true</static><pose>{_f(cx)} {_f(cy)} {z} 0 {pitch} 0</pose><link name="l">'
                    f'<particle_emitter name="{name}_emitter" type="box"><emitting>true</emitting><size>{box}</size><rate>{rate:.0f}</rate><lifetime>{life}</lifetime>'
                    f'<min_velocity>{speed * 0.8:.2f}</min_velocity><max_velocity>{speed * 1.2:.2f}</max_velocity><particle_size>{size}</particle_size>'
                    f'<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material><color_start>{rgba}</color_start><color_end>{rgba}</color_end>'
                    f'<particle_scatter_ratio>{scatter}</particle_scatter_ratio></particle_emitter></link></model>\n')
        if rain:                      # falls from 2.5 m at 5 m/s: the emitter's +x axis points down, so its box is (thin, y, x)
            out += emitter('rain', 2.5, 1.5708, f'0.05 {sy:.1f} {sx:.1f}', RAIN[rain][0] * area, 0.5, 5.0, '0.012 0.012 0.05', '0.75 0.8 0.9 0.6', SCATTER['rain'])
        if fog:
            out += emitter('fog', 0.7, 0.0, f'{sx:.1f} {sy:.1f} 1.2', FOG[fog][0] * area, 8.0, 0.05, '0.45 0.45 0.45', f'0.8 0.8 0.82 {FOG[fog][1]}', SCATTER['fog'])
        return out

    def route_text(self):
        q = lambda w: f'[{w[0]}, {w[1]}, "{w[2]}"]'
        out = (f'# Grand finale map {self.case} seed {self.seed} ({self.family} layout, road {2 * self.rw:.2f} m, {self.light}, {self.weather}): {self.title}. generated by tools/sim/finale_maps.py. ASSUMED layout.\n'
               '# Route frame = odom = world, rover start (0, 0) facing +x.\n')
        out += ''.join(f'# ITEM: {e}\n' for e in self.extremities) + ''.join(f'# NOT PLACED: {e}\n' for e in self.impossible)
        out += 'waypoints:\n' + ''.join(f'  - {q(w)}\n' for w in self.wps)
        if self.branches:
            out += 'branches:\n' + ''.join(f'  {k}:\n' + ''.join(f'    - {q(w)}\n' for w in v) for k, v in self.branches.items())
        if self.alternates:
            out += 'alternates:\n'
            for a in self.alternates:
                out += f'  - name: {a["name"]}\n    alt_for: "{a["alt_for"]}"\n    rejoin: "{a["rejoin"]}"\n    waypoints:\n' + ''.join(f'      - {q(w)}\n' for w in a['waypoints'])
        if self.finish:
            f = self.finish
            out += f'finish_zone:\n  rect: [{", ".join(f"{v:.3f}" for v in f["rect"])}]\n  target: [{f["target"][0]:.3f}, {f["target"][1]:.3f}]\n  via:\n' + ''.join(f'    - {q(w)}\n' for w in f['via'])
        return out

    def map_text(self):
        x0, y0, x1, y1 = self.boundary()
        out = (f'# Venue map of finale map {self.case} seed {self.seed} (ASSUMED). boundary = hard cut (inner face of the soft perimeter wall); '
               'segments = kerb / lane edges and low walls (LiDAR keeps the veto).\norigin: [0.0, 0.0]\nboundary:\n')
        out += ''.join(f'  - [{x}, {y}]\n' for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)))
        out += 'segments:\n' + ''.join('  - [' + ', '.join(f'{v:.3f}' for v in s) + ']\n' for s in self.soft) if self.soft else 'segments: []\n'
        return out

    def landmarks_text(self):
        out = f'# LiDAR landmarks of finale map {self.case} seed {self.seed}: wall faces and posts (ASSUMED, from the generator).\norigin: [0.0, 0.0]\n'
        out += 'segments:\n' + ''.join('  - [' + ', '.join(f'{v:.3f}' for v in s) + ']\n' for s in self.walls) if self.walls else 'segments: []\n'
        out += 'circles:\n' + ''.join(f'  - [{x:.3f}, {y:.3f}, {r:.3f}]\n' for x, y, r in self.circles) if self.circles else 'circles: []\n'
        return out


# ================================================================================================ the maps
def _nav(L, order, ramp_deg):
    for el in order:
        L.go(1.0, 'Lane')
        if el == 'ramp':
            L.ramp(ramp_deg)
        else:
            getattr(L, el)()


def _sbends(L, s=1):
    """Sharp curves: S-bends of 90 and 120 degrees; s = side of the first bend (the second goes the other way, to stay compact)."""
    L.go(1.0, 'Lane')
    L.arc(2.0, 90 * s, name='S90', markers=True)
    L.go(1.0, 'S90 Mid')
    L.arc(2.0, -90 * s, name='S90', markers=True)
    L.go(1.5, 'Lane')
    L.arc(2.0, -120 * s, name='S120', markers=True)
    L.go(1.0, 'S120 Mid')
    L.arc(2.0, 120 * s, name='S120', markers=True)
    L.go(1.5, 'Lane')


def _traffic(L, order):
    for el in order:
        if el == 'speed':
            L.sign('speed', 2.0, speed=30)
            L.go(3.0, 'Speed Checkpoint')
            L.speed_breaker()
        elif el == 'signal':
            L.traffic_signal(3.0)
            L.go(2.0, 'Signal Lane')
            L.go(1.2, 'Signal line')
            L.junction('cross', 'Signal junction')
        else:
            L.sign('stop', 4.0)
            L.go(2.5, 'Stop Lane')
            L.zebra(L.at(1.6), L.h)
            L.go(4.0, 'Stop Exit')


def _movers(L, n=2):
    for k in range(n):
        fwd = 3.0 + k * 4.0 + L.v(-0.5, 0.5)
        L.mover(fwd, L.v(0.12, 0.35) if k == 0 else L.v(0.15, 0.30), half=1.4, r=L.v(0.15, 0.25), h=L.v(0.7, 1.2), phase=1 if k % 2 == 0 else -1,
                rgb=f'{L.v(0.3, 0.7):.2f} 0.1 {L.v(0.5, 0.8):.2f}')
        L.zebra(L.at(fwd), L.h)                  # movers cross at zebra crossings, like pedestrians
    L.go(2.0 + n * 4.0 + 1.0, 'Movers cleared')


TITLES = dict(F1='autonomous navigation', F1S='steep ramp (may exceed the rover)', F2='traffic management', F3='dynamic obstacle avoidance',
              F4='smart decision zone', F5='grasp and carry', F6='precision parking', F7='emergency response: blocked route', F8='return mission',
              F9='full grand finale city')


def build(case, seed=0, light=None, family=None, weather=None):
    """The Layout of one case. seed 0 = base map."""
    key = case if case in TITLES else case[:2]
    L = Layout(case, TITLES[key], seed, light or 'day')
    r = L.rng
    if seed:
        L.family = r.choice(FAMILIES)
        if light is None:
            L.light = r.choice(sorted(LIGHTING))
        L.weather = r.choice(('clear',) * 6 + WEATHERS[1:])
    L.family = family or L.family
    L.weather = weather or L.weather
    nav = ['tunnel', 'underpass', 'passage', 'bridge', 'ramp']
    ramp_deg = 15.0 if not seed else round(r.uniform(12.0, 20.0), 1)
    traffic = ['speed', 'signal', 'stop']
    if seed:
        r.shuffle(nav)
        r.shuffle(traffic)
    L.go(L.v(1.5, 2.5), 'Start Lane')
    if key == 'F1':
        L.connector()
        _nav(L, nav, ramp_deg)
        L.go(1.0, 'Turn')
        L.arc(4.5, 180, name='Avenue turn')
        _sbends(L, -1)                             # westbound here: right turns first, away from avenue 1
        L.junction('cross')
        L.junction('left', 'T junction')
        L.go(2.0, 'Finish')
    elif key == 'F1S':
        L.connector()
        L.ramp(35.0 if not seed else round(r.uniform(25.0, 50.0), 1))
        L.go(2.0, 'Finish')
    elif key == 'F2':
        L.connector()
        _traffic(L, traffic)
        L.go(2.0, 'Finish')
    elif key == 'F3':
        L.connector()
        _movers(L, 3)
        L.go(2.0, 'Finish')
    elif key == 'F4':
        L.connector()
        L.go(1.0, 'Lane')
        L.decision_zone(case[2:])
        L.go(2.0, 'Finish')
    elif key == 'F5':
        L.connector()
        L.payload_station()
        L.speed_breaker()                          # the object is carried over a breaker to the end
        L.junction('cross')
        L.go(2.0, 'Finish')
    elif key == 'F6':
        yaw = F6_YAW[case[2]] + (round(r.uniform(-10, 10)) if seed else 0)
        L.connector()
        L.go(L.v(3.0, 4.0), 'Lane')
        L.parking_bay(yaw, exit_back=False)
    elif key == 'F7':
        L.connector()
        L.blocked_route()
        L.go(2.5, 'Destination')
    elif key == 'F8':
        L.go(L.v(3.0, 4.0), 'Out 1')
        L.connector()
        L.go(1.0, 'Out 2')
        L.arc(2.0, 180, name='U-turn')
        L.go(4.0, 'Back 1')
        x, y = L.pos
        L.finish_zone((0.3, y), [(x - 3.0, y)])
    else:   # F9: the city, five avenues joined by U-turns, every task zone, back to the finish
        first = L.family
        _nav(L, nav[:3], ramp_deg)
        L.junction('cross')
        L.go(1.0, 'Turn 1')
        L.arc(4.0, 180, name='Avenue 2 turn')
        _nav(L, nav[3:], ramp_deg)
        L.family = 'ring'
        L.connector()
        _movers(L)
        L.go(max(1.0, L.pos[0] - 1.0), 'Avenue 2 end')
        L.arc(4.0, -180, name='Avenue 3 turn')
        L.go(1.0, 'Lane')
        _traffic(L, traffic)
        L.go(2.0, 'Avenue 3 end')
        L.arc(4.0, 180, name='Avenue 4 turn')
        L.go(2.0, 'Lane')
        L.blocked_route()
        L.decision_zone('qr')
        L.junction('cross')
        L.go(max(1.0, L.pos[0] - 1.0), 'Avenue 4 end')
        L.arc(4.0, -180, name='Avenue 5 turn')
        L.family = 'organic'
        L.connector()
        L.payload_station()
        L.go(3.0, 'Lane')
        L.parking_bay(90)
        L.go(5.0, 'Avenue 5 end')
        x, y = L.pos
        fy = -4.2
        xw = round(min(q[0] for q in L.path) - 1.6, 2)            # ring road west of everything built so far
        L.finish_zone((2.0, fy), [(x + 2.0, y + 3.5), (xw, y + 3.5), (xw, fy)])
        L.family = first
    if seed:
        L.add_items()
    return L.finalize()


def cases(maps=None):
    want = [m.strip() for m in maps] if maps else BASE_CASES
    out = []
    for m in want:
        hit = [c for c in BASE_CASES if c == m or (c[:2] == m and c != 'F1S')]
        if not hit:
            raise ValueError(f'unknown finale map {m!r}: {BASE_CASES}')
        out += [c for c in hit if c not in out]
    return out


def stem(case, seed=0, light=None):
    return f'finale_{case}' + (f'_s{seed:02d}' if seed else '') + (f'_{light}' if light else '')


def write(case, seed=0, light=None, out=None, family=None, weather=None):
    """Write world, route, map and landmarks. Returns (Layout, dict of paths). `light` only for the extra base lighting worlds."""
    L = build(case, seed, light, family, weather)
    wd, rd = (out, out) if out else (WORLDS, ROUTES)
    os.makedirs(wd, exist_ok=True)
    os.makedirs(rd, exist_ok=True)
    name = stem(case, seed, light) + (f'_{weather.replace("+", "_")}' if weather and weather != 'clear' else '')
    paths = dict(world=os.path.join(wd, name + '.sdf'), route=os.path.join(rd, name + '_route.yaml'), map=os.path.join(rd, name + '_map.yaml'),
                 landmarks=os.path.join(rd, name + '_landmarks.yaml'))
    for k, txt in (('world', L.world_text()), ('route', L.route_text()), ('map', L.map_text()), ('landmarks', L.landmarks_text())):
        with open(paths[k], 'w') as f:
            f.write(txt)
    return L, paths


def main(argv=None):
    a = list(sys.argv[1:] if argv is None else argv)
    opt = lambda n, d: a[a.index(n) + 1] if n in a else d
    seed, variants = int(opt('--seed', 0)), int(opt('--variants', 1))
    maps, family = opt('--maps', None), opt('--layout', opt('--family', None))
    weather, lighting = opt('--weather', None), opt('--lighting', None)
    for val, known, flag in ((family, FAMILIES, '--layout'), (weather, WEATHERS, '--weather'), (lighting, sorted(LIGHTING), '--lighting')):
        if val and val not in known:
            raise SystemExit(f'{flag} is one of {list(known)}')
    out = os.path.abspath(opt('--out', '')) if '--out' in a else None
    seeds = [0] if not seed and '--variants' not in a else list(range(seed or 1, (seed or 1) + variants))
    if not out:
        make_textures()
    manifest = []
    for s in seeds:
        for c in cases(maps.split(',') if maps else None):
            for light in ([lighting] if lighting else [None, 'dim'] if (not s and c in DIM_CASES) else [None]):
                L, paths = write(c, s, light, out, family, weather)
                x0, y0, x1, y1 = L.boundary()
                manifest.append(dict(case=c, seed=s, light=L.light, weather=L.weather, family=L.family, buildings=L.buildings, items=L.item_count,
                                     world=os.path.basename(paths['world']), size_m=[round(x1 - x0, 1), round(y1 - y0, 1)],
                                     length_m=round(L.length(), 1), extremities=L.extremities, impossible=L.impossible))
                print(f'{os.path.basename(paths["world"])}: path {L.length():.0f} m, box {x1 - x0:.0f} x {y1 - y0:.0f} m, {len(L.wps)} wps, '
                      f'{len(L.extremities)} items, {L.family}, {L.light}, {L.weather}, {L.buildings} blocks')
                for e in L.impossible:
                    print(f'  NOT PLACED: {e}')
    if out:
        with open(os.path.join(out, 'manifest.json'), 'w') as f:
            json.dump(manifest, f, indent=1)


if __name__ == '__main__':
    main()
