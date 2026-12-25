#!/usr/bin/env python3
"""Grand finale test maps (2026-12-25). ASSUMED: the competition has NO published layout; every map here is invented from the official grand
finale task brief (copied in docs/FINALE_MAPS.md, which also describes the layouts, items and ranges). Every map is a CONNECTED road network
(finale_net.py): two-lane streets (left-hand traffic, the route drives in the left lane) with continuous lane lines, junctions, zebra
crossings, kerbs and dead-end barriers, in one of eight layout families: four urban (grid, ring, organic, arterial) and four others (open,
loop, park, warehouse). Seeded maps also draw lighting and weather (rain, fog). build() raises when the finished world has a solid in the
route corridor (corridor_problems). Every map is enclosed by a SOFT perimeter wall on the hard boundary (ASSUMED foam / fabric, 0.40 m high, 3 cm thick).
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
import numpy as np                      # noqa: E402

import competition_world as CW          # noqa: E402
import finale_net as FN                  # noqa: E402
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
KERB_H = 0.10                           # ASSUMED kerb. BELOW the LiDAR plane (lidar_z 0.30): the rover knows it only from the venue map
KERB_W = 0.08
GAP = FOOT_W / 2 + 0.10                 # legal gap: footprint plus 0.10 m each side
OVER_H = max(0.6, ROVER_TOP)            # nothing may hang lower than this over the route
R_LEFT, R_RIGHT = 1.2, 2.2              # corner radius of the driven line (left = tight turn, right = across the road)
ASPHALT, PAVEMENT = '0.17 0.17 0.18', '0.68 0.68 0.66'
BUMP = dict(H=0.06, W=0.35)             # ASSUMED speed breaker (rounded)
POLE_R = 0.045                          # 9 cm sign / signal poles on a 0.35 m base plate (owner 2026-12-23)
PLATE = 0.35

# Items a seeded map scatters: name -> (probability that the seed has it, smallest count, largest count). Sizes are drawn in _item_<name>.
IN_ROAD = ('clutter_box', 'clutter_barrel', 'clutter_pole', 'cone_group', 'lane_closure')    # deliberate: must leave a legal gap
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
# layout family: what stands on the lots, whether the streets are kerbed (else painted lines only), lot ground colour, street surface
STYLE = dict(grid=('buildings', True, '0.56 0.54 0.48', ASPHALT), ring=('buildings', True, '0.56 0.54 0.48', ASPHALT),
             organic=('buildings', True, '0.60 0.52 0.42', ASPHALT), arterial=('buildings', True, '0.53 0.53 0.50', ASPHALT),
             open=('drums', False, '0.40 0.52 0.32', '0.28 0.27 0.26'), loop=('tyres', True, '0.34 0.50 0.30', ASPHALT),
             park=('trees', False, '0.30 0.48 0.22', '0.40 0.34 0.26'), warehouse=('racks', False, '0.66 0.65 0.62', '0.30 0.30 0.31'))
# filler streets of a family: (axis: 0 = north-south, gap in m, sideways wave in m, probability of a dead-end stub)
FILL = dict(grid=((0, 13.0, 0.0, 0.0), (1, 13.0, 0.0, 0.0)), ring=((0, 16.0, 0.0, 0.0), (1, 16.0, 0.0, 0.0)),
            organic=((0, 12.0, 1.6, 0.7), (1, 15.0, 1.6, 0.7)), arterial=((0, 12.0, 0.0, 1.0),), open=((0, 16.0, 0.8, 0.0), (1, 18.0, 0.8, 0.0)),
            loop=((0, 20.0, 0.0, 0.0),), park=((0, 13.0, 1.5, 0.4), (1, 15.0, 1.5, 0.4)), warehouse=((0, 7.5, 0.0, 0.0), (1, 9.0, 0.0, 0.0)))
BLOCK = dict(warehouse=4.5, loop=10.0)     # clear width a filler street leaves beside itself (default 7.5 m)
# Weather (ASSUMED levels). The world only changes the sky, the light and, in rain, the ground (friction below, darker and shinier).
# Drops and haze are added to the sensor data by igvc_simulation/sim_noise.py (env IGVC_SIM_WEATHER): with the ogre renderer of these
# worlds Gazebo particles change neither camera nor LiDAR, and gz-rendering has no fog.
RAIN_MU = dict(rain_light=0.75, rain=0.65, rain_heavy=0.55)
WEATHERS = ('clear', 'rain_light', 'rain', 'rain_heavy', 'fog', 'fog_dense', 'rain+fog')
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


def solid_dists(x, y, o):
    """solid_dist for arrays of x and y."""
    if o[0] != 'box':
        return np.hypot(x - o[2], y - o[3]) - o[4]
    _, _, cx, cy, hx, hy, yaw = o
    c, s = math.cos(yaw), math.sin(yaw)
    return np.hypot(np.maximum(np.abs(c * (x - cx) + s * (y - cy)) - hx, 0.0), np.maximum(np.abs(-s * (x - cx) + c * (y - cy)) - hy, 0.0))


def _corners(cx, cy, hx, hy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(cx + c * a - s * b, cy + s * a + c * b) for a, b in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]


def _overlap(a, b):
    """Two convex quadrilaterals overlap (separating axis test)."""
    for poly in (a, b):
        for i in range(2):
            nx, ny = poly[i + 1][1] - poly[i][1], poly[i][0] - poly[i + 1][0]
            pa, pb = [nx * x + ny * y for x, y in a], [nx * x + ny * y for x, y in b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


_densify = FN.densify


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
        self.keep_rects, self.streets_extra = [], []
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
        self.item_solids = []            # judge solids that came from scattered items (never LiDAR landmarks)
        self.zebras, self.breakers = [], []                   # zebra (road-centre point, heading), bumps
        self.lane = [(0.0, 0.0)]                              # driven line of the current street
        self.off_lane = False                                 # True while the path leaves its street (lay-by, roundabout)
        self.streets, self.crosses, self.circles_road = [], [], []   # finished street lanes, cross streets (centre line, T side), roundabouts
        self.kerb_drops, self.patches = [], []                # rectangles without kerb, paved areas off the street
        self.net, self.lines, self.kerbs = None, None, []
        self.obstacles = set()                                # names of solids that are deliberate obstacles in the road
        self.side_legs = []                                   # driven lines of the decision branches and the route alternate
        self.rise = 10.0                                      # sideways offset of the parallel street of a block
        self.targets = []                # camera-visible things for the dataset labels: dict(cls, x, y, z, yaw (faces -yaw), w, h)
        self.solids3d = []               # every visual volume for the labels' occlusion test: ('box', cx, cy, hx, hy, yaw, z0, z1) / ('cyl', x, y, r, z0, z1)
        self.clear_areas = []            # (x, y, r): no kerb, tape or building here (bays, stations, boards)
        self.buildings = 0
        self.bnd = None
        self.n = 0
        self.family = DEFAULT_FAMILY.get(case if case in DEFAULT_FAMILY else case[:2], 'grid')
        self.weather = 'clear'
        self.rw = 0.8 if not seed else round(self.rng.uniform(0.70, 0.90), 2)    # half LANE width; a street has two lanes (ASSUMED)

    @property
    def hw(self):
        """Half road width: two lanes."""
        return 2 * self.rw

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
        if not self.off_lane:
            self.lane += pts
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
        pts = [pt(R, h0 + sgn * total * k / n) for k in range(1, n + 1)]
        self.path += pts
        if not self.off_lane:
            self.lane += pts
        m = max(1, int(math.ceil(L / wp_step)))
        for k in range(1, m + 1):
            self.wp(pt(R, h0 + sgn * total * k / m), name)
        if markers:
            for side in (-1.0, 1.0):
                rr = R - sgn * (self.rw + 0.3 if side > 0 else -(3 * self.rw + 0.3))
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

    def go_to(self, x, name='Lane'):
        """Drive (east or west) to the given world x."""
        d = (x - self.pos[0]) * math.cos(self.h)
        assert d > 0.0, (self.case, x, self.pos)
        self.go(d, name)

    def turn(self, sgn, name='Turn'):
        """90 degree corner (sgn +1 left, -1 right) from one street into the next. The corner itself is R ahead."""
        R = R_LEFT if sgn > 0 else R_RIGHT
        corner, n = self.at(R), len(self.lane)
        self.arc(R, 90 * sgn, name=name)
        self.streets.append(self.lane[:n] + [corner])
        self.lane = [corner, self.pos]

    def offroad(self):
        """The path leaves its street from here (lay-by) until onroad()."""
        self.off_lane = True

    def onroad(self, lane_point):
        self.off_lane = False
        self.lane.append(lane_point)

    def reserve(self, fwd0, fwd1, lat0=None, lat1=None):
        """No filler street and no street extension may cross this part of the route."""
        lat0 = -(3 * self.rw + 0.3) if lat0 is None else lat0
        lat1 = self.rw + 0.3 if lat1 is None else lat1
        ps = [self.at(f, l) for f in (fwd0, fwd1) for l in (lat0, lat1)]
        r = (min(p[0] for p in ps), min(p[1] for p in ps), max(p[0] for p in ps), max(p[1] for p in ps))
        self.keep_rects.append(r)
        return r

    def cross(self, fwd, side=0, reach=None):
        """A real cross street fwd m ahead (side 0 = four-way, +1 / -1 = T to the left / right) with zebras across its legs. reach: how far
        it runs at least, m from the junction."""
        c = self.at(fwd, -self.rw)
        reach = self.hw + 2.0 if reach is None else reach
        h = self.h + math.pi / 2
        end = lambda s: (c[0] + s * reach * math.cos(h), c[1] + s * reach * math.sin(h))
        self.crosses.append(([end(-1), c, end(1)] if not side else [c, end(side)], side))
        for s in ((1, -1) if not side else (side,)):
            self.zebra((c[0] + s * (self.hw + 0.55) * math.cos(h), c[1] + s * (self.hw + 0.55) * math.sin(h)), h)
        for s in (-1, 1):
            self.zebra(self.at(fwd + s * (self.hw + 0.55), -self.rw), self.h)
        return c

    # ------------------------------------------------------------------------------------------------ primitives
    def _name(self, base):
        self.n += 1
        return f'{base}_{self.n}'

    def box(self, base, cx, cy, z0, sx, sy, h, rgb, yaw=0.0, solid=True, collide=True, landmark=True, mu=0.7):
        """Static box with its BOTTOM at z0."""
        name = self._name(base)
        self.solids3d.append(('box', cx, cy, sx / 2, sy / 2, yaw, z0, z0 + h))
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
        self.solids3d.append(('cyl', x, y, r, z0, z0 + h))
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
        self.solids3d.append(('cyl', x, y, POLE_R, 0.0, pole_h))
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

    def target(self, cls, x, y, z, yaw, w, h):
        """A labelled face 6 cm in front of the pole at (x, y), looking back along -yaw."""
        self.targets.append(dict(cls=cls, x=x - 0.06 * math.cos(yaw), y=y - 0.06 * math.sin(yaw), z=z, yaw=yaw, w=w, h=h))

    @staticmethod
    def face(tex, size, dz, emissive=0.0, glare=0.0):
        e = f'<emissive>{emissive} {emissive} {emissive} 1</emissive>' if emissive else ''
        sp = f'<specular>{glare} {glare} {glare} 1</specular>' if glare else ''
        return (f'<visual name="face"><pose>-0.06 0 {dz:.3f} 0 1.57 0</pose><geometry><box><size>{size} {size} 0.02</size></box></geometry>'
                f'<material><diffuse>1 1 1 1</diffuse>{e}{sp}<pbr><metal><albedo_map>../textures/{tex}</albedo_map></metal></pbr></material></visual>')

    def side_lat(self):
        """Signs stand on the pavement left of the route (left-hand traffic)."""
        return self.rw + 0.3

    def sign(self, kind, fwd, speed=30):
        """Sign on the right of the road, face toward the approaching rover. kind: 'stop' | 'speed'."""
        x, y = self.at(fwd, self.side_lat())
        self.reserve(fwd - 3.0, fwd + 1.0)
        glare = 0.8 if self.seed and self.light in ('harsh', 'evening', 'morning') else 0.0
        if kind == 'stop':
            self.post('stop_sign', x, y, 1.5, self.face('sign_stop.png', 0.45, -0.10, glare=glare), yaw=self.h)
            self.stops.append((x, y, self.h))
            self.target('stop_sign', x, y, 0.75 - 0.10, self.h, 0.45, 0.45)
        else:
            self.target(f'speed_{speed}', x, y, 0.6 + 0.30, self.h, 0.35, 0.35)
            self.post('speed_limit_sign', x, y, 1.2, self.face(f'sign_speed_{speed}.png', 0.35, 0.30, glare=glare), yaw=self.h)

    def traffic_signal(self, fwd):
        """3-lamp signal of Block 1 (tools/simulation/traffic_signal_controller.py moves the lamp models). Eastbound only."""
        assert abs(self.h) < 1e-3 and self.signal is None, 'one signal per world, on an eastbound straight'
        x, y = self.at(fwd, self.side_lat())
        self.reserve(fwd - 3.0, fwd + 0.5)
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
        self.target('traffic_light', x - 0.05, y, 0.68, 0.0, 0.24, 0.56)

    def board(self, tex, fwd, lat, base='board'):
        x, y = self.at(fwd, lat)
        em = 0.18 if tex.startswith(('b3_', 'finale_')) else 0.0
        self.post(base, x, y, 0.84, self.face(tex, 0.36, 0.18, emissive=em), yaw=self.h)
        cls = 'qr' if 'qr' in tex else 'apriltag' if 'tag' in tex else 'arrow_sign'
        self.target('qr_damaged' if 'corrupt' in tex else cls, x, y, 0.42 + 0.18, self.h, 0.36, 0.36)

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
        self.reserve(0.0, d['L'] + 2.5)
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
        self.extra_points += [a, b]
        self.go(d['L'] / 2, f'{name} Mid')
        self.go(d['L'] / 2 + 0.9, f'{name} Exit')

    def underpass(self):
        self.tunnel(UNDERPASS, 'Underpass', 'underpass_wall', '0.55 0.45 0.35')

    def passage(self):
        self.tunnel(PASSAGE, 'Passage', 'passage_wall', '0.7 0.7 0.3', roof=False)

    def bridge(self):
        b = BRIDGE
        self.reserve(0.0, 2 * b['run'] + b['deck'] + 2.7)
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
        self.reserve(0.0, 2 * run + top + 2.7)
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

    # ------------------------------------------------------------------------------------------------ road elements and layout families
    def zebra(self, p, heading):
        """Stripes across the whole street at road-centre point p (heading = the street's direction); the kerbs drop at both ends."""
        n = int((2 * self.hw - 0.5) / 0.4)
        for k in range(n + 1):
            lat = -(n * 0.4) / 2 + k * 0.4
            self.tape(p[0] - math.sin(heading) * lat, p[1] + math.cos(heading) * lat, 0.55, 0.20, '0.97 0.97 0.97', yaw=heading, z=0.005)
        self.zebras.append((p, heading))

    def speed_breaker(self):
        """Rounded bump across the road (a mostly buried horizontal cylinder)."""
        self.reserve(0.0, 2.4)
        self.go(0.8, 'Breaker ahead')
        R = (BUMP['W'] ** 2 / 4 + BUMP['H'] ** 2) / (2 * BUMP['H'])
        x, y = self.at(0.6, -self.rw)
        geom = f'<geometry><cylinder><radius>{R:.4f}</radius><length>{2 * self.hw - 0.1:.3f}</length></cylinder></geometry>'
        self.sdf.append(f'    <model name="{self._name("speed_breaker")}"><static>true</static><pose>{_f(x)} {_f(y)} {BUMP["H"] - R:.4f} 1.5708 0 {self.h:.5f}</pose><link name="l">'
                        f'<collision name="c">{geom}</collision><visual name="v">{geom}{_mat("0.95 0.8 0.05")}</visual></link></model>\n')
        self.breakers.append(self.at(0.6))
        self.go(1.6, 'Breaker passed')

    def roundabout(self):
        """A roundabout with spokes: the route goes clockwise (left-hand traffic) half way round; heading and line are kept."""
        rr = self.hw + 1.9                              # road centre radius
        R1, R2 = 2.6, rr + self.rw
        th = math.acos((R1 + self.rw) / (R1 + R2))
        half = (R1 + R2) * math.sin(th)
        self.go(self.hw + 2.0, 'Ring ahead')
        h = self.h
        centre = self.at(half, -self.rw)
        self.streets.append(self.lane + [self.at(half - rr, 0.0)])
        for s in (-1, 1):
            self.zebra((centre[0] + s * (rr + self.hw + 0.7) * math.cos(h), centre[1] + s * (rr + self.hw + 0.7) * math.sin(h)), h)
        after = self.at(half + rr, 0.0)
        self.offroad()
        self.arc(R1, math.degrees(th), name='Ring')
        self.arc(R2, -2 * math.degrees(th), name='Ring')
        self.arc(R1, math.degrees(th), name='Ring')
        self.off_lane = False
        self.lane = [after, self.pos]
        circle = [(centre[0] + rr * math.cos(k / 120 * math.tau), centre[1] + rr * math.sin(k / 120 * math.tau)) for k in range(121)]
        spokes = []
        for rel in (math.pi / 2, -math.pi / 2, math.pi / 4, -3 * math.pi / 4):
            a = h + rel
            spokes.append([(centre[0] + d * math.cos(a), centre[1] + d * math.sin(a)) for d in (rr, rr + self.hw + 1.5)])
        self.circles_road.append((centre, rr, circle, spokes))
        self.cyl('roundabout_island', centre[0], centre[1], rr - self.hw - 0.2, 0.3, '0.30 0.55 0.25')
        self.extra_points += [(centre[0] + sx * (rr + self.hw), centre[1] + sy * (rr + self.hw)) for sx in (-1, 1) for sy in (-1, 1)]
        self.go(self.hw + 2.0, 'Ring passed')

    def jog(self, side):
        """Round a block: up to the parallel street `rise` m to the side and on along it."""
        self.go(2.0, 'Block')
        self.turn(side)
        self.go(self.rise - (R_LEFT + R_RIGHT), 'Cross street')
        self.turn(-side)
        self.go(2.0, 'Block')

    def connector(self):
        """A stretch of town between the start and the task zones, shaped by the layout family. Keeps the heading."""
        side = self.rng.choice((-1, 1)) if self.seed else 1
        fam = self.family
        if fam == 'ring':
            self.roundabout()
        elif fam == 'grid':
            self.jog(side)
        elif fam == 'warehouse':
            self.cross(4.0)
            self.go(8.0, 'Aisle crossing')
            self.jog(side)
        elif fam == 'arterial':
            self.cross(4.0, side)
            self.go(8.0, 'Main road')
            self.cross(3.0, -side)
            self.go(7.0, 'Main road')
        else:                       # curved streets: organic (tight), park (gentle), loop (wide), open (slight, drums beside)
            a, R = dict(organic=(self.v(35, 50), 3.4), park=(self.v(25, 40), 4.0), loop=(self.v(28, 36), 6.0), open=(self.v(15, 25), 5.0))[fam]
            self.go(1.5, 'Street')
            for k, deg in enumerate((a, -2 * a, a)):
                self.arc(R, deg * side, name='Street bend')
            if fam == 'open':
                for k in range(3):
                    q = self.at(0.8 + 1.6 * k, self._lat(0.4, (-1) ** k))
                    self.cyl('course_drum', q[0], q[1], 0.2, 0.6, '0.95 0.45 0.05')
                self.go(4.0, 'Street')
            self.cross(4.0, -side)
            self.go(9.0, 'Street')

    def mover(self, fwd, speed, half=None, r=0.20, h=0.8, rgb='0.6 0.1 0.7', phase=1, at=None, heading=None, base='dynamic_obstacle'):
        """Kinematic cylinder that walks across the street (tools/simulation/mover_driver.py drives the <igvc:patrol>). at = road centre."""
        half = self.hw + 0.3 if half is None else half
        p = self.at(fwd, -self.rw) if at is None else at
        a, b = (self.at(0.0, half * s * phase, pos=p, h=heading) for s in (1, -1))
        name = f'{base}_{len(self.movers) + 1}' if self.movers or base != 'dynamic_obstacle' else base
        geom = f'<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.3f}</length></cylinder></geometry>'
        self.sdf.append(f'    <model name="{name}"><pose>{_f(a[0])} {_f(a[1])} {h / 2:.3f} 0 0 0</pose><link name="link"><gravity>false</gravity><kinematic>true</kinematic>'
                        '<inertial><mass>5.0</mass><inertia><ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>'
                        f'<collision name="c">{geom}</collision><visual name="v">{geom}{_mat(rgb)}</visual></link>'
                        f'<igvc:patrol><speed>{speed:.3f}</speed><loop>true</loop><waypoints><waypoint>{_f(a[0])} {_f(a[1])}</waypoint>'
                        f'<waypoint>{_f(b[0])} {_f(b[1])}</waypoint></waypoints></igvc:patrol></model>\n')
        self.movers.append(dict(name=name, r=r, h=h, speed=speed, a=a, b=b))
        self.extra_points += [a, b]

    def _block(self, j1, j2):
        """Two cross streets and the parallel streets that close a block on the given side(s). Returns the lane-frame helper."""
        base, h = self.pos, self.h
        for f in (j1, j2):
            self.cross(f, reach=self.rise)                  # exactly onto the parallel street
        return lambda f, l: self.at(f, l, pos=base, h=h)

    def _parallel(self, q, j1, j2, side):
        lat = side * self.rise - self.rw
        self.streets_extra.append([q(j1, lat), q(j2, lat)])
        self.extra_points += [q(j1, lat), q(j2, lat)]

    def _around(self, q, j1, j2, side, start=0.0, end=None):
        """The driven line round the block on one side: (points, waypoints)."""
        r = self.rw
        lf, rf = (j1 - r, j2 + r) if side > 0 else (j1 + r, j2 - r)
        end = rf + (R_LEFT if side > 0 else R_RIGHT) + 0.2 if end is None else end
        corners = [q(start, 0.0), q(lf, 0.0), q(lf, side * self.rise), q(rf, side * self.rise), q(rf, 0.0), q(end, 0.0)]
        return FN.lane_path(corners, R_LEFT, R_RIGHT)

    def blocked_route(self, rejoin_name='Main rejoin'):
        """Block 5: a barrier closes the street; the route alternate goes round the block."""
        j1, j2 = 6.0, 6.0 + max(12.0, self.rise + 2.0)
        self.go(1.0, 'Main 1')
        q = self._block(j1 - 1.0, j2 - 1.0)
        j1, j2 = j1 - 1.0, j2 - 1.0
        self._parallel(q, j1, j2, 1)
        x, y = q(j1 + 4.0, -self.rw)
        self.box('barrier', x, y, 0.0, 0.2, 2 * self.hw + 0.8, 0.6, '0.85 0.15 0.1', yaw=self.h, landmark=False)
        self.obstacles.add(self.statics[-1][1])
        pts, wps = self._around(q, j1, j2, 1)
        self.reserve(j1 + 2.0, j2 - 2.0)
        self.go(j1 + 6.0, 'Main 2')
        self.go(j2 + 4.0 - (j1 + 6.0), rejoin_name)
        self.side_legs.append(pts)
        self.alternates.append(dict(name='Block bypass', alt_for='Main 2', rejoin=rejoin_name, goal=q((j1 + j2) / 2, self.rise),
                                    waypoints=[(round(p[0], 3), round(p[1], 3), f'Alt N{i}') for i, p in enumerate(wps[:-1])]))

    def decision_zone(self, scen):
        """Block 3: stop at 'Decision Zone Entry', boards 2 m ahead, then a real fork: left round one block, right round the other."""
        boards, side, src = F4_SCEN[scen]
        self.reserve(0.0, 6.5)
        self.go(1.5, 'Decision Lane')
        self.go(1.5, 'Decision Zone Entry')
        for tex, sgn in boards:
            self.board(tex, 2.0, self.rw + 0.3 if sgn > 0 else -(self.rw + 0.05))
        zone, j1, j2 = self.pos, 6.0, 6.0 + max(10.0, self.rise)
        q = self._block(j1, j2)
        goal = {}
        for name, s in (('LEFT', 1), ('RIGHT', -1)):
            self._parallel(q, j1, j2, s)
            pts, wps = self._around(q, j1, j2, s)
            self.side_legs.append(pts)
            self.branches[name] = [(round(p[0], 3), round(p[1], 3), f'Branch {name.title()} {i + 1}') for i, p in enumerate(wps)]
            goal[name] = q((j1 + j2) / 2, s * self.rise)
        goal['STRAIGHT'] = q((j1 + j2) / 2, 0.0)
        self.branches['STRAIGHT'] = [(round(goal['STRAIGHT'][0], 3), round(goal['STRAIGHT'][1], 3), 'Branch Straight 1')]
        self.decision = dict(scenario=scen, side=side, source=src, zone=zone, h=self.h, goal=goal, rejoin=q(j2 + 4.0, 0.0))
        self.go(j2 + 4.0, 'Decision Rejoin')

    def layby(self, offset_m, R):
        """S-bend from the lane into a bay offset_m to the left, off the street. Returns (angle in deg, forward length of one S)."""
        a = math.acos(1.0 - offset_m / (2 * R))
        self.offroad()
        self.arc(R, math.degrees(a), name='Lay-by')
        self.arc(R, -math.degrees(a), name='Lay-by')
        return math.degrees(a), 2 * R * math.sin(a)

    def _paved(self, fwd0, fwd1, lat0, lat1):
        """Paved area off the street, without kerb."""
        r = self.reserve(fwd0, fwd1, lat0, lat1)
        self.patches.append(r)
        self.kerb_drops.append((r[0] - 0.1, r[1] - 0.1, r[2] + 0.1, r[3] + 0.1))

    def payload_station(self):
        """Block 7 station in a lay-by beside the road (objects 0.50 m apart so the rover passes the other pedestal)."""
        off, R = 1.3, 1.6
        a = math.acos(1.0 - off / (2 * R))
        s_len = 2 * R * math.sin(a)
        self.go(1.0, 'Lay-by ahead')
        self._paved(0.0, 2 * s_len + 4.0, self.rw, off + 1.0)
        self.reserve(0.0, 2 * s_len + 4.0)
        deg, _ = self.layby(off, R)
        self.go(1.5, 'CP: Payload Station yaw=%d' % round(math.degrees(self.h)))
        spot = self.pos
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
        by, out = self.at(1.0, -(CLEAR + 0.4), pos=spot), self.at(2.4, pos=spot)
        self.wp(by, 'Pass the pedestals')
        self.path += _densify([spot, by, out])[1:]
        self.pos = out
        self.wp(out, 'Station Exit')
        self.arc(R, -deg, name='Lay-by')
        self.arc(R, deg, name='Lay-by')
        self.onroad(self.pos)
        self.go(1.0, 'Lay-by passed')

    def parking_bay(self, rel_deg, exit_back=True):
        """Block 4: P pole, marked slot in front of it, off the street. rel_deg = bay direction relative to the street; 0 = in a lay-by."""
        layby = rel_deg == 0
        if layby:
            off, R = 2.3, 2.2
            self._paved(0.0, 9.0, self.rw, off + 1.2)
            self.layby(off, R)
        turn_in, h0 = self.pos, self.h
        psi = math.atan2(math.sin(h0 + math.radians(rel_deg)), math.cos(h0 + math.radians(rel_deg)))
        yaw_deg = round(math.degrees(psi))
        approach_from = 4.5 if rel_deg < 0 else 2.0
        if rel_deg < 0:                              # crossing the road to the right: far enough that the whole bay is off the street
            t = math.radians(-rel_deg)
            approach_from = max(approach_from, (self.rw + self.hw + 0.25 + ((FOOT_W + 0.49) / 2 + 0.3) * math.cos(t)) / math.sin(t))
        u = (math.cos(psi), math.sin(psi))
        slot = (turn_in[0] + approach_from * u[0], turn_in[1] + approach_from * u[1])
        d = PARK_STANDOFF + FOOT_L / 2
        pole = (slot[0] + d * u[0], slot[1] + d * u[1])
        self.wp(turn_in, f'Parking Approach yaw={yaw_deg}')
        self.wps[-1] = (self.wps[-1][0], self.wps[-1][1], f'Parking Approach yaw={yaw_deg}')   # if it was already a lane waypoint: rename
        off_ = (slot[0] - 0.4 * u[1], slot[1] + 0.4 * u[0])          # placeholder deliberately off: the P sign corrects it
        self.wp(off_, f'Parking Bay yaw={yaw_deg}')
        self.post('parking_sign', pole[0], pole[1], 1.0, self.face('b4_sign_parking.png', 0.35, 0.15), yaw=psi)
        self.target('parking_sign', pole[0], pole[1], 0.5 + 0.15, psi, 0.35, 0.35)
        size = (round(FOOT_L + 0.32, 2), round(FOOT_W + 0.49, 2))    # ASSUMED marked bay
        for side in (-1, 1):                                          # bay outline
            x, y = slot[0] - side * size[1] / 2 * u[1], slot[1] + side * size[1] / 2 * u[0]
            self.tape(x, y, size[0], 0.06, '0.97 0.97 0.97', yaw=psi, z=0.005)
            x, y = slot[0] + side * size[0] / 2 * u[0], slot[1] + side * size[0] / 2 * u[1]
            self.tape(x, y, 0.06, size[1], '0.97 0.97 0.97', yaw=psi, z=0.005)
        for side in (-1, 1):
            x, y = slot[0] - side * (size[1] / 2 + 0.3) * u[1], slot[1] + side * (size[1] / 2 + 0.3) * u[0]
            self.box('slot_side', x, y, 0.0, 0.5, 0.3, 0.5, '0.75 0.55 0.3', yaw=psi)
        self.parking = dict(slot=slot, yaw=psi, size=size, pole=pole)
        ring = [turn_in, slot, pole]
        xs, ys = [p[0] for p in ring], [p[1] for p in ring]
        area = (min(xs) - 1.0, min(ys) - 1.0, max(xs) + 1.0, max(ys) + 1.0)
        self.kerb_drops.append(area)
        self.keep_rects.append((area[0] - self.hw, area[1] - self.hw, area[2] + self.hw, area[3] + self.hw))   # streets have width
        mouth = (turn_in[0] + self.rw * u[0], turn_in[1] + self.rw * u[1])      # pave from the street edge to the slot
        self.patches.append((min(slot[0] - 1.0, mouth[0] - 0.7), min(slot[1] - 1.0, mouth[1] - 0.7),
                             max(slot[0] + 1.0, mouth[0] + 0.7), max(slot[1] + 1.0, mouth[1] + 0.7)))
        self.clear_areas.append((*slot, 2.0))
        self.extra_points += [pole, slot]
        self.path += _densify([turn_in, slot])[1:]
        if exit_back:
            self.path += _densify([slot, turn_in])[1:]
            self.wp(turn_in, 'Parking Exit')
        if layby:
            self.onroad(self.at(4.0, -2.3, pos=turn_in, h=h0))
        elif not exit_back:
            self.lane.append(self.at(5.0, pos=turn_in, h=h0))        # the street goes on past the bay mouth

    def finish_zone(self, target, via):
        """Block 6: finish zone rectangle 1.8 x 1.6 m round `target` with 3 posts; `via` is the return route."""
        tx, ty = target
        self.finish = dict(rect=[tx - 0.9, ty - 0.8, tx + 0.9, ty + 0.8], target=[tx, ty], via=[(round(x, 3), round(y, 3), f'Return {i + 1}') for i, (x, y) in enumerate(via)])
        x0, y0, x1, y1 = self.finish['rect']
        self.clear_areas.append((tx, ty, 1.8))
        for x, y, sx, sy in (((x0 + x1) / 2, y0, 1.85, 0.05), ((x0 + x1) / 2, y1, 1.85, 0.05), (x0, (y0 + y1) / 2, 0.05, 1.6), (x1, (y0 + y1) / 2, 0.05, 1.6)):
            self.tape(x, y, sx, sy, z=0.005)
        for px, py in ((x0 - 0.7, y1 - 0.1), (x0 - 0.7, y0 + 0.1), (x1 + 1.0, y0 - 0.15)):
            self.post('finish_post', px, py, 1.0, rgb='0.9 0.9 0.9')
        self.keep_rects.append((x0 - 1.0, y0 - 0.5, x1 + 1.3, y1 + 0.5))
        way = _densify([self.wps[-1][:2]] + [(v[0], v[1]) for v in self.finish['via']] + [tuple(target)])
        self.path += way
        self.lane += way
        self.extra_points += [(x0 - 0.9, y0 - 0.4), (x1 + 1.2, y1 + 0.4)]

    # ------------------------------------------------------------------------------------------------ scattered items (seed > 0 only)
    def route_points(self):
        """The driven line plus the decision branches and the alternate, densified."""
        pts = list(self.path)
        for leg in self.side_legs:
            pts += leg
        return pts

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
        """True when a disc (p, r) is off every street (road_clear >= rw) or road_clear from the route, away from waypoints and solids."""
        if road_clear >= self.rw:
            a, need = self.road_samples, self.hw
        else:
            a, need = self.route_samples, road_clear
        if np.hypot(a[:, 0] - p[0], a[:, 1] - p[1]).min() - r < need:
            return False
        d = self.drive_samples                            # also clear of the driven line where it leaves the street (lay-by, bay)
        if road_clear >= self.rw and np.hypot(d[:, 0] - p[0], d[:, 1] - p[1]).min() - r < GAP + 0.05:
            return False
        if any(math.hypot(p[0] - w[0], p[1] - w[1]) < wp_clear + r for w in self.wps):
            return False
        return all(solid_dist(p, o) >= r + solid_clear for o in self.statics)

    def _lat(self, extra, side):
        """Lateral offset from the route of a point `extra` m beyond the left (side +1) or right road edge."""
        return self.rw + extra if side > 0 else -(3 * self.rw + extra)

    def _beside(self, r, extra_lo, extra_hi, **kw):
        """A free spot on the pavement or lot: (point, heading, lateral) or None; the disc is extra_lo..extra_hi beyond the road edge."""
        for _ in range(40):
            got = self._open_index(1.5)
            if got is None:
                return None
            p, h = got
            lat = self._lat(r + KERB_W + self.rng.uniform(extra_lo, extra_hi), self.rng.choice((-1, 1)))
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
            lat = self._lat(KERB_W + 0.05 + W / 2 + self.rng.uniform(0.0, 0.15), self.rng.choice((-1, 1)))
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
            q = (p[0] - math.sin(hd) * s * (self.hw + r + 0.15), p[1] + math.cos(hd) * s * (self.hw + r + 0.15))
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
                yw = h + self.rng.uniform(-0.3, 0.3)
                self.post('distractor_qr', q[0], q[1], 0.84, self.face('b3_qr_right.png', 0.36, 0.18, emissive=0.18), yaw=yw)
                self.target('qr', q[0], q[1], 0.6, yw, 0.36, 0.36)
                return f'route=RIGHT at ({q[0]:.2f}, {q[1]:.2f})'
        return None

    def _overhead(self, base, z0, depth):
        for _ in range(25):
            got = self._open_index()
            if not got:
                return None
            p, h = got
            ends = [(p[0] - math.sin(h) * l, p[1] + math.cos(h) * l) for l in (self._lat(0.35, 1), self._lat(0.35, -1))]
            if all(self._free(q, PLATE / 2, self.rw, solid_clear=0.05, wp_clear=0.3) for q in ends):
                break                                     # never a bar without both posts, never a post in the road
        else:
            return None
        for q in ends:
            self.post(base + '_post', q[0], q[1], z0 + depth)
        c = (p[0] + math.sin(h) * self.rw, p[1] - math.cos(h) * self.rw)
        self.box(base, c[0], c[1], z0, 0.05, 2 * self.hw + 0.9, depth, self._colour(), yaw=h, solid=False)
        return f'underside {z0:.2f} m at ({p[0]:.2f}, {p[1]:.2f})'

    def _item_hanging_board(self):
        return self._overhead('hanging_board', self.rng.uniform(ROVER_TOP + 0.1, ROVER_TOP + 0.35), 0.3)

    def _item_gantry(self):
        return self._overhead('sign_gantry', self.rng.uniform(1.2, 1.6), 0.35)

    def _item_pedestrian_crossing(self):
        """A person who walks to and fro across a zebra crossing on the route (one is painted if the map has none free)."""
        def usable(p, h):
            half = self.hw + 0.45
            ends = [(p[0] - math.sin(h) * s * half, p[1] + math.cos(h) * s * half) for s in (-1, 1)]
            return (math.hypot(*p) > 3.0 and min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in self.path) < self.rw + 0.2
                    and all(math.hypot(p[0] - (m['a'][0] + m['b'][0]) / 2, p[1] - (m['a'][1] + m['b'][1]) / 2) > 2.5 for m in self.movers)
                    and all(solid_dist(e, o) > 0.25 for e in ends for o in self.statics))
        clear = [z for z in self.zebras if usable(*z)]
        if clear:
            p, h = self.rng.choice(clear)
        else:
            for _ in range(20):
                got = self._open_index(2.5)
                if not got:
                    continue
                (q, h) = got
                p = (q[0] + math.sin(h) * self.rw, q[1] - math.cos(h) * self.rw)
                if usable(p, h):
                    self.zebra(p, h)
                    break
            else:
                return None
        speed = self.rng.uniform(0.1, 0.35)
        self.mover(0.0, speed, half=self.hw + 0.45, r=self.rng.uniform(0.14, 0.2), h=self.rng.uniform(1.4, 1.8), rgb=self._colour(),
                   phase=self.rng.choice((-1, 1)), at=p, heading=h, base='pedestrian')
        return f'{speed:.2f} m/s at ({p[0]:.2f}, {p[1]:.2f})'

    def add_items(self):
        self.road_samples, self.route_samples = self.net.samples(), np.asarray(self.route_points())
        self.drive_samples = np.asarray(self.route_points() + [q for seq in self.legs() for u, v in zip(seq, seq[1:]) for q in _densify([u, v])])
        for name, (prob, lo, hi) in ITEMS.items():
            if self.rng.random() >= prob:
                continue
            for _ in range(self.rng.randint(lo, hi)):
                before = (len(self.sdf), len(self.statics), len(self.circles), len(self.walls), len(self.solids3d), len(self.targets), len(self.extra_points))
                desc = getattr(self, f'_item_{name}')()
                if desc is None:
                    self.impossible.append(f'{name}: no legal place found (seed {self.seed})')
                    break
                # every solid item must leave the route passable (two legal items can close a road together): otherwise take it out and say so
                if len(self.statics) > before[1] and self.reachable() is not None:
                    del self.sdf[before[0]:], self.statics[before[1]:], self.circles[before[2]:], self.walls[before[3]:], self.solids3d[before[4]:]
                    del self.targets[before[5]:], self.extra_points[before[6]:]
                    self.impossible.append(f'{name}: would block the route, removed (seed {self.seed}): {desc}')
                    continue
                # a scattered item is unknown to the venue survey: never a localisation landmark
                del self.circles[before[2]:], self.walls[before[3]:]
                self.item_solids += self.statics[before[1]:]
                if name in IN_ROAD:
                    self.obstacles |= {o[1] for o in self.statics[before[1]:]}
                self.item_count[name] = self.item_count.get(name, 0) + 1
                self.extremities.append(f'{name}: {desc}')

    def legs(self):
        """Every driven sequence of waypoints: the main route (with the alternate in place of the closed stretch), each branch, finish."""
        # the parking placeholder waypoint is deliberately off the bay (the P sign corrects it): use the real slot
        spot = lambda w: self.parking['slot'] if self.parking and w[2].startswith('Parking Bay') else w[:2]
        seqs = [[(0.0, 0.0)] + [spot(w) for w in self.wps]]
        names = [w[2] for w in self.wps]
        for a in self.alternates:
            i, j = names.index(a['alt_for']), names.index(a['rejoin'])
            seqs.append([spot(w) for w in self.wps[i - 1:i]] + [w[:2] for w in a['waypoints']] + [self.wps[j][:2]])
            seqs[0] = [(0.0, 0.0)] + [spot(w) for w in self.wps[:i]] + [w[:2] for w in a['waypoints']] + [spot(w) for w in self.wps[j:]]
        if self.decision:
            seqs += [[self.decision['zone']] + [w[:2] for w in v] + [self.decision['rejoin']] for v in self.branches.values()]
        if self.finish:
            seqs.append([self.wps[-1][:2]] + [w[:2] for w in self.finish['via']] + [tuple(self.finish['target'])])
        return seqs

    def reachable(self, res=0.1):
        """Grid search: every leg of every sequence has a way for the footprint plus 0.10 m each side (GAP) through the static solids, the
        obstacles included (their legal gap). The barrier is handled through its alternate. Returns None or the first blocked leg."""
        seqs = self.legs()
        pts = np.array([p for s in seqs for p in s])
        lo = pts.min(axis=0) - 5.0
        nx, ny = (int(v) for v in (pts.max(axis=0) + 5.0 - lo) / res + 1)
        blocked = np.zeros((nx, ny), bool)
        for o in self.statics:
            ext = (abs(o[4] * math.cos(o[6])) + abs(o[5] * math.sin(o[6])), abs(o[4] * math.sin(o[6])) + abs(o[5] * math.cos(o[6]))) if o[0] == 'box' else (o[4], o[4])
            i0, i1 = (max(0, int((o[2] + s * (ext[0] + GAP) - lo[0]) / res)) for s in (-1, 1))
            j0, j1 = (max(0, int((o[3] + s * (ext[1] + GAP) - lo[1]) / res)) for s in (-1, 1))
            gx, gy = np.meshgrid(lo[0] + res * np.arange(i0, min(i1 + 2, nx)), lo[1] + res * np.arange(j0, min(j1 + 2, ny)), indexing='ij')
            if gx.size:
                blocked[i0:i0 + gx.shape[0], j0:j0 + gx.shape[1]] |= solid_dists(gx, gy, o) < GAP
        cell = lambda p: (int(round((p[0] - lo[0]) / res)), int(round((p[1] - lo[1]) / res)))
        for seq in seqs:
            for a, b in zip(seq, seq[1:]):
                s, g = cell(a), cell(b)
                if blocked[g]:
                    if any(o[1] in self.obstacles and solid_dist(b, o) < GAP for o in self.statics):
                        continue                          # a waypoint beyond or in the barrier: driven through the alternate
                    return (a, b)
                near = max(abs(s[0] - g[0]), abs(s[1] - g[1]))
                seen, todo = {s}, deque([s])
                while todo and g not in seen:
                    c = todo.popleft()
                    for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        n = (c[0] + d[0], c[1] + d[1])
                        # a detour, not a different way round the city: stay near the leg
                        if (n in seen or not (0 <= n[0] < nx and 0 <= n[1] < ny) or blocked[n]
                                or max(abs(n[0] - g[0]), abs(n[1] - g[1])) > near + int(2.0 / res)):
                            continue
                        seen.add(n)
                        todo.append(n)
                if g not in seen:
                    return (a, b)
        return None

    # ------------------------------------------------------------------------------------------------ the street network and what is on the lots
    def build_network(self):
        """Streets from the driven line, cross streets, the roundabout, the perimeter road, the family's filler streets, barriers, kerbs."""
        net = self.net = FN.Network(self.hw)
        net.keep = list(self.keep_rects)
        streets = self.streets + [self.lane]
        route = [net.add(FN.offset(_densify(s), -self.rw), 'route') for s in streets if len(s) > 1 and math.dist(s[0], s[-1]) > 0.5]
        extra = [net.add(s, 'route') for s in self.streets_extra]
        cross = [(net.add(p, 'cross'), side) for p, side in self.crosses]
        spokes = []
        for centre, rr, circle, sp in self.circles_road:
            net.add(circle, 'circle')
            net.discs.append((centre[0], centre[1], rr))
            spokes += [net.add(s, 'cross') for s in sp]
        pts = self.route_points() + self.extra_points + [tuple(p) for r in net.roads for p in r.a]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        rng = random.Random(f'net:{self.case}:{self.seed}')
        box = (min(xs), min(ys), max(xs), max(ys))
        arterial = self.family == 'arterial'
        curve = dict(organic=2.2, park=2.0).get(self.family, 0.0)
        if arterial:                                     # no perimeter road: a main road with side streets that end at barriers
            net.bbox = (box[0] - 12.0, box[1] - 9.0, box[2] + 12.0, box[3] + 9.0)
            for r in route + extra:
                if abs(FN.tangents(r.a)[:, 1]).mean() < 0.3:
                    r.kind = 'main'
        else:
            radius = 0.45 * min(box[2] - box[0] + 14.0, box[3] - box[1] + 14.0) if self.family == 'loop' else 4.0
            net.ring_road(box, 7.0, radius=radius, wobble=3.0 if curve else 0.0, rng=rng)
        h = FN.Hash(net.roads)

        def grow(road, end):
            limit = (14.0 if road.kind == 'main' else 10.0) if arterial else 400.0
            net.extend(road, end, h, 2 * self.hw + 0.3, limit=limit, curve=curve)
            h.add(road.a, net.roads.index(road))
        for r in route + extra:
            grow(r, 0)
            grow(r, -1)
        for r, side in cross:
            if not side:
                grow(r, 0)
            grow(r, -1)
        for r in spokes:
            grow(r, -1)
        if arterial:
            ends = np.vstack([r.a for r in net.roads])
            net.ring = None
            x0, y0, x1, y1 = (*ends.min(axis=0), *ends.max(axis=0))
        else:
            x0, y0, x1, y1 = net.ring
        for axis, step, curve, stub in FILL[self.family]:
            lo, hi, span = (y0, y1, (x0, x1)) if axis == 0 else (x0, x1, (y0, y1))
            net.fill(step, h, rng, axis, lo, hi, span, curve=curve, stub=stub, block=BLOCK.get(self.family, 7.5))
        net.trim()
        for p, hd in net.dead_ends():
            self.box('dead_end_barrier', p[0], p[1], 0.0, 0.12, 2 * self.hw, 0.5, '0.85 0.12 0.10', yaw=hd)
            self.tape(p[0] - 0.5 * math.cos(hd), p[1] - 0.5 * math.sin(hd), 0.25, 2 * self.hw - 0.2, '0.97 0.97 0.97', yaw=hd, z=0.005)
        t = PERIM['T']
        ring = np.vstack([r.a for r in net.roads if arterial or r.kind == 'ring'] + [np.asarray(self.extra_points)])
        m = (6.0 if arterial else 0.0) + self.hw + 1.6
        x0, y0, x1, y1 = self.bnd = (round(float(ring[:, 0].min()) - m, 2), round(float(ring[:, 1].min()) - m, 2),
                                     round(float(ring[:, 0].max()) + m, 2), round(float(ring[:, 1].max()) + m, 2))
        for cx, cy, sx, sy in (((x0 + x1) / 2, y0 - t / 2, x1 - x0 + 2 * t, t), ((x0 + x1) / 2, y1 + t / 2, x1 - x0 + 2 * t, t),
                               (x0 - t / 2, (y0 + y1) / 2, t, y1 - y0), (x1 + t / 2, (y0 + y1) / 2, t, y1 - y0)):
            self.box('perimeter_wall', cx, cy, 0.0, sx, sy, PERIM['H'], '0.75 0.75 0.80')
        self.lines = net.lines()
        if STYLE[self.family][1]:
            self.add_kerbs()

    def add_kerbs(self):
        """Kerb along both road edges; dropped at junctions, zebras, lay-bys and the bay. Judge solids, and soft walls of the venue map."""
        mouths = [(p[0] - math.sin(h) * s * self.hw, p[1] + math.cos(h) * s * self.hw, 0.5) for p, h in self.zebras for s in (-1, 1)]
        route = np.asarray(self.route_points())
        for run in self.net.kerbs(self.kerb_drops, mouths):
            for x0, y0, x1, y1 in FN.simplify(run):
                cx, cy, L, a = (x0 + x1) / 2, (y0 + y1) / 2, math.hypot(x1 - x0, y1 - y0), math.atan2(y1 - y0, x1 - x0)
                o = ('box', f'kerb_{len(self.kerbs) + 1}', cx, cy, L / 2, KERB_W / 2, a)
                self.kerbs.append(o)
                self.statics.append(o)
                if solid_dists(route[:, 0], route[:, 1], o).min() < 4.0:
                    self.soft.append([x0, y0, x1, y1])

    def add_buildings(self):
        """What stands on the lots, by family: blocks of houses or storage racks fronting the streets (set back ASSUMED 0.5-1.5 m, so the
        LiDAR sees real fronts), else drums, tyre stacks, trees and hedges."""
        kind = STYLE[self.family][0]
        rng = random.Random(f'blocks:{self.case}:{self.seed}')
        x0, y0, x1, y1 = self.bnd
        samples = np.vstack([self.net.samples(), np.asarray(self.route_points())])
        movers = [p for m in self.movers for p in _densify([m['a'], m['b']])]
        placed = []                                       # (corners) of every block

        def free(cx, cy, hx, hy, yaw, road_gap, gap):
            o = ('box', '', cx, cy, hx, hy, yaw)
            cs = _corners(cx, cy, hx, hy, yaw)
            if any(not (x0 + 0.2 < px < x1 - 0.2 and y0 + 0.2 < py < y1 - 0.2) for px, py in cs):
                return False
            if solid_dists(samples[:, 0], samples[:, 1], o).min() < road_gap:
                return False
            if movers and min(rect_point_dist(p, o) for p in movers) < 0.5:
                return False
            if any(rect_point_dist((a, b), o) < r for a, b, r in self.clear_areas):
                return False
            grown = _corners(cx, cy, hx + gap, hy + gap, yaw)
            if any(_overlap(grown, q) for q in placed) or any(_overlap(grown, _corners((r[0] + r[2]) / 2, (r[1] + r[3]) / 2, (r[2] - r[0]) / 2, (r[3] - r[1]) / 2, 0.0)) for r in self.patches):
                return False
            reach = math.hypot(hx, hy) + 0.3
            return all(rect_point_dist((s[2], s[3]), o) >= (s[4] if s[0] == 'circle' else math.hypot(s[4], s[5])) + 0.3 for s in self.statics
                       if not s[1].startswith(('kerb', 'perimeter', 'dead_end')) and math.hypot(s[2] - cx, s[3] - cy) < reach + 6.0)

        if kind == 'racks':                               # warehouse: parallel rows of racks filling the floor between the aisles
            for gy in np.arange(y0 + 1.0, y1 - 1.0, 1.9):
                gx = x0 + 2.0
                while gx < x1 - 2.0:
                    for w in (3.6, 2.0):
                        if free(gx + w / 2, gy, w / 2, 0.35, 0.0, self.hw + 0.5, 0.15):
                            self.box('rack', gx + w / 2, gy, 0.0, w, 0.7, rng.uniform(1.2, 1.9), rng.choice(('0.15 0.25 0.55', '0.75 0.40 0.08', '0.45 0.45 0.47')))
                            placed.append(_corners(gx + w / 2, gy, w / 2, 0.35, 0.0))
                            self.buildings += 1
                            gx += w + 0.5
                            break
                    else:
                        gx += 0.5
            return
        if kind == 'buildings':
            for road in [r for r in self.net.roads if r.kind != 'circle']:
                a = road.a
                t = FN.tangents(a)
                for side in (1, -1):
                    s = rng.uniform(0.0, 2.0)
                    while s < len(a) * FN.STEP:
                        w, d = rng.uniform(3.0, 8.0), rng.uniform(3.0, 6.0)
                        done = False
                        for w_, d_ in ((w, d), (3.2, 3.2)):
                            i = min(len(a) - 1, int((s + w_ / 2) / FN.STEP))
                            yaw = math.atan2(t[i, 1], t[i, 0])
                            out = self.hw + rng.uniform(0.6, 1.5) + d_ / 2
                            cx, cy = a[i, 0] - side * t[i, 1] * out, a[i, 1] + side * t[i, 0] * out
                            if free(cx, cy, w_ / 2, d_ / 2, yaw, self.hw + 0.5, 0.4):
                                tone = rng.choice(('0.72 0.40 0.30', '0.86 0.78 0.60', '0.45 0.55 0.70', '0.80 0.60 0.48', '0.55 0.66 0.52'))
                                self.box('building', cx, cy, 0.0, w_, d_, rng.uniform(2.0, 6.0), tone, yaw=yaw)
                                placed.append(_corners(cx, cy, w_ / 2, d_ / 2, yaw))
                                self.buildings += 1
                                s += w_ + rng.uniform(0.8, 2.5)
                                done = True
                                break
                        if not done:
                            s += 1.0
            return
        step = dict(drums=5.5, tyres=4.0, trees=3.8)[kind]
        for gx in np.arange(x0 + 1.2, x1 - 1.0, step):
            for gy in np.arange(y0 + 1.2, y1 - 1.0, step):
                cx, cy = gx + rng.uniform(-0.6, 0.6), gy + rng.uniform(-0.6, 0.6)
                if kind == 'trees' and rng.random() > 0.65:
                    sx, sy = rng.uniform(0.8, 2.0), rng.uniform(0.3, 0.6)
                    if free(cx, cy, sx / 2, sy / 2, 0.0, self.hw + 0.5, 0.2):
                        self.box('hedge', cx, cy, 0.0, sx, sy, rng.uniform(0.35, 0.6), '0.12 0.38 0.12')
                        self.buildings += 1
                    continue
                r = dict(drums=rng.uniform(0.2, 0.3), tyres=0.3, trees=rng.uniform(0.045, 0.12))[kind]
                h = dict(drums=rng.uniform(0.6, 0.9), tyres=rng.uniform(0.4, 0.55), trees=rng.uniform(1.0, 1.4))[kind]
                if free(cx, cy, r, r, 0.0, self.hw + 0.5, 0.2):
                    self.cyl(dict(drums='drum', tyres='tyre_stack', trees='tree_trunk')[kind], cx, cy, r, h,
                             dict(drums='0.15 0.30 0.70', tyres='0.06 0.06 0.06', trees='0.35 0.22 0.10')[kind])
                    if kind == 'trees':
                        self.cyl('tree_crown', cx, cy, rng.uniform(0.4, 0.8), rng.uniform(0.4, 0.7), '0.1 0.45 0.12', z0=h, solid=False, collide=False)
                    self.buildings += 1

    def road_text(self):
        """Pavement, asphalt, lane lines and kerbs as four static models (visual only, except the kerbs)."""
        kerbed, surface = STYLE[self.family][1], STYLE[self.family][3]
        if self.rain_fog()[0]:
            surface = ' '.join(f'{float(c) * 0.6:.2f}' for c in surface.split())

        def model(name, parts, collide=False):
            out = []
            for k, (cx, cy, z0, a, L, w, h, rgb) in enumerate(parts):
                pose = f'<pose>{_f(cx)} {_f(cy)} {z0 + h / 2:.5f} 0 0 {a:.5f}</pose>'
                geom = f'<geometry><box><size>{L:.3f} {w:.3f} {h:.4f}</size></box></geometry>'
                col = f'<collision name="c{k}">{pose}{geom}</collision>' if collide else ''
                out.append(f'{col}<visual name="v{k}">{pose}{geom}{_mat(rgb)}</visual>')
            return f'    <model name="{name}"><static>true</static><link name="l">' + ''.join(out) + '</link></model>\n' if out else ''

        def strips(width, z0, h, rgb):
            boxes, joints = [], []
            for r in self.net.roads:
                segs = FN.simplify(r.a, 0.03)
                prev = None
                for x0, y0, x1, y1 in segs:
                    a = math.atan2(y1 - y0, x1 - x0)
                    boxes.append(((x0 + x1) / 2, (y0 + y1) / 2, z0, a, math.hypot(x1 - x0, y1 - y0) + 0.02, width, h, rgb))
                    if prev is not None and abs(math.atan2(math.sin(a - prev), math.cos(a - prev))) > 0.02:
                        joints.append((x0, y0))
                    prev = a
            return boxes, [(x, y, z0, width / 2, h, rgb) for x, y in joints]

        def discs(name, parts):
            out = []
            for k, (x, y, z0, r, h, rgb) in enumerate(parts):
                geom = f'<geometry><cylinder><radius>{r:.3f}</radius><length>{h:.4f}</length></cylinder></geometry>'
                out.append(f'<visual name="d{k}"><pose>{_f(x)} {_f(y)} {z0 + h / 2:.5f} 0 0 0</pose>{geom}{_mat(rgb)}</visual>')
            return f'    <model name="{name}"><static>true</static><link name="l">' + ''.join(out) + '</link></model>\n' if out else ''
        pave, pave_j = strips(2 * self.hw + 2.0, 0.0, 0.0004, PAVEMENT) if kerbed else ([], [])
        road, road_j = strips(2 * self.hw, 0.0, 0.001, surface)
        for x0, y0, x1, y1 in self.patches:
            road.append(((x0 + x1) / 2, (y0 + y1) / 2, 0.0, 0.0, x1 - x0, y1 - y0, 0.0011, surface))
        rng = random.Random(f'marks:{self.case}:{self.seed}')
        lines = []
        for got in self.lines:
            parts = [(name, *got[name]) for name in ('left', 'centre', 'right')]
            if got['kind'] == 'main':                         # the arterial main road: double solid yellow
                pts, keep = got['centre']
                parts[1:2] = [('double', FN.offset(pts, d), keep) for d in (0.08, -0.08)]
            for name, pts, keep in parts:
                on = keep.copy()
                if name == 'centre':                          # dashed: 0.7 m of paint, 0.4 m gap
                    on &= (np.arange(len(pts)) * FN.STEP) % 1.1 < 0.7
                rgb = '0.95 0.80 0.15' if name == 'double' else '0.95 0.95 0.92'
                run = []
                for i in range(len(pts) + 1):
                    if i < len(pts) and on[i]:
                        run.append(pts[i])
                        continue
                    for x0, y0, x1, y1 in FN.simplify(run) if len(run) > 1 else ():
                        c = '0.62 0.62 0.58' if self.seed and rng.random() < 0.15 else rgb      # faded paint
                        lines.append(((x0 + x1) / 2, (y0 + y1) / 2, 0.0011, math.atan2(y1 - y0, x1 - x0), math.hypot(x1 - x0, y1 - y0) + 0.02, 0.07, 0.003, c))
                    run = []
        kerbs = [(o[2], o[3], 0.0, o[6], 2 * o[4] + 0.02, KERB_W, KERB_H, '0.85 0.83 0.75') for o in self.kerbs]
        return (model('road_pavement', pave) + discs('road_pavement_joints', pave_j) + model('road_surface', road) + discs('road_joints', road_j) + model('lane_lines', lines) + model('road_kerbs', kerbs, collide=True))

    def finalize(self):
        """Buildings, then the checks: nothing in the route corridor, a legal gap round every obstacle."""
        self.add_buildings()
        blocked = self.reachable()
        if blocked:
            raise RuntimeError(f'finale {self.case} seed {self.seed} {self.family}: no legal gap between {blocked[0]} and {blocked[1]}')
        bad = corridor_problems(self)
        if bad:
            raise RuntimeError(f'finale {self.case} seed {self.seed} {self.family}: route corridor: {bad[:6]}')
        return self

    def boundary(self):
        return self.bnd

    def length(self):
        d = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(self.path, self.path[1:]))
        run = lambda leg: sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(leg, leg[1:]))
        return d + max((run(leg) for leg in self.side_legs), default=0.0)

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
        mu = RAIN_MU[rain] if rain else 0.9
        colour = STYLE[self.family][2]
        spec = ''
        if rain:                                                      # wet ground: darker and shinier
            colour = ' '.join(f'{float(c) * 0.6:.2f}' for c in colour.split())
            spec = '<specular>0.7 0.7 0.75 1</specular>'
        ground = (f'    <model name="ground_plane"><static>true</static><pose>{gx:.3f} {gy:.3f} 0 0 0 0</pose><link name="link">'
                  f'<collision name="collision">{geom}<surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface></collision>'
                  f'<visual name="visual">{geom}{_mat(colour, spec)}</visual></link></model>\n')
        routes = [('main', self.path)] + [(f'side {i}', leg) for i, leg in enumerate(self.side_legs)]
        note = ''.join(f'    <!-- route {n}: ' + ' '.join(f'{x:.2f},{y:.2f}' for x, y in (leg[::4] + [leg[-1]])) + ' -->\n' for n, leg in routes)
        return head + note + ground + self.lamp_text() + self.road_text() + ''.join(self.sdf) + '  </world>\n</sdf>\n'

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
        return next((p for p in parts if p in RAIN_MU), None), next((p for p in parts if p.startswith('fog')), None)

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
def corridor_problems(L):
    """Self-check: solids (other than deliberate obstacles) in the footprint + 0.10 m corridor of the driven lines and of the straight
    waypoint legs, and anything hanging lower than OVER_H over it. Returns a list of texts, empty = legal."""
    pts = list(L.path) + [p for leg in L.side_legs for p in leg]
    for seq in L.legs():
        for a, b in zip(seq, seq[1:]):
            if any(o[1] in L.obstacles and math.hypot(o[2] - (a[0] + b[0]) / 2, o[3] - (a[1] + b[1]) / 2) < math.dist(a, b) / 2 + 2.0 for o in L.statics):
                continue                                   # the leg meant to meet the barrier or to pass an item
            pts += _densify([a, b], 0.05)
    a = np.asarray(pts)
    out = []
    for o in L.statics:
        if o[1] in L.obstacles or o[1].startswith('perimeter'):
            continue
        d = float(solid_dists(a[:, 0], a[:, 1], o).min())
        if d < GAP:
            i = int(solid_dists(a[:, 0], a[:, 1], o).argmin())
            out.append(f'{o[1]} {d:.2f} m from the route at ({a[i, 0]:.1f}, {a[i, 1]:.1f})')
    for s in L.solids3d:
        z0 = s[-2]
        if not 0.05 < z0 < OVER_H:
            continue
        o = ('box', 'overhang', s[1], s[2], s[3], s[4], s[5]) if s[0] == 'box' else ('circle', 'overhang', s[1], s[2], s[3])
        if float(solid_dists(a[:, 0], a[:, 1], o).min()) < GAP:
            out.append(f'overhang {z0:.2f} m over the route at ({o[2]:.1f}, {o[3]:.1f})')
    return out


def _nav_one(L, el, ramp_deg):
    L.go(1.0, 'Lane')
    if el == 'ramp':
        L.ramp(ramp_deg)
    else:
        getattr(L, el)()


def _sbends(L, s=1):
    """Sharp curves: S-bends of 90 and 120 degrees, both bulging to side s."""
    R = 2.8
    L.reserve(0.0, 24.0, -6.0 if s > 0 else -12.0, 12.0 if s > 0 else 6.0)
    L.go(1.0, 'Lane')
    L.arc(R, 90 * s, name='S90', markers=True)
    L.go(1.0, 'S90 Mid')
    L.arc(R, -90 * s, name='S90', markers=True)
    L.go(1.5, 'Lane')
    L.arc(R, 120 * s, name='S120', markers=True)
    L.go(1.0, 'S120 Mid')
    L.arc(R, -120 * s, name='S120', markers=True)
    L.go(1.5, 'Lane')


def _traffic(L, order):
    """Speed limit with breaker, signal at a junction, STOP at a junction: each on its own stretch."""
    for el in order:
        L.go(1.0, 'Lane')
        if el == 'speed':
            L.sign('speed', 2.0, speed=30)
            L.go(3.0, 'Speed Checkpoint')
            L.speed_breaker()
            L.cross(3.0)
            L.go(6.0, 'Junction passed')
        elif el == 'signal':
            L.traffic_signal(3.0)
            L.go(2.0, 'Signal Lane')
            L.go(1.2, 'Signal line')
            L.cross(3.0)
            L.go(6.0, 'Signal junction passed')
        else:
            L.sign('stop', 4.0)
            L.go(2.5, 'Stop Lane')
            L.cross(4.1)
            L.go(7.5, 'Stop Exit')


def _movers(L, n=2):
    at = [6.0 + 7.5 * k + L.v(-0.5, 0.5) for k in range(n)]
    for k, fwd in enumerate(at):
        L.cross(fwd)
        L.reserve(fwd - L.hw - 1.5, fwd - L.hw)
        L.mover(fwd - L.hw - 0.55, L.v(0.12, 0.35) if k == 0 else L.v(0.15, 0.30), r=L.v(0.15, 0.25), h=L.v(0.7, 1.2), phase=1 if k % 2 == 0 else -1,
                rgb=f'{L.v(0.3, 0.7):.2f} 0.1 {L.v(0.5, 0.8):.2f}')          # movers cross at the junction's zebra, like pedestrians
    L.go(at[-1] + 5.0, 'Movers cleared')


TITLES = dict(F1='autonomous navigation', F1S='steep ramp (may exceed the rover)', F2='traffic management', F3='dynamic obstacle avoidance',
              F4='smart decision zone', F5='grasp and carry', F6='precision parking', F7='emergency response: blocked route', F8='return mission',
              F9='full grand finale city')


def build(case, seed=0, light=None, family=None, weather=None):
    """The Layout of one case. seed 0 = base map. Raises RuntimeError when the world fails the corridor check."""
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
    if key == 'F9':
        L.rise = 8.0
    L.go(L.v(1.5, 2.5) + 0.5, 'Start Lane')
    if key == 'F1':
        L.connector()
        for k, (el, sgn) in enumerate(zip(nav, (1, 1, -1, -1, 0))):      # each element on its own street: E, N, W, N, E
            _nav_one(L, el, ramp_deg)
            L.go(1.5, 'Lane')
            if sgn:
                L.turn(sgn)
        _sbends(L, 1)
        L.cross(4.0)
        L.go(8.0, 'Junction passed')
        L.cross(3.0, 1)
        L.go(7.0, 'Finish')
    elif key == 'F1S':
        L.connector()
        L.go(1.0, 'Lane')
        L.ramp(35.0 if not seed else round(r.uniform(25.0, 50.0), 1))
        L.go(3.0, 'Finish')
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
        L.go(3.0, 'Finish')
    elif key == 'F5':
        L.connector()
        L.payload_station()
        L.speed_breaker()                          # the object is carried over a breaker to the end
        L.cross(3.5)
        L.go(8.0, 'Finish')
    elif key == 'F6':
        yaw = F6_YAW[case[2]] + (round(r.uniform(-10, 10)) if seed and case[2] != 'a' else 0)
        L.connector()
        L.go(L.v(3.0, 4.0), 'Lane')
        L.parking_bay(yaw, exit_back=False)
    elif key == 'F7':
        L.connector()
        L.blocked_route()
        L.go(3.0, 'Destination')
    elif key == 'F8':                              # out, round the blocks, back in the other lane of the start street
        L.go(11.0, 'Out 1')
        L.connector()
        L.go(3.0, 'Out 2')
        L.turn(1)
        L.go(9.0, 'Out 3')
        L.turn(1)
        L.go_to(7.0 + R_LEFT, 'Back 1')
        L.turn(1)
        L.go(L.pos[1] - (-2 * L.rw + R_RIGHT), 'Back 2')
        L.turn(-1)
        y = -2 * L.rw
        L.finish_zone((0.3, y), [(3.5, y)])
    else:   # F9: the city, four avenues, every task zone, back to the start
        for el in nav[:3]:
            _nav_one(L, el, ramp_deg)
        L.cross(3.5)
        L.go_to(55.0, 'Avenue 1 end')
        L.turn(1)
        L.go(14.0 - 2 * R_LEFT, 'Link')
        L.turn(1)
        for el in nav[3:]:                         # avenue 2, westbound
            _nav_one(L, el, ramp_deg)
        L.roundabout()
        _movers(L)
        L.go_to(-3.0, 'Avenue 2 end')
        L.turn(-1)
        L.go(14.0 - 2 * R_RIGHT, 'Link')
        L.turn(-1)
        _traffic(L, traffic)                       # avenue 3, eastbound
        L.payload_station()
        L.go_to(max(55.0, L.pos[0] + 2.0), 'Avenue 3 end')
        L.turn(1)
        L.go(14.0 - 2 * R_LEFT, 'Link')
        L.turn(1)
        L.go(1.0, 'Lane')                          # avenue 4, westbound
        L.blocked_route()
        L.go(1.0, 'Lane')
        L.decision_zone('qr')
        L.go(3.0, 'Lane')
        L.parking_bay(90)
        L.go_to(-9.0, 'Avenue 4 end')
        L.turn(1)
        L.go(L.pos[1] - R_LEFT, 'Return')
        L.turn(1)
        L.finish_zone((0.3, 0.0), [(-3.5, 0.0)])
    L.build_network()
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
