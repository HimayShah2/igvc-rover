"""Mirror-S course (owner 2026-12-20): the route and map files load with the planner's loader, every waypoint is inside the hard boundary,
the boundary is a simple polygon, and no route leg crosses a soft tape wall."""
import math
import os
import sys

import numpy as np
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_planning')]
from igvc_planning.soft_map import dist_to_segments, load_optional_map, segments_intersect  # noqa: E402

ROUTE = os.path.join(ROOT, 'tools', 'real', 'routes', 'mirror_s_route.yaml')
MAP = os.path.join(ROOT, 'tools', 'real', 'routes', 'mirror_s_map.yaml')
OWNER_WPS = [(3, 0), (6, 0), (7.5, -1.5), (7.061, -2.561), (6, -3), (3, -3), (1.5, -3), (0, -4.5), (0.439, -5.561), (1.5, -6), (4.5, -6), (6.8, -6), (9, -6)]


def waypoints():
    return [(float(w[0]), float(w[1]), str(w[2])) for w in yaml.safe_load(open(ROUTE))['waypoints']]


def inside(poly, x, y):
    c = False
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            c = not c
    return c


def boundary():
    segs, b = load_optional_map(MAP)
    return segs, list(zip(b[0::2], b[1::2]))


def test_both_files_load():
    segs, poly = boundary()
    assert segs.shape[1] == 4 and len(segs) > 40 and len(poly) > 10
    assert len(waypoints()) >= len(OWNER_WPS)


def test_owner_waypoints_are_all_in_the_route_in_order():
    wps = [(w[0], w[1]) for w in waypoints()]
    i = 0
    for ox, oy in OWNER_WPS:
        while i < len(wps) and math.hypot(wps[i][0] - ox, wps[i][1] - oy) > 0.01:
            i += 1
        assert i < len(wps), f'owner waypoint ({ox}, {oy}) missing or out of order'
    assert 'Parking Approach yaw=0' in [w[2] for w in waypoints()] and waypoints()[-1][2] == 'Parking Bay yaw=0'


def test_every_waypoint_is_inside_the_boundary_with_room():
    _, poly = boundary()
    arr = np.array(poly)
    edges = np.hstack([arr, np.roll(arr, -1, axis=0)])
    for x, y, name in [(0.0, 0.0, 'start')] + waypoints():
        assert inside(poly, x, y), f'{name} ({x}, {y}) is outside the boundary'
        assert float(dist_to_segments(np.array([x]), np.array([y]), edges)[0]) > 0.9, f'{name} is within 0.9 m of the hard cut'


def test_boundary_is_a_simple_polygon():
    _, poly = boundary()
    n = len(poly)
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            assert not segments_intersect(poly[i], poly[(i + 1) % n], poly[j], poly[(j + 1) % n]), f'boundary edges {i} and {j} cross'


def test_tape_walls_sit_at_088_from_the_centreline_and_the_route_never_crosses_them():
    segs, _ = boundary()
    # centreline sample points: leg 1, right U-turn, leg 2, left U-turn, leg 3
    pts = [(x, 0.0) for x in np.linspace(0, 6, 13)]
    pts += [(6 + 1.5 * math.sin(math.radians(a)), -1.5 + 1.5 * math.cos(math.radians(a))) for a in range(0, 181, 10)]
    pts += [(x, -3.0) for x in np.linspace(6, 1.5, 10)]
    pts += [(1.5 - 1.5 * math.sin(math.radians(a)), -4.5 + 1.5 * math.cos(math.radians(a))) for a in range(0, 181, 10)]
    pts += [(x, -6.0) for x in np.linspace(1.5, 10, 18)]
    d = dist_to_segments(np.array([p[0] for p in pts]), np.array([p[1] for p in pts]), segs)
    assert 0.84 < float(d.min()) and float(d.max()) < 0.90          # chords of 15 deg cut at most 0.013 m inside the arc
    prev = (0.0, 0.0)
    for x, y, name in waypoints():
        for s in segs:
            assert not segments_intersect(prev, (x, y), (s[0], s[1]), (s[2], s[3])), f'leg to {name} crosses a tape wall'
        prev = (x, y)


def test_map_frame_is_the_route_frame():
    assert yaml.safe_load(open(MAP))['origin'] == [0.0, 0.0]
