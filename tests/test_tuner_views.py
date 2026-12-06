"""Pure parts of the GUI view tabs: scan to points, occupancy to image, message to tree, camera projection, velocity estimate."""
import math
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'tuning'))

import tuner_views as V     # noqa: E402


def test_scan_to_base_points_geometry_and_filter():
    # 3 rays: -90, 0, +90 deg at 2 m, plus nan, inf, a too-near and a too-far ray
    ranges = [2.0, 2.0, 2.0, float('nan'), float('inf'), 0.05, 20.0]
    pts = V.scan_to_base_points(ranges, -math.pi / 2, math.pi / 2, 0.12, 8.0, lidar_x=0.425)
    assert pts.shape == (3, 2)
    assert np.allclose(pts[0], [0.425, -2.0], atol=1e-9)        # -90 deg = right
    assert np.allclose(pts[1], [0.425 + 2.0, 0.0], atol=1e-9)    # straight ahead
    assert np.allclose(pts[2], [0.425, 2.0], atol=1e-9)          # +90 deg = left (REP 103)
    assert V.scan_to_base_points([], 0, 0.1, 0.1, 5).shape == (0, 2)
    assert V.scan_to_base_points([float('nan')], 0, 0.1, 0.1, 5).shape == (0, 2)


def test_world_base_roundtrip():
    pose = (1.0, -2.0, 0.7)
    pts = np.array([[0.5, 0.1], [2.0, -1.0]])
    w = V.base_to_world(pts, pose)
    assert np.allclose(V.world_to_base(w, pose), pts)
    # a point 1 m ahead of a rover facing +y (yaw 90 deg) is at world y + 1
    assert np.allclose(V.base_to_world([[1.0, 0.0]], (0.0, 0.0, math.pi / 2)), [[0.0, 1.0]], atol=1e-12)


def test_lidar_circles_to_base_shifts_x_only():
    c = V.lidar_circles_to_base([(1.0, 0.5, 0.1)], 0.425)
    assert np.allclose(c, [[1.425, 0.5, 0.1]])


def test_estimate_velocities_matches_nearest():
    prev = [(0.0, 0.0), (5.0, 5.0)]
    cur = [(0.2, 0.0), (9.0, 9.0)]
    v = V.estimate_velocities(prev, cur, 0.1)
    assert abs(v[0][0] - 2.0) < 1e-9 and abs(v[0][1]) < 1e-9
    assert v[1] is None                                  # nothing within 0.6 m
    assert V.estimate_velocities([], cur, 0.1) == [None, None]
    assert V.estimate_velocities(prev, cur, 0.0) == [None, None]


def test_occupancy_to_rgb_orientation_and_values():
    data = [-1, 0, 100,       # row 0 = lowest y
            0, 0, 50]         # row 1
    img = V.occupancy_to_rgb(3, 2, data)
    assert img.shape == (2, 3, 3) and img.dtype == np.uint8
    # image row 0 is the TOP = highest y = data row 1
    assert (img[0, 0] == 255).all() and (img[0, 2] == 0).all()
    # data row 0 is image row 1: unknown, free, occupied
    assert (img[1, 0] == 205).all() and (img[1, 1] == 255).all() and (img[1, 2] == 0).all()


def test_pose_at_and_tape_accumulator():
    hist = [(1.0, 0.0, 0.0, 0.0), (2.0, 1.0, 0.0, 0.0), (3.0, 2.0, 0.0, 0.0)]
    assert V.pose_at(hist, 2.2) == (1.0, 0.0, 0.0)
    assert V.pose_at([], 1.0) is None
    t = V.TapeAccumulator(cell=0.1)
    assert t.add(np.array([[1.0, 0.0], [1.01, 0.0], [2.0, 0.5]]), (0.0, 0.0, 0.0)) == 2     # two points share a cell
    assert t.add(np.array([[1.0, 0.0]]), (0.0, 0.0, 0.0)) == 0                              # no duplicates
    assert t.add(np.array([[1.0, 0.0]]), None) == 0
    assert t.points().shape == (2, 2)
    capped = V.TapeAccumulator(cell=0.1, max_cells=3)
    capped.add(np.array([[k, 0.0] for k in range(10)]), (0, 0, 0))
    assert len(capped.cells) == 3


def test_trail_min_step():
    tr = V.Trail(min_step=0.1)
    for x in (0.0, 0.05, 0.12, 0.13, 0.3):
        tr.add(x, 0.0)
    assert list(tr.pts) == [(0.0, 0.0), (0.12, 0.0), (0.3, 0.0)]


def test_project_ground_point():
    f, W, H = 453.4, 640, 360
    # straight ahead on the centre line lands on the middle column
    u, v = V.project_ground_point(2.0, 0.0, 0.325, 0.40, 0.08, f, W, H)
    assert abs(u - W / 2) < 1e-9
    # a farther point is higher in the image (smaller v); a point to the left is left of centre (smaller u)
    u2, v2 = V.project_ground_point(3.0, 0.0, 0.325, 0.40, 0.08, f, W, H)
    assert v2 < v
    u3, _ = V.project_ground_point(2.0, 0.5, 0.325, 0.40, 0.08, f, W, H)
    assert u3 < u
    # the horizon of a nose-down camera is above the middle: the ground 1e3 m away is at v = H/2 - f tan(pitch)
    _, vh = V.project_ground_point(1000.0, 0.0, 0.325, 0.40, 0.08, f, W, H)
    assert abs(vh - (H / 2 - f * math.tan(0.08))) < 2.0
    # a point behind the camera is not drawn
    assert V.project_ground_point(-1.0, 0.0, 0.325, 0.40, 0.08, f, W, H) is None
    # the documented camera sees ground from 1.15 m ahead of base_link (REAL_ROVER_TUNING_GUIDE 9.3: 1.15 m to 2.41 m): bottom of the image
    near = V.project_ground_point(1.15, 0.0, 0.325, 0.40, 0.08, f, W, H)
    far = V.project_ground_point(2.41, 0.0, 0.325, 0.40, 0.08, f, W, H)
    assert 0 < far[1] < near[1]
    assert near is not None and abs(near[1] - H) < 12


def test_lane_guide_sign_convention():
    f, W, H = 453.4, 640, 360
    # rover left of the lane centre (offset +0.3): the centre line is to the rover's right = right half of the image
    pts = V.lane_guide_pixels(0.3, 0.0, 0.325, 0.40, 0.08, f, W, H)
    assert pts and all(u > W / 2 for u, _ in pts)
    pts = V.lane_guide_pixels(-0.3, 0.0, 0.325, 0.40, 0.08, f, W, H)
    assert pts and all(u < W / 2 for u, _ in pts)
    pts = V.lane_guide_pixels(0.0, 0.0, 0.325, 0.40, 0.08, f, W, H)
    assert all(abs(u - W / 2) < 1e-6 for u, _ in pts)


def test_image_to_rgb():
    bgr = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
    out = V.image_to_rgb('bgr8', 3, 2, 9, bgr.tobytes())
    assert np.array_equal(out, bgr[:, :, ::-1])
    pad = np.zeros((2, 12), dtype=np.uint8)           # row stride 12 > 9: padding is cut
    pad[:, :9] = bgr.reshape(2, 9)
    assert np.array_equal(V.image_to_rgb('rgb8', 3, 2, 12, pad.tobytes()), bgr)
    g = V.image_to_rgb('mono8', 2, 1, 2, bytes([5, 6]))
    assert g.shape == (1, 2, 3) and (g[0, 0] == 5).all()
    try:
        V.image_to_rgb('16UC1', 2, 1, 4, bytes(4))
        assert False
    except ValueError:
        pass


class _Leaf:
    def get_fields_and_field_types(self):
        return {'x': 'double', 'tags': 'sequence<string>'}

    def __init__(self):
        self.x, self.tags = 1.5, ['a', 'b']


class _Msg:
    def get_fields_and_field_types(self):
        return {'header_id': 'string', 'items': 'sequence<pkg/Leaf>', 'data': 'sequence<uint8>', 'pt': 'pkg/Leaf', 'flag': 'boolean', 'raw': 'sequence<uint8>'}

    def __init__(self):
        self.header_id, self.items, self.data = 'abc', [_Leaf(), _Leaf()], list(range(1000))
        self.pt, self.flag, self.raw = _Leaf(), True, b'\x00\x01'


def test_msg_to_tree_generic_and_truncates():
    tree = V.msg_to_tree(_Msg(), max_items=5, name='t')
    lines = V.tree_to_lines(tree)
    text = '\n'.join(lines)
    assert 'header_id (string): abc' in text
    assert 'flag (boolean): True' in text
    assert 'x (double): 1.5' in text
    assert '995 more items' in text                        # the 1000-byte array is cut after 5
    data = [c for c in tree['children'] if c['name'] == 'data'][0]
    assert len(data['children']) == 6 and data['value'].startswith('[1000]')
    items = [c for c in tree['children'] if c['name'] == 'items'][0]
    assert len(items['children']) == 2 and items['children'][0]['children'][0]['name'] == 'x'
    raw = [c for c in tree['children'] if c['name'] == 'raw'][0]
    assert 'bytes' in raw['value'] or raw['value'].startswith('[2]')


def test_series_and_ranges():
    s = V.Series(window=10.0)
    for t in range(0, 30):
        s.add(float(t), t)
    v = s.view(29.0)
    assert v[0][0] >= -10.0 and v[-1] == (0.0, 29.0)
    assert V.nice_range(1.0, 1.0)[0] < 1.0 < V.nice_range(1.0, 1.0)[1]
    assert V.nice_range(float('nan'), 1.0) == (-1.0, 1.0)
    assert V.fmt_bw(2500) == '2.5 kB/s' and V.fmt_bw(2.5e6) == '2.50 MB/s'
    assert V.range_rings(3.5) == [1.0, 2.0, 3.0]
