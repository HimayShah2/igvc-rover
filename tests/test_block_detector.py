"""Camera block detector (owner 2026-12-20): a grey 20 cm block on a grey textured floor is found, tape and a flat mat are rejected. Synthetic images from the
same pinhole model as the ground projector (down camera: 640x360, z 0.30, pitch 0.611, hfov 1.4)."""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_perception'), os.path.join(ROOT, 'src', 'igvc_description')]
cv2 = pytest.importorskip('cv2')
from igvc_perception.block_detector import BlockConfirmer, detect_blocks, point_to_pixel  # noqa: E402
from igvc_perception.lane_geometry import GroundProjector  # noqa: E402

P = GroundProjector(640, 360, 1.4, 0.24, 0.145, 0.30, 0.611)


def floor(seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((360, 640), 125.0) + rng.normal(0, 4.0, (360, 640))
    return cv2.GaussianBlur(img, (3, 3), 0)


def poly(img, pts3, val):
    px = [point_to_pixel(P, *p) for p in pts3]
    cv2.fillPoly(img, [np.round(np.array(px)).astype(np.int32)], float(val))


def add_block(img, cx, cy, s=0.2):
    """grey cube centred (cx, cy) on the floor, seen from the camera: front face (darker), top face (lighter), shadowed left side; thin dark edges."""
    a, b = cx - s / 2, cx + s / 2
    l, r = cy - s / 2, cy + s / 2
    poly(img, [(a, l, 0), (a, r, 0), (a, r, s), (a, l, s)], 85)            # front face (towards the rover)
    poly(img, [(a, l, s), (a, r, s), (b, r, s), (b, l, s)], 165)           # top face
    poly(img, [(a, r, 0), (b, r, 0), (b, r, s), (a, r, s)], 100) if r < 0.145 else poly(img, [(a, l, 0), (b, l, 0), (b, l, s), (a, l, s)], 100)
    return img


def add_tape(img, x0, y0, x1, y1, w=0.05, val=210):
    d = math.hypot(x1 - x0, y1 - y0)
    nx, ny = -(y1 - y0) / d * w / 2, (x1 - x0) / d * w / 2
    poly(img, [(x0 + nx, y0 + ny, 0), (x1 + nx, y1 + ny, 0), (x1 - nx, y1 - ny, 0), (x0 - nx, y0 - ny, 0)], val)
    return img


def run(img):
    return detect_blocks(np.clip(img, 0, 255).astype(np.uint8), P)


@pytest.mark.parametrize('cx,cy', [(1.0, 0.1), (1.4, -0.2), (1.6, 0.3), (0.9, -0.1)])
def test_grey_block_on_grey_floor_is_found_at_the_right_place(cx, cy):
    dets = run(add_block(floor(), cx, cy))
    assert len(dets) == 1, dets
    d = dets[0]
    assert abs(d['x'] - cx) < 0.15 and abs(d['y'] - cy) < 0.12, (d, cx, cy)
    assert 0.12 <= d['w'] <= 0.35


def test_floor_alone_gives_nothing():
    for seed in range(5):
        assert run(floor(seed)) == []


def test_tape_lines_are_rejected():
    img = add_tape(floor(), 0.6, -0.3, 2.4, -0.3)                # along the heading
    img = add_tape(img, 1.2, -0.7, 1.2, 0.7)                     # across (1.4 m wide)
    img = add_tape(img, 0.8, 0.5, 2.0, 0.2, 0.05)                # diagonal
    assert run(img) == []


def test_flat_square_mat_is_rejected():
    img = floor()
    poly(img, [(1.2, -0.1, 0), (1.2, 0.1, 0), (1.4, 0.1, 0), (1.4, -0.1, 0)], 190)       # 0.2 x 0.2 flat on the ground
    assert run(img) == []


def test_confirmation_needs_two_of_three_frames():
    cf = BlockConfirmer(3, 2, 0.25)
    d = dict(x=1.2, y=0.0, r=0.14, w=0.2, d=1.1)
    assert cf.update([d]) == []                                  # first sighting: not yet
    assert len(cf.update([dict(d, x=1.15)])) == 1               # seen again nearby: confirmed
    assert cf.update([]) == [] and cf.update([]) == []          # gone
    assert cf.update([dict(d, x=2.5)]) == []                    # a lone sighting elsewhere
