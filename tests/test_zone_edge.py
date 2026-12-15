"""Zone-edge detector (optional bottom-camera stop aid): synthetic floor images; dwell / depth parsing of the route words."""
import os
import re
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_perception')]
import cv2  # noqa: E402
from igvc_perception.zone_edge import ZoneEdgeDetector, learn_hsv_range, row_to_ground_x  # noqa: E402

H, W = 360, 640


def floor(seed=0):
    rng = np.random.default_rng(seed)
    img = np.full((H, W, 3), (120, 128, 135), np.uint8)
    return np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)


def with_band(img, r0, r1, bgr=(40, 40, 220)):        # a red tape band across the whole image width
    out = img.copy()
    out[r0:r1] = bgr
    return out


def test_row_to_ground_is_monotonic_and_none_above_the_horizon():
    xs = [row_to_ground_x(v, H, 1.4, W, 0.40, 0.30, 0.611) for v in (60, 120, 200, 300)]
    assert all(x is not None for x in xs) and xs == sorted(xs, reverse=True)      # lower in the image = nearer
    assert row_to_ground_x(0, H, 1.4, W, 0.40, 0.30, 0.05) is None                 # ray above the horizon


def test_tape_edge_found_colour_mode_and_distance():
    det = ZoneEdgeDetector([0, 120, 120], [10, 255, 255], hfov_rad=1.4, cam_x=0.40, cam_z=0.30, pitch_rad=0.611)
    r = det.detect(with_band(floor(), 150, 160))
    assert r is not None and r['mode'] == 'colour' and abs(r['row'] - 150) <= 1
    assert abs(r['x_m'] - row_to_ground_x(150, H, 1.4, W, 0.40, 0.30, 0.611)) < 1e-6
    r2 = det.detect(with_band(floor(), 250, 260))
    assert r2['x_m'] < r['x_m']                                                    # the band lower in the image is nearer


def test_no_edge_on_plain_floor_and_a_wrong_colour_marker():
    det = ZoneEdgeDetector([0, 120, 120], [10, 255, 255])
    assert det.detect(floor()) is None
    assert det.detect(with_band(floor(), 150, 160, (220, 40, 40))) is None         # a blue band is not the configured red


def test_contrast_only_fallback_and_uniform_floor():
    det = ZoneEdgeDetector()                                                       # no colour set: contrast against the floor sample
    assert det.detect(floor(1)) is None and det.detect(floor(2)) is None          # uniform floor, floor sample learned
    r = det.detect(with_band(floor(3), 180, 190, (230, 230, 230)))
    assert r is not None and r['mode'] == 'contrast' and abs(r['row'] - 180) <= 1


def test_thin_noise_rows_do_not_trigger():
    det = ZoneEdgeDetector([0, 120, 120], [10, 255, 255], min_rows=3)
    assert det.detect(with_band(floor(), 150, 152)) is None                        # 2 rows < min_rows
    img = floor()
    img[100:140, 300:320] = (40, 40, 220)                                           # a small patch, not across the width
    assert det.detect(img) is None


def test_learn_colour_from_one_frame():
    assert learn_hsv_range(floor()) is None
    rng = learn_hsv_range(with_band(floor(), 150, 175))
    assert rng is not None
    det = ZoneEdgeDetector(*rng)
    assert det.detect(with_band(floor(4), 200, 210)) is not None


def test_route_words_dwell_and_depth_parse():
    src = open(os.path.join(ROOT, 'src', 'igvc_planning', 'igvc_planning', 'task_state_machine_node.py')).read()
    assert "re.search(r'\\b%s=(-?[0-9.]+)'" in src
    f = lambda d, k: (lambda m: float(m.group(1)) if m else None)(re.search(r'\b%s=(-?[0-9.]+)' % k, d))
    assert f('Nav Stop dwell=4 depth=2.0', 'dwell') == 4.0 and f('Nav Stop dwell=4 depth=2.0', 'depth') == 2.0
    assert f('Leg 1 straight', 'dwell') is None
    assert 'WP_HOLD' in src and "'dwell=' not in desc" in src
