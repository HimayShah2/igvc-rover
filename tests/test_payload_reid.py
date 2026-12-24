"""Re-find after the first pick (recorded sim frames, tests/data/payload_reid): a thin taped ground line behind the pedestals joined them, the deck
rim and the image border into one component that was dropped as cut off."""
import math
import os
import sys

import pytest
import numpy as np

cv2 = pytest.importorskip('cv2')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
from igvc_perception import arm_view  # noqa: E402
from igvc_perception.payload_shape import CameraModel, PayloadParams, detect_payloads  # noqa: E402

FX = 320.0 / math.tan(1.229 / 2.0)
CAM = CameraModel(fx=FX, img_w=640, img_h=360, cam_z=0.40, cam_x=0.24, cam_y=0.145, arm_base_x=0.275, arm_base_z=0.35)
RIM = dict(height=0.03, front_height=0.015, thickness=0.005, x_min=0.255, x_max=0.375, y_inner=0.11)
SELF = arm_view.body_self_polygons({'fx': FX, 'cx': 320.0, 'cy': 180.0, 'pitch': 0.0, 'cam_pos': (0.24, 0.145, 0.40), 'yaw': 0.0,
                                    'arm_base': (0.275, 0, 0.35), 'pad_px': 6}, 0.75, 0.45, 0.35, RIM)


def detect(name, deck=None):
    img = cv2.imread(os.path.join(os.path.dirname(__file__), 'data', 'payload_reid', name + '.png'))
    assert img is not None
    return detect_payloads(img, CAM, PayloadParams(min_area_px=600), self_polys=SELF, deck_polys=deck)


@pytest.mark.parametrize('name', ['00052.58', '00055.31', '00058.41', '00058.94'])
def test_second_payload_found_while_waiting(name):
    found = detect(name)
    assert len(found) == 1                                   # the empty pedestal in the middle is not a candidate
    x, _, w, _ = found[0]['payload_box']
    assert 500 < x + w / 2 < 560
    assert 0.8 <= found[0]['depth_m'] <= 1.1                 # sim ground truth 0.93 m


@pytest.mark.parametrize('name, centres', [('00004.95', (418, 529)), ('00014.95', (446, 573)), ('00023.88', (548,))])
def test_payloads_found_before_the_pick(name, centres):
    got = sorted(c['payload_box'][0] + c['payload_box'][2] / 2 for c in detect(name))
    assert len(got) == len(centres)
    assert all(abs(g - e) < 15 for g, e in zip(got, centres))


CP = {'fx': FX, 'cx': 320.0, 'cy': 180.0, 'pitch': 0.0, 'cam_pos': (0.24, 0.145, 0.40), 'yaw': 0.0}
STOW = [0.0, 1.309, -1.9199, -1.0472]
PLACE = [1.3397, 1.1937, -1.7295, -1.0472]                  # recorded arm joints at the release on the deck (run7)


def deck_load(seq):
    d = arm_view.DeckLoad(0.75, 0.45, 0.035, 0.12)
    for joints, closed, amps in seq:
        d.update(joints, closed, amps, True)
    return d


def test_deck_latch_fires_only_on_a_release_over_the_deck():
    far = [0.0, 0.4922, -0.7373, -1.0472]                    # recorded pick pose at the pedestal
    assert deck_load([(STOW, True, 0.1), (far, False, 0.1), (far, True, 0.85)]).boxes == []
    assert deck_load([(far, True, 0.85), (far, False, 0.1)]).boxes == []
    assert deck_load([(PLACE, True, 0.1), (PLACE, False, 0.1)]).boxes == []            # closed on nothing
    d = deck_load([(far, True, 0.85), (PLACE, True, 0.85), (PLACE, False, 0.1), (PLACE, True, 0.85), (PLACE, False, 0.1)])
    assert len(d.boxes) == 1
    x0, x1, y0, y1, z0, z1 = d.boxes[0]
    assert abs(0.5 * (x0 + x1) - 0.316) < 0.02 and abs(0.5 * (y0 + y1) - 0.183) < 0.02      # sim: the object rested at (0.316, 0.183)


@pytest.mark.parametrize('name', ['00045.42', '00048.05', '00048.59', '00049.09'])
def test_next_payload_found_past_the_one_on_the_deck(name):
    d = deck_load([(PLACE, True, 0.85), (PLACE, False, 0.1)])
    found = detect(name, [arm_view.box_polygon(CP, *b) for b in d.boxes])
    assert len(found) == 1                                   # neither the object on the deck nor the empty pedestal
    x, _, w, _ = found[0]['payload_box']
    assert 500 < x + w / 2 < 560 and 0.85 <= found[0]['depth_m'] <= 1.1


def test_palette_ignores_hidden_pixels_but_a_narrow_object_stays_foreground():
    from igvc_perception.payload_shape import not_ground_mask
    img = np.full((360, 640, 3), (90, 150, 110), np.uint8)
    img[300:, 300:352] = (40, 40, 40)                        # a pedestal in a narrow visible gap
    hidden = np.zeros((360, 640), dtype=bool)
    hidden[300:, :250] = True
    hidden[300:, 400:] = True
    fg = not_ground_mask(img, PayloadParams(), hidden=hidden)
    assert fg[320:, 305:345].all() and not fg[320:, 260:290].any()


def test_deck_latch_keeps_the_contact_of_the_closure():
    d = arm_view.DeckLoad(0.75, 0.45, 0.035, 0.12)
    d.update(PLACE, True, 0.85, True)
    d.update(PLACE, True, 0.1, True)                        # squeeze relieved before the release
    assert d.update(PLACE, False, 0.1, True)


@pytest.mark.parametrize('name, found', [('00019.72', 1), ('00048.59', 1)])
def test_deck_box_removes_only_what_the_image_shows_in_it(name, found):
    """00019.72: nothing on the deck yet, the payload close ahead lies inside the padded box and must stay. 00048.59: the box is there."""
    d = deck_load([(PLACE, True, 0.85), (PLACE, False, 0.1)])
    img = cv2.imread(os.path.join(os.path.dirname(__file__), 'data', 'payload_reid', name + '.png'))
    polys = [arm_view.box_polygon(CP, *b) for b in d.boxes]
    got = detect_payloads(img, CAM, PayloadParams(min_area_px=600), self_polys=SELF, deck_polys=polys)
    assert len(got) == found
    assert got[0]['depth_m'] < 0.45 if name == '00019.72' else 0.85 <= got[0]['depth_m'] <= 1.1
