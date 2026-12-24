"""Re-find after the first pick (recorded sim frames, tests/data/payload_reid): a thin taped ground line behind the pedestals joined them, the deck
rim and the image border into one component that was dropped as cut off."""
import math
import os
import sys

import pytest

cv2 = pytest.importorskip('cv2')
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
from igvc_perception import arm_view  # noqa: E402
from igvc_perception.payload_shape import CameraModel, PayloadParams, detect_payloads  # noqa: E402

FX = 320.0 / math.tan(1.229 / 2.0)
CAM = CameraModel(fx=FX, img_w=640, img_h=360, cam_z=0.40, cam_x=0.24, cam_y=0.145, arm_base_x=0.275, arm_base_z=0.35)
RIM = dict(height=0.03, front_height=0.015, thickness=0.005, x_min=0.255, x_max=0.375, y_inner=0.11)
SELF = arm_view.body_self_polygons({'fx': FX, 'cx': 320.0, 'cy': 180.0, 'pitch': 0.0, 'cam_pos': (0.24, 0.145, 0.40), 'yaw': 0.0,
                                    'arm_base': (0.275, 0, 0.35), 'pad_px': 6}, 0.75, 0.45, 0.35, RIM)


def detect(name):
    img = cv2.imread(os.path.join(os.path.dirname(__file__), 'data', 'payload_reid', name + '.png'))
    assert img is not None
    return detect_payloads(img, CAM, PayloadParams(min_area_px=600), self_polys=SELF)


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
