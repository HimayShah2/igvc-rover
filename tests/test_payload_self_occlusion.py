"""Own-body occlusion of the payload detector: the deck edge and rim walls hide the pedestal foot of a payload closer than ~1.55 m.
Frames are real simulator captures of the competition arm carry test (640x360, top camera at base_link 0.24 / 0.145 / 0.40, pitch 0).
That is the OLD mount (real camera_y is 0.005 since 2026-12-25): the frame tests stay pinned to it; test_real_mount_* uses robot_geometry.yaml."""
import math
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_perception.arm_view import body_self_polygons, box_polygon, point_in_polygon  # noqa: E402
from igvc_perception.payload_shape import CameraModel, PayloadParams, detect_payloads  # noqa: E402

W, H = 640, 360
FX = (W / 2) / math.tan(1.229 / 2)
CP = {'fx': FX, 'cx': W / 2.0, 'cy': H / 2.0, 'pitch': 0.0, 'cam_pos': (0.24, 0.145, 0.40)}
RIM = dict(height=0.03, front_height=0.015, thickness=0.005, x_min=0.255, x_max=0.375, y_inner=0.11)
DATA = os.path.join(os.path.dirname(__file__), 'data', 'payload_self_occlusion')
FRAMES = ['rim_front_1p6m_a.png', 'rim_front_1p6m_b.png']


def _cam_prm():
    cam = CameraModel(fx=FX, img_w=W, img_h=H, pitch=0.0, cam_z=0.40, cam_x=0.24, cam_y=0.145, arm_base_x=0.275, arm_base_z=0.35)
    prm = PayloadParams(radius_m=0.035, height_m=0.12, base_z_m=0.33, w_range_m=(0.03, 0.14), h_range_m=(0.05, 0.25),
                        ped_max_w_m=0.18, min_area_px=600, ground_thr=16.0, min_score=0.30)
    return cam, prm


def test_rim_lip_rows_of_default_geometry():
    polys = body_self_polygons(CP, 0.75, 0.45, 0.35, RIM)
    assert len(polys) == 5                                       # deck + outer, rear, front wall of the two sides in view (rear walls are behind the camera)
    top = {pl_i: min(y for _, y in pl) for pl_i, pl in enumerate(polys)}
    # the left front wall top (z 0.365, 0.135 m ahead of the camera, 0.035 m below it): row 180 + fx * 0.035 / 0.135 = 297.6
    lip = [pl for pl in polys if 296 <= min(y for _, y in pl) <= 300]
    assert len(lip) == 2                                         # left and right front walls
    row = 180 + FX * 0.035 / 0.135
    assert abs(min(y for _, y in lip[0]) - row) < 1.5
    assert point_in_polygon(200, 320, lip[0]) and not point_in_polygon(200, 290, lip[0])
    # deck front edge (z 0.35): row 180 + fx * 0.05 / 0.135 = 348
    assert abs(min(y for _, y in polys[0]) - (180 + FX * 0.05 / 0.135)) < 1.5 or top[0] < 350


def test_real_mount_rim_and_deck_rows_are_plausible():
    """The mount in robot_geometry.yaml (centred camera), not the fixture: the rows follow from camera_z / camera_x. All rim walls project
    OUTSIDE the image columns (the lips start at |y| = deck_rim_y_inner, past the view at that depth): only the deck front edge is in view."""
    from igvc_planning.grasp_plan import geo
    cx, cy, cz = geo('camera_x', 0.24), geo('camera_y', 0.005), geo('camera_z', 0.40)
    assert abs(cy) < 0.02
    rim = {k: geo('deck_rim_' + k, v) for k, v in RIM.items()}
    deck_z, hl, hw = geo('arm_base_z', 0.35), geo('chassis_length', 0.75) / 2, geo('chassis_width', 0.45) / 2
    polys = body_self_polygons(dict(CP, cam_pos=(cx, cy, cz)), 2 * hl, 2 * hw, deck_z, rim)
    assert len(polys) == 5
    lip_row = 180 + FX * (cz - deck_z - rim['front_height']) / (rim['x_max'] - cx)     # top of the front wall, far edge
    lips = [pl for pl in polys if abs(min(v for _, v in pl) - lip_row) < 1.5]
    assert len(lips) == 2 and 180 < lip_row < H
    for pl in polys[1:]:                                                                # no rim wall overlaps the columns 0..W
        assert max(u for u, _ in pl) < 0 or min(u for u, _ in pl) > W
    deck_row = 180 + FX * (cz - deck_z) / (hl - cx)                                     # deck front edge
    assert abs(min(v for _, v in polys[0]) - deck_row) < 1.5 and lip_row < deck_row < H


def test_box_behind_camera_is_dropped_and_clipped_box_is_finite():
    assert box_polygon(CP, -1.0, -0.5, -0.1, 0.1, 0.0, 0.3) is None
    pl = box_polygon(CP, -0.375, 0.375, -0.225, 0.225, 0.0, 0.35)    # camera is above the middle of it: part behind the near plane
    assert pl and all(abs(v) <= 20000 for p in pl for v in p)


@pytest.mark.parametrize('name', FRAMES)
def test_frame_without_self_mask_is_unchanged_empty(name):
    cam, prm = _cam_prm()
    bgr = cv2.imread(os.path.join(DATA, name))
    assert bgr is not None and bgr.shape[:2] == (H, W)
    assert detect_payloads(bgr, cam, prm) == []
    assert detect_payloads(bgr, cam, prm, self_polys=None) == []


@pytest.mark.parametrize('name', FRAMES)
def test_frame_with_self_mask_finds_the_payload(name):
    cam, prm = _cam_prm()
    bgr = cv2.imread(os.path.join(DATA, name))
    polys = body_self_polygons(CP, 0.75, 0.45, 0.35, RIM)
    c = detect_payloads(bgr, cam, prm, self_polys=polys)
    assert len(c) == 1
    assert 1.4 <= c[0]['depth_m'] <= 1.9 and c[0]['score'] > 0.5


def test_no_self_input_is_bit_identical_on_a_synthetic_frame():
    cam, prm = _cam_prm()
    rng = np.random.default_rng(3)
    img = np.full((H, W, 3), (90, 120, 100), np.uint8)
    img[150:200, 300:330] = (30, 30, 200)
    img = np.clip(img.astype(int) + rng.integers(-3, 4, img.shape), 0, 255).astype(np.uint8)
    a = detect_payloads(img, cam, prm)
    b = detect_payloads(img, cam, prm, self_polys=None)
    assert a == b


def test_station_yaw_from_route_description():
    from igvc_planning.task_state_machine_node import TaskStateMachineNode
    n = object.__new__(TaskStateMachineNode)
    n.current_waypoint_idx = 1
    n.waypoints = [(0.0, 0.0, 'CP: start'), (5.0, 0.0, 'CP: Payload Station yaw=0'), (9.0, 0.0, 'finish')]
    assert n._station_yaw() == 0.0
    n.waypoints[1] = (5.0, 0.0, 'CP: Payload Station yaw=-90')
    assert n._station_yaw() == pytest.approx(-math.pi / 2)
    n.waypoints[1] = (5.0, 0.0, 'CP5: Payload Station (pick bay, rover heading WEST, payload at x=35)')
    assert n._station_yaw() == pytest.approx(math.pi)
    n.waypoints = []
    assert n._station_yaw() == pytest.approx(math.pi)
