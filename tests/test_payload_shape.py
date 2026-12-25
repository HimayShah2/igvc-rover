"""Colour-agnostic payload detector (igvc_perception.payload_shape): synthetic scenes projected with the camera model, no ROS, no sim.
Scene: rover camera 0.40 m high, pitch 0.08 rad, fx 350.5, 640x480; green ground, grey sky; payload = 7 cm x 12 cm cylinder on a
0.33 m pedestal (10 cm dark cylinder), as in the Gazebo arena."""
import math
import os
import sys
import time

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
from igvc_perception.payload_shape import CameraModel, PayloadParams, detect_payloads  # noqa: E402

W, H, FX, PITCH, CAM_Z, CAM_X = 640, 480, 350.5, 0.08, 0.40, 0.325
CAM = CameraModel(fx=FX, img_w=W, img_h=H, pitch=PITCH, cam_z=CAM_Z, cam_x=CAM_X)
GROUND = (50, 140, 60)      # BGR green
SKY = (200, 190, 180)
sp, cp = math.sin(PITCH), math.cos(PITCH)


def proj(X, Y, drop):
    """Point X ahead, Y left, drop below the camera -> pixel (u, v)."""
    d = X * cp + drop * sp
    return W / 2.0 - FX * Y / d, H / 2.0 + FX * (-X * sp + drop * cp) / d


def blank(ground=GROUND):
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = ground
    v_hor = int(round(H / 2.0 - FX * math.tan(PITCH)))
    img[:v_hor] = SKY
    return img


def poly_ground(img, pts_xy, colour):
    """Filled polygon on the ground from (X, Y) points."""
    pp = np.array([proj(X, Y, CAM_Z) for X, Y in pts_xy], np.float32)
    cv2.fillPoly(img, [np.round(pp).astype(np.int32)], colour)


def tape(img, x0, y0, x1, y1, width=0.05, colour=(0, 0, 220)):
    n = np.array([-(y1 - y0), x1 - x0], float)
    n = n / np.linalg.norm(n) * width / 2
    poly_ground(img, [(x0 - n[0], y0 - n[1]), (x1 - n[0], y1 - n[1]), (x1 + n[0], y1 + n[1]), (x0 + n[0], y0 + n[1])], colour)


def cylinder(img, X, Y, r, drop_bottom, drop_top, colour):
    """Vertical cylinder, axis at (X, Y): silhouette between its tangent edges, rows from its near side."""
    ul, _ = proj(X, Y + r, 0.0)
    ur, _ = proj(X, Y - r, 0.0)
    _, vb = proj(X - r, Y, drop_bottom)
    _, vt = proj(X - r, Y, drop_top)
    x0, x1, y0, y1 = int(round(ul)), int(round(ur)), int(round(vt)), int(round(vb))
    sh = np.linspace(-14, 14, max(2, x1 - x0))[None, :, None]            # horizontal shading like a round body
    row = np.clip(np.array(colour, float)[None, None, :] + sh, 0, 255)[0].astype(np.uint8)
    for yy in range(y0, y1):
        img[yy, x0:x1] = row[:x1 - x0]


def payload_on_pedestal(img, X, Y, colour, ped=(50, 50, 50), r=0.035):
    cylinder(img, X, Y, 0.05, CAM_Z, CAM_Z - 0.33, ped)                  # pedestal: ground up to 0.33 m
    cylinder(img, X, Y, r, CAM_Z - 0.33, CAM_Z - 0.45, colour)           # payload 0.33 .. 0.45 m


def noisy(img, seed=1, sigma=3.0):
    rng = np.random.default_rng(seed)
    out = img.astype(np.float32) + rng.normal(0, sigma, img.shape)
    return np.clip(out, 0, 255).astype(np.uint8)


def truth(X, Y):
    return (CAM_X + X, Y)           # arm_base at the base_link origin in these tests


def detect(img, **kw):
    return detect_payloads(img, CAM, PayloadParams(), **kw)


@pytest.mark.parametrize('name,colour', [('blue', (220, 60, 30)), ('green', (60, 255, 80)), ('red', (30, 30, 220)),
                                         ('grey', (150, 150, 150)), ('white', (240, 240, 240)), ('black', (15, 15, 15))])
def test_payload_any_colour_found_at_right_place(name, colour):
    img = blank()
    payload_on_pedestal(img, 2.0, 0.20, colour)
    res = detect(noisy(img))
    assert len(res) == 1, [(r['box'], r['score']) for r in res]
    tx, ty = truth(2.0, 0.20)
    px, py, pz = res[0]['pos']
    assert abs(px - tx) < 0.05 and abs(py - ty) < 0.03, (res[0]['pos'], (tx, ty))
    assert abs(pz - (0.33 + 0.06)) < 1e-6
    assert abs(res[0]['w_m'] - 0.07) < 0.025 and abs(res[0]['h_m'] - 0.12) < 0.035


@pytest.mark.parametrize('X', [0.9, 1.5, 3.0])
def test_payload_at_several_ranges(X):
    img = blank()
    payload_on_pedestal(img, X, -0.15, (30, 30, 220))
    res = detect(noisy(img))
    assert len(res) == 1
    tx, ty = truth(X, -0.15)
    assert abs(res[0]['pos'][0] - tx) < 0.04 + 0.03 * X and abs(res[0]['pos'][1] - ty) < 0.03 + 0.01 * X


def test_payload_same_colour_as_its_pedestal_still_found():
    img = blank()
    payload_on_pedestal(img, 2.0, 0.0, (50, 50, 50), ped=(50, 50, 50))     # one dark column: the cut row comes from geometry
    res = detect(noisy(img))
    assert len(res) == 1
    assert abs(res[0]['pos'][0] - truth(2.0, 0.0)[0]) < 0.06


def test_red_tape_alone_gives_nothing():
    img = blank()
    for yl in (-0.88, 0.88):                                  # two lane lines, a cross tape, a short dash, a diagonal
        tape(img, 0.5, yl, 6.0, yl)
    tape(img, 2.5, -0.9, 2.5, 0.9)
    tape(img, 1.2, -0.2, 1.5, 0.2, 0.08)
    tape(img, 1.0, 0.3, 4.0, 0.9)
    assert detect(noisy(img)) == []


def test_red_tape_next_to_non_red_payload():
    img = blank()
    for yl in (-0.88, 0.88):
        tape(img, 0.5, yl, 6.0, yl)
    payload_on_pedestal(img, 2.0, 0.1, (220, 60, 30))
    res = detect(noisy(img))
    assert len(res) == 1 and abs(res[0]['pos'][1] - 0.1) < 0.03


def test_red_payload_with_red_tape_beside_and_in_front():
    img = blank()
    tape(img, 0.5, 0.3, 6.0, 0.3, 0.08)                       # tape lane 30 cm beside the red payload
    tape(img, 1.4, -1.0, 1.4, 1.0, 0.08)                      # cross tape in front of the pedestal foot
    payload_on_pedestal(img, 2.0, 0.0, (30, 30, 220))
    res = detect(noisy(img))
    assert len(res) == 1 and abs(res[0]['pos'][1]) < 0.03


@pytest.mark.xfail(strict=False, reason='KNOWN LIMIT: tape that touches the pedestal in the image merges with it (foot and width are lost)')
def test_tape_touching_the_pedestal_in_the_image_is_a_known_limit():
    img = blank()
    tape(img, 0.5, 0.0, 6.0, 0.0, 0.08)
    payload_on_pedestal(img, 2.0, 0.0, (30, 30, 220))
    res = detect(noisy(img))
    assert len(res) == 1 and abs(res[0]['pos'][1]) < 0.03


def test_barrel_and_cone_rejected():
    img = blank()
    cylinder(img, 3.0, 0.5, 0.25, CAM_Z, CAM_Z - 0.9, (0, 120, 255))      # barrel 0.5 m x 0.9 m on the ground
    for k in range(10):                                                    # cone on the ground: stack of shrinking slabs
        r = 0.12 * (1 - k / 10.0)
        cylinder(img, 2.0, -0.6, max(r, 0.01), CAM_Z - 0.05 * k, CAM_Z - 0.05 * (k + 1), (0, 140, 255))
    assert detect(noisy(img)) == []


def test_crate_and_signpost_rejected():
    img = blank()
    cylinder(img, 2.5, 0.0, 0.2, CAM_Z, CAM_Z - 0.4, (60, 90, 140))       # crate-like block
    cylinder(img, 3.5, -0.8, 0.02, CAM_Z, CAM_Z - 1.2, (200, 200, 200))   # thin post
    assert detect(noisy(img)) == []


def test_carpet_lane_no_false_detection_and_payload_on_it_found():
    img = blank()
    poly_ground(img, [(0.6, -0.88), (6.5, -0.88), (6.5, 0.88), (0.6, 0.88)], (90, 110, 150))    # brown carpet path, no tape
    assert detect(noisy(img)) == []
    payload_on_pedestal(img, 2.2, 0.1, (220, 60, 30))
    res = detect(noisy(img))
    assert len(res) == 1 and abs(res[0]['pos'][1] - 0.1) < 0.03


def test_two_payloads_both_returned_best_first():
    img = blank()
    payload_on_pedestal(img, 1.8, 0.5, (220, 60, 30))
    payload_on_pedestal(img, 2.6, -0.4, (40, 200, 230))
    res = detect(noisy(img))
    assert len(res) == 2
    assert sorted(round(r['pos'][1], 1) for r in res) == [-0.4, 0.5]
    assert res[0]['score'] >= res[1]['score']


def test_arm_polygon_excludes_candidate():
    img = blank()
    payload_on_pedestal(img, 2.0, 0.0, (30, 30, 220))
    u0, v0 = proj(2.0, 0.3, CAM_Z - 0.5)
    u1, v1 = proj(2.0, -0.3, CAM_Z + 0.1)
    poly = [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    assert detect(noisy(img), exclude_polys=[poly]) == []
    assert len(detect(noisy(img))) == 1


def test_roi_search_and_full_box_cover_pedestal():
    img = blank()
    payload_on_pedestal(img, 1.5, 0.1, (30, 30, 220))
    full = detect(noisy(img))
    assert len(full) == 1
    x, y, w, h = full[0]['full_box']
    assert h > full[0]['box'][3] * 2                          # the full box reaches down the pedestal
    m = 80
    roi = (max(0, x - m), max(0, y - m), min(W, x + w + m), min(H, y + h + m))
    res = detect(noisy(img), roi=roi)
    assert len(res) == 1 and abs(res[0]['pos'][0] - full[0]['pos'][0]) < 0.03


def test_colour_prior_is_optional_and_weak():
    img = blank()
    payload_on_pedestal(img, 2.0, 0.0, (220, 60, 30))          # blue
    base = detect(noisy(img))
    red_prior = detect_payloads(noisy(img), CAM, PayloadParams(hue_ranges=(0, 8, 170, 179), colour_weight=0.4))
    assert len(base) == 1                                      # colour not needed
    assert len(red_prior) == 1 and red_prior[0]['score'] < base[0]['score']


def test_runtime_per_frame_is_small():
    img = noisy(blank())
    payload_on_pedestal(img, 2.0, 0.0, (30, 30, 220))
    t0 = time.perf_counter()
    for _ in range(5):
        detect(img)
    per = (time.perf_counter() - t0) / 5
    print(f'payload_shape: {1000 * per:.1f} ms per 640x480 frame (this PC)')
    assert per < 0.25


def test_cast_shadow_on_ground_does_not_pull_the_range_in():
    """Sun in front of the camera: the shadow of the pedestal sweeps sideways and towards the camera from its foot and is joined to it.
    It is a darker copy of the ground hue; the range must still come from the pedestal foot (was 0.2 m too near at 1.2 m)."""
    img = blank()
    payload_on_pedestal(img, 1.5, 0.0, (30, 30, 220))
    shadow = (int(GROUND[0] * 0.6), int(GROUND[1] * 0.6), int(GROUND[2] * 0.6))
    poly_ground(img, [(1.55, 0.05), (1.55, -0.05), (1.25, -0.30), (1.25, -0.15)], shadow)
    redo = img.copy()
    payload_on_pedestal(redo, 1.5, 0.0, (30, 30, 220))          # pedestal and payload stay on top of the shadow
    res = detect(noisy(redo))
    assert len(res) == 1
    assert abs(res[0]['pos'][0] - truth(1.5, 0.0)[0]) < 0.06, res[0]['pos']


# ---------------------------------------------------------------------------------------------------------- multicolour objects
def striped_payload(img, X, Y, colours, r=0.035, ped=(50, 50, 50)):
    """Payload 0.33 .. 0.45 m cut into equal horizontal bands of the given colours (bottom band first)."""
    cylinder(img, X, Y, 0.05, CAM_Z, CAM_Z - 0.33, ped)
    n = len(colours)
    for k, c in enumerate(colours):
        cylinder(img, X, Y, r, CAM_Z - 0.33 - 0.12 * k / n, CAM_Z - 0.33 - 0.12 * (k + 1) / n, c)


def _check(res, objs, tol=0.05):
    assert len(res) == len(objs), [(r['box'], r['pos'], r['score']) for r in res]
    for (X, Y) in objs:
        tx, ty = truth(X, Y)
        assert any(abs(r['pos'][0] - tx) < tol + 0.03 * X and abs(r['pos'][1] - ty) < 0.04 for r in res), (res, (tx, ty))


def test_two_colour_striped_payload_is_one_object():
    img = blank()
    striped_payload(img, 1.6, 0.0, [(30, 30, 220), (220, 60, 30)])
    _check(detect(noisy(img)), [(1.6, 0.0)])


@pytest.mark.parametrize('ground', [GROUND, (130, 120, 110)], ids=['grass', 'carpet'])
def test_payload_with_a_band_in_the_ground_colour_is_one_object(ground):
    img = blank(ground)
    striped_payload(img, 1.6, 0.0, [(30, 30, 220), ground, (30, 30, 220)])
    _check(detect(noisy(img)), [(1.6, 0.0)])


def test_payload_with_a_dark_band_in_the_ground_hue_is_one_object():
    img = blank()
    dark = tuple(int(c * 0.5) for c in GROUND)
    striped_payload(img, 1.6, 0.0, [(30, 30, 220), dark, (30, 30, 220)])
    _check(detect(noisy(img)), [(1.6, 0.0)])


def test_two_touching_objects_of_different_colours_are_two_objects():
    img = blank()
    payload_on_pedestal(img, 1.6, 0.05, (30, 30, 220))
    payload_on_pedestal(img, 1.6, -0.05, (220, 60, 30))
    _check(detect(noisy(img)), [(1.6, 0.05), (1.6, -0.05)])


def test_three_objects_of_three_colours():
    img = blank()
    for Y, c in ((0.30, (30, 30, 220)), (0.0, (60, 200, 230)), (-0.30, (220, 60, 30))):
        payload_on_pedestal(img, 1.8, Y, c)
    _check(detect(noisy(img)), [(1.8, 0.30), (1.8, 0.0), (1.8, -0.30)])


def test_payload_joined_to_a_long_line_that_reaches_the_image_border_is_still_found():
    """S4b 2 objects (2026-12-02): a white ground line ran from the image border to the pedestal, so the component touched the border and the
    whole object was dropped as 'cut off' at 1.05 m. The payload part itself is whole: it must be found."""
    img = blank()
    payload_on_pedestal(img, 1.0, 0.30, (30, 30, 220), r=0.03)
    u, v = proj(1.0, 0.30, CAM_Z - 0.10)
    img[int(v) - 2:int(v) + 3, 0:int(u)] = (240, 240, 240)
    res = detect(noisy(img))
    assert len(res) == 1, [(r['box'], r['score']) for r in res]
    tx, ty = truth(1.0, 0.30)
    assert abs(res[0]['pos'][0] - tx) < 0.08 and abs(res[0]['pos'][1] - ty) < 0.04



def test_real_frame_second_box_with_lane_tape_touching_the_pedestal():
    """Real Gazebo frame (S4b '2 objects, from the west', rover 1.0 m from the second box): a lane tape line touches the pedestal foot and
    joined it to the whole ground-line network, so the 3x3 opening found nothing for 30 s. The 5x5 retry finds the box."""
    img = cv2.imread(os.path.join(os.path.dirname(__file__), 'data', 's4b_second_box_tape_touching_pedestal.png'))
    cam = CameraModel(fx=350.5, img_w=640, img_h=480, pitch=0.08, cam_z=0.40, cam_x=0.325, arm_base_x=0.275, arm_base_z=0.35)
    res = detect_payloads(img, cam, PayloadParams(min_area_px=600))
    assert len(res) == 1
    assert 0.06 < res[0]['w_m'] < 0.10 and 0.09 < res[0]['h_m'] < 0.13 and 0.6 < res[0]['depth_m'] < 1.2


def test_camera_off_centre_projects_back_to_the_true_lateral_offset():
    """Fixture: the OLD mount, camera_y = 0.145 m LEFT of base_link (real camera_y is 0.005 since 2026-12-25). The detector must add that mount
    offset: a payload 0.10 m right of the camera axis is 0.045 m LEFT of the rover centreline (comp_arm_carry run 2026-12-23: without
    it the target landed on the centreline and the grab closed on air 0.143 m beside the object)."""
    cam_y = 0.145
    cam = CameraModel(fx=FX, img_w=W, img_h=H, pitch=PITCH, cam_z=CAM_Z, cam_x=CAM_X, cam_y=cam_y, arm_base_x=0.275)
    img = blank()
    payload_on_pedestal(img, 1.2, -0.10, (30, 30, 220))     # scene in CAMERA coordinates: 1.2 m ahead, 0.10 m right of the camera
    res = detect_payloads(noisy(img), cam, PayloadParams())
    assert len(res) == 1
    px, py, _ = res[0]['pos']
    assert abs(py - (cam_y - 0.10)) < 0.02, py                 # base_link / arm frame: +0.045 m
    assert abs(px - (CAM_X + 1.2 - 0.275)) < 0.05, px


def test_camera_yaw_rotates_the_bearing():
    cam = CameraModel(fx=FX, img_w=W, img_h=H, pitch=PITCH, cam_z=CAM_Z, cam_x=CAM_X, cam_yaw=0.1)
    img = blank()
    payload_on_pedestal(img, 1.5, 0.0, (30, 30, 220))       # on the optical axis of a camera turned 0.1 rad left
    px, py, _ = detect_payloads(noisy(img), cam, PayloadParams())[0]['pos']
    assert abs(math.atan2(py, px - CAM_X) - 0.1) < 0.02
