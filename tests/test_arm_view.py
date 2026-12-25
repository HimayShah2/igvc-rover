"""Arm position in the camera image: mask clipping, rectangle overlap, payload visibility prediction. No ROS, no Gazebo."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
from igvc_perception.arm_view import (arm_mask_polygon, point_in_polygon, project_base_point, rect_touches_polys, payload_visibility)

CAM = {'fx': 350.5, 'cx': 320.0, 'cy': 240.0, 'pitch': 0.08, 'cam_pos': (0.325, 0.0, 0.40), 'arm_base': (0.275, 0.0, 0.35), 'pad_px': 15}
ZERO = [0.0, 0.0, 0.0, 0.0]
STOW = [0.0, math.radians(75.0), math.radians(-110.0), math.radians(35.0)]
W, H = 640, 480


def test_upper_arm_clipped_not_dropped():
    # zero pose: the shoulder is 5 cm behind the camera plane, so the upper arm used to be skipped; now its visible part is masked
    polys = arm_mask_polygon(ZERO, CAM)
    assert len(polys) >= 3
    assert any(point_in_polygon(320, 60, p) for p in polys)         # upper arm / elbow region near the top centre
    assert any(point_in_polygon(320, 125, p) for p in polys)        # forearm end / gripper


def test_stowed_arm_is_above_the_payload_rows():
    polys = arm_mask_polygon(STOW, CAM)
    for rng in (0.6, 1.0, 2.0, 4.0):                                  # payload on its pedestal, straight ahead
        for z in (0.33, 0.45):
            u, v, _ = project_base_point((rng, 0.0, z), CAM)
            assert not any(point_in_polygon(u, v, p) for p in polys), (rng, z)


def test_rect_touches_polys():
    sq = [(100, 100), (200, 100), (200, 200), (100, 200)]
    assert rect_touches_polys((150, 150, 10, 10), [sq])               # inside
    assert rect_touches_polys((50, 50, 400, 400), [sq])               # polygon inside the rectangle
    assert rect_touches_polys((190, 190, 40, 40), [sq])               # corner overlap
    assert rect_touches_polys((90, 140, 150, 10), [sq])               # crossing edges only
    assert not rect_touches_polys((300, 300, 10, 10), [sq])
    assert rect_touches_polys((205, 150, 10, 10), [sq], margin_px=6)  # within the margin
    assert not rect_touches_polys((205, 150, 10, 10), [sq], margin_px=2)


def test_visibility_visible_occluded_out_of_view():
    # stowed arm, payload 1.2 m ahead of the arm base: visible
    assert payload_visibility((1.2, 0.0), STOW, CAM, W, H, 0.33, 0.12, 0.035)[0] == 'visible'
    # arm pointing forward and down (shoulder -0.5 rad): it fills the camera view where the payload is: hidden by the arm
    st, hid, _ = payload_visibility((0.8, 0.0), [0.0, -0.5, 0.0, 0.0], CAM, W, H, 0.33, 0.12, 0.035)
    assert st == 'occluded' and hid >= 0.9
    # the same payload with the arm stowed is visible
    assert payload_visibility((0.8, 0.0), STOW, CAM, W, H, 0.33, 0.12, 0.035)[0] == 'visible' 
    # payload far to the side: outside the image
    assert payload_visibility((1.0, 3.0), STOW, CAM, W, H, 0.33, 0.12, 0.035)[0] == 'out_of_view'
    # payload behind the camera
    assert payload_visibility((-0.3, 0.0), STOW, CAM, W, H, 0.33, 0.12, 0.035)[0] == 'out_of_view'
    # no joint data: no occlusion claim
    assert payload_visibility((1.2, 0.0), None, CAM, W, H, 0.33, 0.12, 0.035)[0] == 'visible'


def test_payload_visible_at_grasp_distance_with_stowed_arm():
    # the payload at its grasp position (0.25 m ahead of the arm base) stays in the image and clear of the stowed arm
    st, hidden, inside = payload_visibility((0.525, 0.0), STOW, CAM, W, H, 0.33, 0.12, 0.035)
    assert st == 'visible' and inside >= 0.5, (st, hidden, inside)


def test_projection_uses_the_camera_y_offset():
    """A point straight ahead of an off-centre camera (cam_pos y = 0.145) projects to the image centre column."""
    from igvc_perception.arm_view import project_base_point
    cam = {'fx': 300.0, 'cx': 320.0, 'cy': 180.0, 'pitch': 0.0, 'cam_pos': (0.24, 0.145, 0.40)}
    u, v, d = project_base_point((1.24, 0.145, 0.40), cam)
    assert abs(u - 320.0) < 1e-9 and abs(d - 1.0) < 1e-9
    u2, _, _ = project_base_point((1.24, 0.0, 0.40), cam)      # the rover centreline is to the RIGHT of this camera
    assert u2 > 320.0
