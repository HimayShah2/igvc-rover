"""Downward front camera (camera_down_*, 2026-12-07): the projection model, the planner's view test and the lane estimator on its geometry."""
import math
import os
import sys

import numpy as np
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'tests'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_perception', 'igvc_perception'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_description'))
from lane_geometry import GroundProjector  # noqa: E402
from igvc_description.geometry import camera_ground_view  # noqa: E402

with open(os.path.join(ROOT, 'src', 'igvc_description', 'config', 'robot_geometry.yaml')) as f:
    G = yaml.safe_load(f)['robot_geometry']


def projector():
    return GroundProjector(width=G['camera_down_width_px'], height=G['camera_down_height_px'], hfov=G['camera_down_hfov'],
                           cam_x=G['camera_down_x'], cam_y=G['camera_down_y'], cam_z=G['camera_down_z'], pitch=G['camera_down_pitch'])


def test_known_ground_point_projects_to_the_right_pixel_and_back():
    p = projector()
    # a point straight ahead on the optical axis: ground distance = z / tan(pitch) from the camera
    x_axis = G['camera_down_x'] + G['camera_down_z'] / math.tan(G['camera_down_pitch'])
    u, v, ok = p.ground_to_pixel(x_axis, G['camera_down_y'])
    assert bool(ok) and abs(float(u) - G['camera_down_width_px'] / 2) < 1e-6 and abs(float(v) - G['camera_down_height_px'] / 2) < 1e-6
    cx = G['camera_down_x']     # points inside the REAL view (owner 2026-12-25: camera points straight down, 0.39 m high: ground x about cx +-0.16, y +-0.33)
    for x, y in [(cx + 0.10, 0.0), (cx + 0.05, 0.15), (cx - 0.08, -0.20), (cx + 0.12, 0.25), (cx, -0.10)]:
        u, v, ok = p.ground_to_pixel(x, y)
        assert bool(ok), (x, y)
        gx, gy = p.pixel_to_ground(float(u), float(v))
        assert abs(gx - x) < 1e-6 and abs(gy - y) < 1e-6
    # left (+y) is the smaller u; farther ground is higher (smaller v)
    ul, _, _ = p.ground_to_pixel(cx + 0.05, 0.15); ur, _, _ = p.ground_to_pixel(cx + 0.05, -0.15)
    _, vn, _ = p.ground_to_pixel(cx - 0.10, 0.0); _, vf, _ = p.ground_to_pixel(cx + 0.10, 0.0)
    assert ul < ur and vf < vn


def test_view_footprint_matches_the_projector_and_sees_the_blind_zone_of_the_main_camera():
    p = projector()
    xs, ys = np.meshgrid(np.linspace(0.2, 3.0, 57), np.linspace(-1.5, 1.5, 61))
    inside = camera_ground_view(xs, ys, G['camera_down_x'], G['camera_down_y'], G['camera_down_z'], G['camera_down_pitch'],
                                G['camera_down_hfov'], G['camera_down_width_px'], G['camera_down_height_px'])
    _, _, ok = p.ground_to_pixel(xs, ys)
    assert np.array_equal(inside, ok)
    # the main camera sees nothing nearer than about 1 m; the down camera sees the ground just in front of the box front (x 0.24) on the centre line
    for x in (0.28, 0.32, 0.36):
        assert bool(camera_ground_view(x, 0.0, G['camera_down_x'], G['camera_down_y'], G['camera_down_z'], G['camera_down_pitch'],
                                       G['camera_down_hfov'], G['camera_down_width_px'], G['camera_down_height_px']))
    # nothing behind the camera, and the margin shrinks the footprint
    assert not bool(camera_ground_view(0.1, 0.0, 0.4, 0.0, 0.30, 0.611, 1.4, 640, 360))   # property of the function: a forward-tilted camera
    full = camera_ground_view(xs, ys, 0.4, 0.0, 0.30, 0.611, 1.4, 640, 360).sum()
    small = camera_ground_view(xs, ys, 0.4, 0.0, 0.30, 0.611, 1.4, 640, 360, 20.0).sum()
    assert 0 < small < full


def test_lane_estimator_reads_the_single_visible_tape_with_the_down_camera_geometry():
    """Rover 0.3-0.4 m off the centre: one tape is inside the +-0.75 m wide view. With the down-mode estimator settings (assumed lane width 1.76 m,
    shorter minimum lengths) the offset comes out within 0.12 m and the heading within 0.06 rad. (A centred rover sees both tapes only at the far end
    of the view: that case is NOT asserted, a short pair at the view border reads poorly; see docs/bringup/BRINGUP_GUIDE.md 4.4a.)"""
    import pytest
    pytest.importorskip('cv2')
    from lane_estimator import LaneEstimator
    from lane_synth import GROUNDS, TAPES, render
    p = projector()
    p.make_bev(x_min=0.55, x_max=2.1)
    down = dict(assumed_width=1.76, min_len_m=0.30, stripe_min_len_m=0.20, single_min_len=0.50, full_len=0.80)
    for lat, hdg in ((0.3, 0.0), (0.4, 0.0), (-0.4, 0.0), (-0.3, 0.0)):
        img = render(p, GROUNDS['green'], tapes=(TAPES['white'], TAPES['white']), lat=lat, hdg=hdg)
        o = LaneEstimator(p, x_max=2.1, max_dir=0.7, **down).estimate(img, None, None)
        assert o['conf'] > 0.3, (lat, hdg, o['conf'])
        assert abs(o['lat'] - lat) < 0.12 and abs(o['hdg'] - hdg) < 0.06, (lat, hdg, o['lat'], o['hdg'])


# ------------------------------------------------------------------ topic wiring: one job per camera
def _wiring(args):
    """Start lane_estimator_node and camera_node with the given parameter overrides; return {node: set(image topics it subscribes to)} and camera_node's pubs."""
    import pytest
    rclpy = pytest.importorskip('rclpy')
    os.environ['ROS_DOMAIN_ID'] = '97'
    from igvc_perception.lane_estimator_node import LaneEstimatorNode
    from igvc_perception.camera_node import CameraPerceptionNode
    if rclpy.ok():          # another test left the default context initialised
        rclpy.shutdown()
    rclpy.init(args=['--ros-args'] + args)
    try:
        nodes = {'lane': LaneEstimatorNode(), 'cam': CameraPerceptionNode()}
        out = {}
        for k, n in nodes.items():
            out[k] = {t for t in ('/camera/image_raw', '/camera_down/image_raw') for i in n.get_subscriptions_info_by_topic(t)
                      if i.node_name == n.get_name()}
            out[k + '_pub'] = {t for t in ('/lane_offset',) for i in n.get_publishers_info_by_topic(t) if i.node_name == n.get_name()}
        for n in nodes.values():
            n.destroy_node()
        return out
    finally:
        rclpy.shutdown()


def test_topic_wiring_down_camera_true_one_job_per_camera():
    w = _wiring(['-p', 'down_camera:=true', '-p', 'lane_enabled:=false'])
    assert w['lane'] == {'/camera_down/image_raw'}          # lane / tape: bottom camera only
    assert w['cam'] == {'/camera/image_raw'}                # signs, light, QR: top camera only
    assert w['cam_pub'] == set()                            # camera_node publishes no /lane_offset


def test_topic_wiring_down_camera_false_unchanged():
    w = _wiring([])
    assert w['lane'] == {'/camera/image_raw'}
    assert w['cam'] == {'/camera/image_raw'}
    assert w['cam_pub'] == {'/lane_offset'}


def test_launch_files_tie_the_flags_together():
    sim = open(os.path.join(ROOT, 'src/igvc_simulation/launch/simulation.launch.py')).read()
    sen = open(os.path.join(ROOT, 'src/igvc_bringup/launch/sensors.launch.py')).read()
    for text in (sim, sen):
        assert "'lane_enabled'" in text and "LaunchConfiguration('down_camera')" in text
    assert "'down_camera': down_on" in sim and "'tape_view_down': down_on" in sim
    har = open(os.path.join(ROOT, 'tools/validation/robust/harness.py')).read()
    assert "'camera_node': ['lane_enabled:=false']" in har
