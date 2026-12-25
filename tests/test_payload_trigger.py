"""Triggered payload tracking: trigger function, idle-scale range, arm mask, IDLE/ARMED mode switch."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_perception.camera_node import (arm_mask_polygon, point_in_polygon, payload_mode, arm_is_stowed, ARM_STOWED,
                                         CameraPerceptionNode)
from igvc_planning.task_state_machine_node import payload_trigger

W, N, RNG, TR, SR = 1.5, 3, 1.8, 2.5, 2.0


def trig(hits, now=10.0, rng=RNG, dist=1.0):
    return payload_trigger(hits, now, W, N, rng, TR, dist, SR)


def test_trigger_fires_on_enough_hits():
    assert trig([9.0, 9.3, 9.9])
    assert trig([8.0, 9.1, 9.3, 9.9, 10.0])


def test_trigger_not_with_too_few_or_old_hits():
    assert not trig([9.5, 9.9])
    assert not trig([7.0, 8.0, 9.9])          # only one inside the 1.5 s window
    assert not trig([])


def test_trigger_not_too_far_or_away_from_station():
    hits = [9.2, 9.5, 9.9]
    assert not trig(hits, rng=2.6)
    assert trig(hits, rng=2.5)
    assert not trig(hits, dist=2.1)
    assert not trig(hits, rng=None)


def make_node(**params):
    import rclpy
    from rclpy.parameter import Parameter
    if not rclpy.ok():
        rclpy.init(args=[])
    node = CameraPerceptionNode()
    node.set_parameters([Parameter(k, value=v) for k, v in params.items()])
    return node


@pytest.fixture(scope='module', autouse=True)
def _rclpy_shutdown():
    yield
    import rclpy
    if rclpy.ok():
        rclpy.shutdown()


def test_idle_scale_range_within_5_percent():
    sys.path.insert(0, os.path.dirname(__file__))
    from test_payload_shape import blank, payload_on_pedestal     # shape detector: payload on its pedestal on green ground
    img = blank()
    payload_on_pedestal(img, 1.2, 0.05, (30, 30, 220))             # 1.2 m: still 5 x 9 px at scale 0.25
    node = make_node(publish_debug_image=False, payload_idle_every_n=1, camera_pitch_rad=0.08,
                     payload_self_mask=False)      # the synthetic scene has no rover body and the node's mount (robot_geometry camera_y) is not the scene's (y 0)
    node.focal_length = 350.5          # synthetic scene = the 85 deg 640x480 camera
    got = {}
    node._publish_payload_target = lambda cand: got.setdefault('c', cand)
    ranges = []
    for scale in (1.0, 0.25):
        node.set_parameters([__import__('rclpy').parameter.Parameter('payload_idle_scale', value=scale)])
        got.clear()
        assert node._payload_run('IDLE', img, 640, 480, None) is not None
        x, y, z = got['c']['pos']
        ranges.append(math.hypot(x, y))
    node.destroy_node()
    assert ranges[0] > 0.5
    assert abs(ranges[1] - ranges[0]) <= 0.05 * ranges[0], ranges


CAM = {'fx': 350.5, 'cx': 320.0, 'cy': 240.0, 'pitch': 0.08, 'cam_pos': (0.325, 0.0, 0.40), 'pad_px': 15}


def pinhole(pt):
    cp, sp = math.cos(0.08), math.sin(0.08)
    rx, rz = pt[0] - 0.325, pt[2] - 0.40
    depth = rx * cp - rz * sp
    up = rx * sp + rz * cp
    return 320.0 - 350.5 * pt[1] / depth, 240.0 - 350.5 * up / depth


def test_arm_mask_covers_forearm_not_payload():
    q = (0.0, 0.5, -1.0, 0.2)
    # forearm middle, worked out by hand: shoulder (0.275, 0.47), upper arm 0.15 at +0.5 rad, forearm 0.14 at -0.5 rad
    ex, ez = 0.275 + 0.15 * math.cos(0.5), 0.47 + 0.15 * math.sin(0.5)
    wx, wz = ex + 0.14 * math.cos(-0.5), ez + 0.14 * math.sin(-0.5)
    u, v = pinhole(((ex + wx) / 2, 0.0, (ez + wz) / 2))
    polys = arm_mask_polygon(q, CAM)
    assert polys and any(point_in_polygon(u, v, p) for p in polys), (u, v)
    # payload 1.0 m ahead of the camera on its pedestal, arm stowed: not masked
    up, vp = pinhole((1.325, 0.0, 0.39))
    for rest in (ARM_STOWED, (0.0, 0.0, 0.0, 0.0)):             # arm manipulator stow pose, and the simulator's all-zero rest pose
        assert not any(point_in_polygon(up, vp, p) for p in arm_mask_polygon(rest, CAM)), (rest, up, vp)


def test_mode_switch_on_planner_pause():
    from std_msgs.msg import Bool
    node = make_node(publish_debug_image=False)
    assert payload_mode(node.planner_paused) == 'IDLE'
    node.pause_cb(Bool(data=True))
    assert payload_mode(node.planner_paused) == 'ARMED'
    node.pause_cb(Bool(data=False))
    assert payload_mode(node.planner_paused) == 'IDLE'
    assert arm_is_stowed([0.0, 0.2, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0]) is False
    assert arm_is_stowed([0.0, 0.05, 0.0, 0.0], [0.0, 0.0, 0.0, 0.0])
    node.destroy_node()
