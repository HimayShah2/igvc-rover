"""camera_node payload branch with the shape detector: node created in-process (no spin, no sim), synthetic frame in,
/payload_target out. IDLE publishes at once; ARMED needs size gate + stability frames, then locks."""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
rclpy = pytest.importorskip('rclpy')
from test_payload_shape import blank, payload_on_pedestal, tape, noisy, truth  # noqa: E402
from igvc_perception.camera_node import CameraPerceptionNode as CameraNode  # noqa: E402


@pytest.fixture(scope='module')
def node():
    mine = not rclpy.ok()                     # another test module in the same pytest process may already own the context
    if mine:
        rclpy.init()
    n = CameraNode()
    n.set_parameters([rclpy.parameter.Parameter('camera_pitch_rad', value=0.08),    # the synthetic scene is the 85 deg camera at pitch 0.08
                      rclpy.parameter.Parameter('camera_x_m', value=0.325),      # ... at x 0.325 (test_payload_shape CAM_X), not the real mount
                      rclpy.parameter.Parameter('camera_y_m', value=0.0)])       # ... on the centreline (the old mount was 0.145 m left; real camera_y is now 0.005)
    n.focal_length = 350.5                    # the synthetic frames (test_payload_shape) are 640x480 at fx 350.5, not the sim camera default
    yield n
    n.destroy_node()
    if mine:
        rclpy.shutdown()


def _frame(colour):
    img = blank()
    tape(img, 0.5, -0.88, 6.0, -0.88)          # red lane tape in view: must never be taken for the payload
    tape(img, 0.5, 0.88, 6.0, 0.88)
    payload_on_pedestal(img, 1.4, 0.1, colour)
    return noisy(img)


def _capture(node):
    got = []
    node.payload_pub = type('P', (), {'publish': lambda self, m: got.append(m)})()
    return got


@pytest.mark.parametrize('colour', [(220, 60, 30), (30, 30, 220)])
def test_idle_and_armed_publish_payload_target_any_colour(node, colour):
    got = _capture(node)
    img = _frame(colour)
    node.grasp_lock = None
    node.grasp_tracker.reset()
    res = node._payload_run('IDLE', img, 640, 480, None)
    assert res is not None and res[0] == 'PAYLOAD_OBJECT' and len(got) == 1
    tx, ty = truth(1.4, 0.1)
    tx -= float(node.get_parameter('arm_base_x_m').value)          # the helper puts arm_base_link at base_link
    assert abs(got[0].point.x - tx) < 0.15 and abs(got[0].point.y - ty) < 0.06      # IDLE is coarse (half scale)
    assert got[0].header.frame_id == 'arm_base_link'
    got.clear()
    for _ in range(8):                                                              # ARMED: gates + stability, then publishes
        node._payload_run('ARMED', img, 640, 480, None)
    assert got, 'ARMED never locked'
    assert abs(got[-1].point.x - tx) < 0.06 and abs(got[-1].point.y - ty) < 0.03
    assert node._payload_cands and node._payload_cands[0]['score'] >= 0.3


def test_red_tape_only_publishes_nothing(node):
    got = _capture(node)
    img = blank()
    tape(img, 0.5, -0.88, 6.0, -0.88)
    tape(img, 0.5, 0.88, 6.0, 0.88)
    tape(img, 2.0, -0.9, 2.0, 0.9)
    node.grasp_lock = None
    assert node._payload_run('IDLE', noisy(img), 640, 480, None) is None
    assert node._payload_run('ARMED', noisy(img), 640, 480, None) is None
    assert got == []


def test_planner_pause_pulse_releases_the_payload_lock(node):
    """Re-find between picks: the state machine pulses /planner_pause False -> True; camera_node drops its lock on the old object."""
    from std_msgs.msg import Bool
    node.pause_cb(Bool(data=True))
    node.grasp_lock = ((0.44, 0.05, 0.04), 1.0)
    node.pause_cb(Bool(data=False))
    node.pause_cb(Bool(data=True))
    assert node.grasp_lock is None and node.planner_paused
