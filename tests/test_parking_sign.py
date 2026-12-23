"""Block 4 P-sign parking: the slot in front of the P pole (traffic_rules.parking_slot), the 'P' letter check (sign_detect.parking_letter)
and the state machine slot planning from a pole-matched P read."""
import math
import os
import sys

import cv2
import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_planning'))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_perception'))
from igvc_planning.traffic_rules import parking_slot  # noqa: E402
from igvc_perception import sign_detect as sd  # noqa: E402


def test_parking_slot_in_front_of_pole_facing_it():
    slot, yaw, app = parking_slot((9.0, 0.0), (-1.0, 0.0), 0.6, 0.49, 1.2)
    assert slot == pytest.approx((9.0 - 1.09, 0.0)) and yaw == pytest.approx(0.0) and app == pytest.approx((9.0 - 2.29, 0.0))
    slot, yaw, _ = parking_slot((0.0, 5.0), (0.0, -2.0), 0.6, 0.49, 1.2)      # sign facing -y: rover parks heading +y
    assert slot == pytest.approx((0.0, 3.91)) and yaw == pytest.approx(math.pi / 2)


def board(kind, size=120, v_blue=170, v_white=235):
    img = np.zeros((size, size, 3), np.uint8)
    img[:] = (v_blue, int(0.35 * v_blue), 10)
    g = (v_white, v_white, v_white)
    if kind == 'P':
        cv2.putText(img, 'P', (int(0.27 * size), int(0.80 * size)), cv2.FONT_HERSHEY_SIMPLEX, size / 38.0, g, max(2, size // 12), cv2.LINE_AA)
    elif kind == 'arrow':
        pts = np.array([[0.2, 0.42], [0.55, 0.42], [0.55, 0.28], [0.82, 0.5], [0.55, 0.72], [0.55, 0.58], [0.2, 0.58]]) * size
        cv2.fillPoly(img, [pts.astype(np.int32)], g)
    return cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


@pytest.mark.parametrize('size', [40, 60, 120])
@pytest.mark.parametrize('light', [(170, 235), (80, 140), (230, 255), (120, 160)])
def test_parking_letter_p_vs_arrow_vs_blank(size, light):
    assert sd.parking_letter(board('P', size, *light))
    assert not sd.parking_letter(board('arrow', size, *light))
    assert not sd.parking_letter(board('blank', size, *light))


@pytest.fixture(scope='module')
def fsm():
    from traffic_fsm_util import make_node, close
    n = make_node()
    yield n
    close(n)


def test_parking_fsm_p_read_moves_the_bay_in_front_of_the_pole(fsm):
    from traffic_fsm_util import reset, pole, read
    from geometry_msgs.msg import PoseStamped
    reset(fsm)
    fsm.waypoints = [(2.0, 0.0, 'Lane'), (6.5, 0.6, 'Parking Bay yaw=0'), (6.5, 0.6, 'End')]
    fsm.current_waypoint_idx = 1
    p = PoseStamped(); p.pose.position.x = 5.5; p.pose.orientation.w = 1.0
    fsm.current_pose = p
    pole(fsm, 3.5)                                     # P pole 3.5 m straight ahead -> world (9.0, 0)
    read(fsm, 'SIGN_PARKING', times=3)
    (sx, sy), yaw, pxy = fsm._park_slot
    assert pxy == pytest.approx((9.0, 0.0), abs=1e-6)
    nose = float(fsm.get_parameter('parking_nose_m').value)
    assert (sx, sy) == pytest.approx((9.0 - 0.6 - nose, 0.0), abs=1e-6) and yaw == pytest.approx(0.0)
    bay = [w for w in fsm.waypoints if 'Parking Bay' in w[2]]
    assert len(bay) == 1 and bay[0][0] == pytest.approx(sx) and '(P sign)' in bay[0][2]
    fsm.current_pose = None


def test_parking_fsm_p_read_without_pole_does_nothing(fsm):
    from traffic_fsm_util import reset, read
    reset(fsm)
    read(fsm, 'SIGN_PARKING', times=5)
    assert fsm._park_slot is None
