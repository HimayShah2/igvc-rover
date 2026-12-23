"""Block 3 decision zone: source priority / confirmation (igvc_planning/decision_zone.py) and AprilTag detection under the Block 1
lighting variants (igvc_perception/tag_detect.py)."""
import os
import sys

import cv2
import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_planning'))
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_perception'))
from igvc_planning.decision_zone import DecisionVoter, parse_tag_routes, apriltag_id, sign_side, QR, APRILTAG, SIGN  # noqa: E402
from igvc_perception import tag_detect as T  # noqa: E402
from igvc_perception import camera_exposure_calib as C  # noqa: E402
import lighting_bank as L  # noqa: E402
import sign_bank as B  # noqa: E402


def test_decision_tag_table_and_parsers():
    assert parse_tag_routes('1:LEFT, 2:right;3:STRAIGHT,x:LEFT,4:UP') == {1: 'LEFT', 2: 'RIGHT', 3: 'STRAIGHT'}
    assert apriltag_id('APRILTAG_12') == 12 and apriltag_id('QR_12') is None
    assert sign_side('ARROW_LEFT') == 'LEFT' and sign_side('ARROW_RIGHT') == 'RIGHT' and sign_side('STOP_SIGN') is None


def test_decision_qr_confirmed_decides_at_once():
    v = DecisionVoter()
    v.add(QR, 'LEFT', 0.0)
    assert v.decide(0.0) == (None, None)
    v.add(QR, 'LEFT', 0.1)
    assert v.decide(0.1) == ('LEFT', QR)


def test_decision_conflict_qr_beats_an_earlier_sign():
    v = DecisionVoter(grace_s=3.0)
    for i in range(3):
        v.add(SIGN, 'RIGHT', 0.1 * i)
    assert v.decide(0.5) == (None, None)            # sign confirmed, waits its grace for a QR / AprilTag
    v.add(QR, 'LEFT', 1.0)
    v.add(QR, 'LEFT', 1.1)
    assert v.decide(1.1) == ('LEFT', QR)


def test_decision_sign_alone_decides_after_grace():
    v = DecisionVoter(grace_s=3.0)
    for i in range(3):
        v.add(SIGN, 'RIGHT', 0.1 * i)
    assert v.decide(2.0) == (None, None) and v.decide(3.3) == ('RIGHT', SIGN)


def test_decision_inconsistent_reads_do_not_confirm():
    v = DecisionVoter()
    for i, s in enumerate(['LEFT', 'RIGHT', 'LEFT', 'RIGHT', 'LEFT']):
        v.add(APRILTAG, s, 0.1 * i)
    assert v.decide(10.0) == (None, None)
    v.add(APRILTAG, None, 1.0)                       # unreadable read breaks a run
    v.add(APRILTAG, 'LEFT', 1.1); v.add(APRILTAG, 'LEFT', 1.2)
    assert v.decide(10.0) == (None, None)
    v.add(APRILTAG, 'LEFT', 1.3)
    assert v.decide(10.0) == ('LEFT', APRILTAG)


def test_decision_apriltag_beats_sign():
    v = DecisionVoter(grace_s=1.0)
    for i in range(3):
        v.add(SIGN, 'LEFT', 0.1 * i)
        v.add(APRILTAG, 'RIGHT', 0.1 * i)
    assert v.decide(5.0) == ('RIGHT', APRILTAG)


def board_frame(tag_id, D=1.8, cx=330, seed=0):
    frame = B.bg_frame(B.BGS[seed % len(B.BGS)])
    img = T.tag_image(tag_id, 200, 40)
    sp = (cv2.cvtColor(cv2.resize(img, (B.S, B.S), interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR),
          np.full((B.S, B.S), 255, np.uint8), np.full((B.S, B.S), 255, np.uint8))
    B.place(frame, sp, 0.30 * B.FX / D, (cx, B.row_for(0.55, D)), 0.0, 0.0, np.random.RandomState(seed))
    return frame


@pytest.mark.parametrize('variant', L.VARIANTS)
def test_decision_apriltag_every_lighting(variant):
    """30 cm tag at 1.8 m (rover stopped at the zone waypoint): ID read in every lighting variant (after the start calibration)."""
    ok = 0
    for seed, tid in enumerate((1, 2, 3)):
        f = L.light_variant(board_frame(tid, seed=seed), variant)
        sc = C.StartCalibration(calib_s=0.0)
        sc.add(0.0, f)
        g = cv2.cvtColor(C.apply(f, sc.result), cv2.COLOR_BGR2GRAY)
        ids = [t[0] for t in T.detect_apriltags(g)]
        ok += ids == [tid]
        assert all(i in (1, 2, 3) for i in ids)       # never a wrong ID
    assert ok >= 2, (variant, ok)


def test_decision_apriltag_none_in_empty_scene():
    for s in range(6):
        g = cv2.cvtColor(B.bg_frame(B.BGS[s]), cv2.COLOR_BGR2GRAY)
        assert T.detect_apriltags(g) == []


# ---------------------------------------------------------------- state machine
@pytest.fixture(scope='module')
def fsm():
    from traffic_fsm_util import make_node, close
    n = make_node()
    yield n
    close(n)


def _zone(n):
    from traffic_fsm_util import reset, CompetitionState
    reset(n)
    n.waypoints = [(0.0, 0.0, 'Start'), (8.0, 0.0, 'Decision Zone Entry'), (20.0, 0.0, 'Finish')]
    n.branch_left_waypoints = [(10.0, 3.0, 'Branch Left')]
    n.branch_right_waypoints = [(10.0, -3.0, 'Branch Right')]
    n.branch_straight_waypoints = [(12.0, 0.0, 'Branch Straight')]
    n.current_waypoint_idx = 1
    n.decision_made = False
    n._dz_reset()
    n._dz_zone_entered = True
    n.state = CompetitionState.DECISION_ZONE
    n.decode_attempts = 0


def _read(n, tag, times=1):
    from traffic_fsm_util import read
    read(n, tag, times=times)


def _branch(n):
    return n.waypoints[2][2] if n.decision_made else None


def test_decision_fsm_qr_only(fsm):
    _zone(fsm)
    _read(fsm, 'LEFT', 2)
    assert _branch(fsm) == 'Branch Left'


def test_decision_fsm_apriltag_only_after_grace(fsm):
    _zone(fsm)
    _read(fsm, 'APRILTAG_2', 3)
    assert not fsm.decision_made
    side, t = fsm._dz_voter.confirmed_at[APRILTAG]
    fsm._dz_voter.confirmed_at[APRILTAG] = (side, t - 5.0)
    fsm.fsm_tick()
    assert _branch(fsm) == 'Branch Right'


def test_decision_fsm_conflict_qr_left_beats_sign_right(fsm):
    _zone(fsm)
    _read(fsm, 'ARROW_RIGHT', 3)
    assert not fsm.decision_made
    _read(fsm, 'route=LEFT', 2)
    assert _branch(fsm) == 'Branch Left'


def test_decision_fsm_timeout_fallback(fsm):
    _zone(fsm)
    fsm.decode_attempts = int(fsm.decision_timeout_s * 10) + 1
    fsm.fsm_tick()
    assert _branch(fsm) == 'Branch Right'


def test_decision_fsm_unknown_tag_id_is_not_a_route(fsm):
    _zone(fsm)
    _read(fsm, 'APRILTAG_99', 5)
    assert APRILTAG not in fsm._dz_voter.confirmed_at and not fsm.decision_made
