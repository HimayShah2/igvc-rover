"""QR route dictionary parser (pure Python, no ROS): many spellings of LEFT / RIGHT / STRAIGHT, and texts that must give no route."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.qr_route import parse_route, route_applies

LEFT = ['LEFT', 'left', 'Left', 'l', 'L', '1', 'A', 'branch_a', 'BRANCH_LEFT', 'IGVC_BRANCH_LEFT', 'go left', 'TurnLeft',
        'left-turn', 'LEFT_LANE', '←', 'बाएं', 'ડાબે', 'baayen', 'GOLEFT', 'LEFTTURN', 'Please keep left', 'left2', 'brancha']
RIGHT = ['RIGHT', 'right', 'Right', 'r', 'R', '2', 'B', 'branch_b', 'BRANCH_RIGHT', 'IGVC_BRANCH_RIGHT', 'go right', 'TurnRight',
         'right-turn', 'RIGHT_LANE', '→', 'दाएं', 'જમણે', 'daayen', 'turnright', 'Take the right lane']
STRAIGHT = ['straight', 'STRAIGHT', 'Go Straight', 'FORWARD', 'ahead', '↑', 'सीधा', 'સીધા', 'seedha', 'S', 's', 'centre', 'center',
            'BranchStraight', 'IGVC_BRANCH_STRAIGHT', 'continue', 'c', 'go straight ahead', 'straightahead']
NONE = ['', '   ', 'BRIGHT', 'copyright', 'LEFTOVER', 'left and right', 'not left', "don't go right", 'ARROW_LEFT', 'ARROW_RIGHT',
        'STOP', 'SPEED_LIMIT_30', 'a big sign', 'TRAFFIC_LIGHT_RED', 'left or straight', 'ARROW ←', 'street', 'rather']


@pytest.mark.parametrize('text', LEFT)
def test_left(text):
    assert parse_route(text).side == 'LEFT'


@pytest.mark.parametrize('text', RIGHT)
def test_right(text):
    assert parse_route(text).side == 'RIGHT'


@pytest.mark.parametrize('text', STRAIGHT)
def test_straight(text):
    assert parse_route(text).side == 'STRAIGHT'


@pytest.mark.parametrize('text', NONE)
def test_no_route(text):
    assert parse_route(text).side is None


def test_negation_only_skips_the_next_word():
    assert parse_route('not left, go right').side == 'RIGHT'
    assert parse_route('never right').side is None


def test_key_value_and_json():
    r = parse_route('route=right;zone=1')
    assert (r.side, r.zone) == ('RIGHT', 1)
    assert parse_route('go: straight').side == 'STRAIGHT'
    assert parse_route('branch=A').side == 'LEFT'
    j = parse_route('{"dir":"straight"}')
    assert j.side == 'STRAIGHT'
    j = parse_route('{"zone": 2, "route": "LEFT", "note": "x"}')
    assert (j.side, j.zone, j.extra) == ('LEFT', 2, {'note': 'x'})
    assert parse_route('route=left;speed=0.3').extra == {'speed': '0.3'}


def test_route_applies():
    assert route_applies(parse_route('STRAIGHT'), 1)
    assert route_applies(parse_route('zone=2;route=left'), 2)
    assert not route_applies(parse_route('zone=2;route=left'), 1)
    assert not route_applies(parse_route('ARROW_LEFT'), 1)
