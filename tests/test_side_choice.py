"""Ordered side choice for a static obstacle on the path (old rpi stage-2 logic): inside the lane first, outside the tape second,
committed until the obstacle is passed. Pure functions of local_planner_node: no ROS graph needed."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.local_planner_node import side_choice, side_commit_valid

HL, HW, HL_BODY = 0.88, 0.3665, 0.477
MARGIN, EDGE = 0.07, 0.05


def choose(lat, rad, ref, hl=HL):
    return side_choice(lat, rad, ref, hl, HW, MARGIN, EDGE)


def test_box_blocking_the_right_half_goes_left_inside_the_lane():
    side, kind, room, cross = choose([-0.465], [0.415], -0.465)    # box spans -0.88 .. -0.05
    assert (side, kind) == (1.0, 'inside')
    assert room >= 0.0 and cross == 0.0


def test_box_near_the_centre_with_room_both_sides_takes_the_wider_side():
    side, kind, room, _ = choose([0.1], [0.1], 0.1, hl=1.4)        # wide lane: left room 0.35, right room 0.55
    assert (side, kind) == (-1.0, 'inside')
    assert abs(room - 0.55 + 0.0) < 0.2 and room > 0.35
    side2, kind2, _, _ = choose([-0.1], [0.1], -0.1, hl=1.4)       # mirrored
    assert (side2, kind2) == (1.0, 'inside')


def test_no_room_inside_goes_outside_with_the_smaller_crossing():
    side, kind, room, cross = choose([0.05], [0.30], 0.05)         # gaps 0.53 (left) and 0.63 (right), body needs 0.853
    assert kind == 'outside' and side == -1.0
    assert cross > 0.0 and abs(cross - (0.853 - 0.63)) < 0.01
    side2, kind2, _, cross2 = choose([-0.05], [0.30], -0.05)
    assert (side2, kind2) == (1.0, 'outside') and abs(cross2 - cross) < 1e-9


def test_side_stays_committed_while_passing_and_is_released_after():
    commit = dict(side=1.0, kind='inside', wx=3.0, wy=0.0, until=100.0)
    for rx in (0.5, 1.5, 2.5, 3.0, 3.5):                            # obstacle ahead, beside the body: held
        assert side_commit_valid(commit, rx, 0.0, 0.0, 10.0, HL_BODY)
    assert not side_commit_valid(commit, 3.0 + HL_BODY + 0.4, 0.0, 0.0, 10.0, HL_BODY)    # passed
    assert not side_commit_valid(commit, 0.5, 0.0, 0.0, 101.0, HL_BODY)                  # hold time over
    assert not side_commit_valid(None, 0.5, 0.0, 0.0, 10.0, HL_BODY)


def test_equal_room_keeps_the_previous_side_then_the_side_nearer_the_centre():
    # two equal gaps either side of a centred cube (lat 0, r 0.1): rooms equal
    kw = dict(half_lane=1.2, half_w=HW, margin=MARGIN, edge_margin=EDGE)
    assert side_choice([0.0], [0.1], 0.0, tie=0.0, prev=-1.0, **kw)[0] == -1.0
    assert side_choice([0.0], [0.1], 0.0, tie=0.0, prev=1.0, **kw)[0] == 1.0
    assert side_choice([0.0], [0.1], 0.0, tie=-1.0, **kw)[0] == -1.0          # no history: away from the blocker (tie), not a fixed left
    assert side_choice([0.0], [0.1], 0.0, tie=1.0, **kw)[0] == 1.0
    assert side_choice([0.0], [0.1], 0.0, tie=1.0, pref=-1.0, **kw)[0] == -1.0 # an explicit preference still wins
    assert side_choice([0.0], [0.1], 0.0, tie=1.0, prev=-1.0, **kw)[0] == -1.0 # history beats the away rule
