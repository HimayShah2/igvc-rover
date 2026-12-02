"""Planner boxed-in check: something against the nose means the detour (goal-bearing lean) cannot help, the rover must back out."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.local_planner_node import LocalPlannerNode


def boxed(obs):
    return LocalPlannerNode._boxed_in(LocalPlannerNode, np.array(obs, dtype=float).reshape(-1, 3))


def test_obstacle_at_the_nose_is_boxed_in():
    assert boxed([[0.61, -0.34, 0.05], [0.60, 0.1, 0.05]])      # the S3 head-on stall: points 0.13 m beyond the front edge


def test_far_or_beside_is_not_boxed_in():
    assert not boxed([])
    assert not boxed([[1.2, 0.0, 0.05]])                       # 0.7 m ahead of the front edge: a normal detour case
    assert not boxed([[0.5, 0.9, 0.05]])                       # beside the footprint
    assert not boxed([[-0.6, 0.0, 0.05]])                      # behind
