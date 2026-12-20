"""Ramp power boost (owner 2026-12-20): pure function ramp_boost_v."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.ramp_boost import ramp_boost_v  # noqa: E402

UP = lambda deg: -math.radians(deg)          # REP 103: nose up = negative pitch
K = dict(boost_pitch_deg=6.0, ramp_min_v=0.30, max_v=0.6, nearest_m=3.0)


def test_boost_raises_a_slow_forward_command_on_a_steep_nose_up():
    assert ramp_boost_v(0.15, UP(8.0), **K) == 0.30
    assert ramp_boost_v(0.25, UP(6.5), **K) == 0.30


def test_no_boost_below_the_pitch_flat_or_nose_down():
    for deg in (0.0, 3.0, 5.9):
        assert ramp_boost_v(0.15, UP(deg), **K) == 0.15
    assert ramp_boost_v(0.15, math.radians(10.0), **K) == 0.15           # nose DOWN 10 deg: never


def test_faster_command_is_kept_and_only_forward_moves_are_boosted():
    assert ramp_boost_v(0.45, UP(9.0), **K) == 0.45
    assert ramp_boost_v(0.0, UP(9.0), **K) == 0.0                         # a stopped rover is not started
    assert ramp_boost_v(-0.15, UP(9.0), **K) == -0.15                     # reverse untouched


def test_off_with_an_obstacle_within_0_6_m():
    assert ramp_boost_v(0.15, UP(9.0), **{**K, 'nearest_m': 0.59}) == 0.15
    assert ramp_boost_v(0.15, UP(9.0), **{**K, 'nearest_m': 0.60}) == 0.30


def test_capped_by_max_speed_and_by_an_active_speed_limit_and_switch():
    assert ramp_boost_v(0.15, UP(9.0), **{**K, 'max_v': 0.25}) == 0.25
    assert ramp_boost_v(0.15, UP(9.0), speed_limit=0.2, **K) == 0.2        # a stop-sign / parking cap stays in force
    assert ramp_boost_v(0.15, UP(9.0), speed_limit=0.0, **K) == 0.30       # <= 0 = no limit
    assert ramp_boost_v(0.15, UP(9.0), enabled=False, **K) == 0.15
