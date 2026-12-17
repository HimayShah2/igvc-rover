"""LiDAR returns from the rover itself (wheels, wheel-to-body rocker/bogie rods, chassis) are dropped; real obstacles are kept.

Points are in lidar_link (x forward, y left), lidar_link is lidar_x m ahead of base_link.
Footprint footprint_length x footprint_width around base_link, self margin 0.03 m. All read from robot_geometry.yaml
(tape-measured on the real rover 2026-12-17).
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_description'))
from igvc_description.geometry import geo, lidar_self_mask  # noqa: E402

LIDAR_X = geo('lidar_x', 0.28)
HALF_L = geo('footprint_length', 0.98) / 2.0
HALF_W = geo('footprint_width', 0.71) / 2.0


def at_base(bx, by):
    """base_link point -> lidar_link point."""
    return bx - LIDAR_X, by


def test_rocker_bogie_rod_is_masked():
    # rods: y = +-0.2865, x from -0.36 to 0.36 in base_link
    for bx in (-0.36, 0.0, 0.36):
        for by in (0.2865, -0.2865):
            assert lidar_self_mask(*at_base(bx, by))


def test_front_wheels_are_masked():
    # front wheel centres x 0.377, y +-0.3265 (base_link); outer face 0.3665
    assert lidar_self_mask(*at_base(0.377, 0.3265))
    assert lidar_self_mask(*at_base(0.45, -0.36))


def test_obstacles_outside_the_body_are_kept():
    assert not lidar_self_mask(0.3, 0.0)                        # 0.3 m ahead of the LiDAR: beyond the front edge
    assert not lidar_self_mask(-0.4, 0.45)                      # beside the body, 0.08 m outside the side
    assert not lidar_self_mask(*at_base(0.0, HALF_W + 0.05))    # 5 cm beside the wheels
    assert not lidar_self_mask(*at_base(HALF_L + 0.05, 0.0))    # 5 cm ahead of the front


def test_arrays():
    x = np.array([-0.425, 0.3, -0.4])
    y = np.array([0.2865, 0.0, 0.45])
    assert list(lidar_self_mask(x, y)) == [True, False, False]
