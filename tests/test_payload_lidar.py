"""Payload position from the LiDAR, camera bearing only (igvc_planning/payload_lidar.py, owner 2026-12-23).
Correct cluster, wrong-cluster rejection, ambiguity, close-range LiDAR tracking, the station leave rule. Pure, no ROS."""
import math
import os
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_planning'))
pl = pytest.importorskip('igvc_planning.payload_lidar')
from igvc_planning.traffic_rules import to_world  # noqa: E402

LIDAR_X, CAM_X, CAM_Y, ARM_X = 0.28, 0.24, 0.145, 0.275
R_PED = 0.05


def cluster(px, py):
    """/obstacle_list entry (LiDAR frame) of a 0.10 m pedestal whose AXIS is at base_link (px, py): centroid on the near face."""
    dx, dy = px - LIDAR_X, py
    n = math.hypot(dx, dy)
    k = pl.PAYLOAD_CENTRE_OFFSET_M / n
    return (dx - k * dx, dy - k * dy, 0.045 + 0.05)


def cam_read(px, py, image_range_err=0.0):
    """/payload_target (arm frame) of a payload at base_link (px, py): on the camera ray, with a wrong image range on purpose."""
    dx, dy = px - CAM_X, py - CAM_Y
    n = math.hypot(dx, dy)
    s = (n + image_range_err) / n
    return CAM_X + s * dx - ARM_X, CAM_Y + s * dy


def test_bearing_does_not_depend_on_the_image_range():
    b1 = pl.camera_bearing(cam_read(1.0, 0.3), ARM_X, CAM_X, CAM_Y)
    b2 = pl.camera_bearing(cam_read(1.0, 0.3, image_range_err=0.4), ARM_X, CAM_X, CAM_Y)
    assert abs(b1 - b2) < 1e-9


def test_correct_cluster_gives_the_pedestal_axis():
    obs = [cluster(1.0, 0.0), cluster(1.0, 0.30)]
    b = pl.camera_bearing(cam_read(1.0, 0.30, image_range_err=0.25), ARM_X, CAM_X, CAM_Y)   # image range 0.25 m wrong: not used
    xy, why = pl.match_payload(obs, b, LIDAR_X, CAM_X, CAM_Y)
    assert why == 'ok' and xy == pytest.approx((1.0, 0.30), abs=1e-6)


def test_off_bearing_cluster_is_rejected():
    obs = [cluster(1.0, -0.45)]                                       # the only cluster is far off the camera bearing
    b = pl.camera_bearing(cam_read(1.0, 0.30), ARM_X, CAM_X, CAM_Y)
    xy, why = pl.match_payload(obs, b, LIDAR_X, CAM_X, CAM_Y)
    assert xy is None and 'no pole' in why


def test_wide_cluster_is_not_a_pedestal():
    obs = [(1.0 - LIDAR_X, 0.30, 0.30)]                               # a 0.6 m box on the bearing
    b = pl.camera_bearing(cam_read(1.0, 0.30), ARM_X, CAM_X, CAM_Y)
    assert pl.match_payload(obs, b, LIDAR_X, CAM_X, CAM_Y)[0] is None


def test_two_clusters_on_nearly_the_same_bearing_are_ambiguous():
    obs = [cluster(1.0, 0.30), cluster(1.6, 0.30 + 0.6 * (0.30 - CAM_Y) / (1.0 - CAM_X) + 0.01)]   # behind it, almost same bearing
    b = pl.camera_bearing(cam_read(1.0, 0.30), ARM_X, CAM_X, CAM_Y)
    xy, why = pl.match_payload(obs, b, LIDAR_X, CAM_X, CAM_Y)
    assert xy is None and 'ambiguous' in why


def test_close_range_follow_without_camera():
    rover = (1.2, 0.0, 0.1)
    world = (2.5, 0.0)
    bx, by = (math.cos(-0.1) * (2.5 - 1.2), math.sin(-0.1) * (2.5 - 1.2))
    obs = [cluster(bx, by), cluster(bx, by + 0.30)]
    w = pl.follow_cluster(rover, (2.52, 0.01), obs, LIDAR_X)
    assert w == pytest.approx(world, abs=1e-6)
    assert pl.follow_cluster(rover, (2.8, 0.0), obs, LIDAR_X) is None          # nothing within match_m
    close = [cluster(bx, by), cluster(bx + 0.05, by + 0.05)]
    assert pl.follow_cluster(rover, (2.52, 0.02), close, LIDAR_X, match_m=0.12) is None   # two candidates = ambiguous


def test_sanity_gate():
    assert pl.range_sane(1.0, 1.3, 0.6) and not pl.range_sane(1.0, 1.8, 0.6) and pl.range_sane(1.0, 9.0, 0.0)


def test_station_leave_rule():
    assert pl.station_leave(0, 1, 0, False) == (True, 'no confirmed object at the station')
    assert pl.station_leave(1, 1, 1, True)[0]                 # failed after the re-grip budget: skip the station
    assert pl.station_leave(0, 1, 1, True)[0]                 # a real failure without a re-grip (stall, payload gone) also ends it
    assert not pl.station_leave(1, 1, 1, True, max_failed_picks=2)[0]
    assert not pl.station_leave(1, 1, 0, True)[0]             # nothing failed yet


def test_world_round_trip():
    rover = (1.0, 2.0, 0.5)
    xy = (0.8, -0.2)
    w = to_world(rover, xy)
    c, s = math.cos(-0.5), math.sin(-0.5)
    dx, dy = w[0] - 1.0, w[1] - 2.0
    assert (c * dx - s * dy, s * dx + c * dy) == pytest.approx(xy)
