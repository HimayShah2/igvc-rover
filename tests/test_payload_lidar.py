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


# ------------------------------------------------------------------ re-find between picks (owner 2026-12-23: rim + re-find fix)
def test_picked_pedestal_is_excluded_so_the_bearing_finds_the_next_one():
    rover = (1.9, 0.2, 0.24)
    c, s = math.cos(-rover[2]), math.sin(-rover[2])

    def base(wx, wy):
        dx, dy = wx - rover[0], wy - rover[1]
        return c * dx - s * dy, s * dx + c * dy
    empty, nxt = base(2.5, 0.30), base(2.5, 0.0)
    obs = [cluster(*empty), cluster(*nxt)]
    kept = pl.exclude_picked(obs, rover, [(2.5, 0.30)], LIDAR_X)
    assert len(kept) == 1
    b = pl.camera_bearing(cam_read(*nxt), ARM_X, CAM_X, CAM_Y)
    xy, why = pl.match_payload(kept, b, LIDAR_X, CAM_X, CAM_Y)
    assert why == 'ok' and to_world(rover, xy) == pytest.approx((2.5, 0.0), abs=1e-6)


def test_backup_distance_clears_the_self_mask():
    hl, hw, m = 0.49, 0.355, 0.03
    need = pl.backup_distance([(0.51, -0.33)], hl, hw, m)              # comp4: the cylinder pedestal inside the mask at the pick pose
    assert need == pytest.approx(hl + m + 0.05 + 0.05 - 0.51)
    x_after = 0.51 + need
    assert x_after - 0.05 >= hl + m                                     # near face now outside footprint + margin
    assert pl.backup_distance([(0.51, 0.60)], hl, hw, m) == 0.0          # beside the footprint: visible already
    assert pl.backup_distance([(1.5, 0.0)], hl, hw, m) == 0.0            # far ahead
    assert pl.backup_distance([], hl, hw, m) == 0.0


def test_lock_release_pulses_planner_pause():
    sent = []
    pl.release_camera_lock(sent.append)
    assert sent == [False, True]                                        # camera_node resets its lock on each mode change


def test_merge_points_keeps_one_entry_per_pedestal():
    k = pl.merge_points([], [(2.5, 0.0), (2.5, 0.30)])
    k = pl.merge_points(k, [(2.52, 0.01), (2.49, 0.31)])
    assert len(k) == 2 and k[0] == pytest.approx((2.51, 0.005))
