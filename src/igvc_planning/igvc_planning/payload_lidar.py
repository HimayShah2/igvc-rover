"""Payload position from the LiDAR (owner 2026-12-23, "Yes, use LiDAR"). Pure Python, no ROS.

Same rule as the traffic signs: the camera gives the BEARING only (its image column, corrected for the camera x / y / yaw mount); the
range and the position come from the LiDAR cluster of the pedestal (or payload) on that bearing. Matching reuses the sign-pole matcher
(traffic_rules.match_pole_detail): nearest cluster in bearing, a tolerance that shrinks with range, a second cluster on nearly the same
bearing = ambiguous = no update. The image never gives a range (owner rule); the camera's ground-plane range is only a sanity gate.
Close range (inside the camera blind range, or the object out of the image): the matched cluster is followed in odom by the LiDAR alone.

ASSUMED dimensions: pedestal 0.10 m diameter, 0.33 m high (the 2D LiDAR plane at about 0.30 m cuts the pedestal, not the payload); the
LiDAR cluster centre lies on the near face, about PAYLOAD_CENTRE_OFFSET_M short of the pedestal axis.
"""
import math

from igvc_planning.traffic_rules import match_pole_detail, to_world

PEDESTAL_DIAM_M = 0.10           # ASSUMED (sim pedestal radius 0.05)
PEDESTAL_HEIGHT_M = 0.33         # ASSUMED (above the 0.30 m LiDAR plane)
CLUSTER_MAX_WIDTH_M = 0.26       # lidar_obstacle_node radius = spread + 0.05: a 0.10 m pedestal reads about 0.20 m wide
PAYLOAD_CENTRE_OFFSET_M = 0.035  # near-face centroid -> pedestal axis, along the LiDAR ray (ASSUMED, about 0.7 x radius)


def camera_bearing(target_arm_xy, arm_base_x, camera_x, camera_y):
    """Bearing (rad, + = left, base_link axes) of a /payload_target seen FROM THE CAMERA. camera_node puts the target on the ray through
    the image column, so this bearing does not depend on the (unused) image range."""
    return math.atan2(float(target_arm_xy[1]) - camera_y, float(target_arm_xy[0]) + arm_base_x - camera_x)


def match_payload(obstacles, bearing_rad, lidar_x, camera_x, camera_y, fov_deg=360.0, max_width_m=CLUSTER_MAX_WIDTH_M, min_m=0.15,
                  max_m=3.0, bearing_tol_rad=0.30, ambiguity_rad=0.05, base_tol_rad=0.06, lat_unc_m=0.06,
                  centre_offset_m=PAYLOAD_CENTRE_OFFSET_M):
    """(xy of the pedestal axis in base_link, reason) of the LiDAR cluster on the camera bearing, or (None, reason).
    obstacles: /obstacle_list (x, y, radius) in the LiDAR frame."""
    rng, why, xy = match_pole_detail(obstacles, bearing_rad, lidar_x, camera_x, max_width_m, min_m, max_m, bearing_tol_rad, ambiguity_rad,
                                     max_m, base_tol_rad, lat_unc_m, camera_y, fov_deg)
    if rng is None:
        return None, why
    return push_to_axis(xy, lidar_x, centre_offset_m), 'ok'


def push_to_axis(xy, lidar_x, centre_offset_m=PAYLOAD_CENTRE_OFFSET_M):
    """Cluster centre (near face) -> pedestal axis: centre_offset_m further along the ray from the LiDAR."""
    dx, dy = xy[0] - lidar_x, xy[1]
    n = math.hypot(dx, dy)
    if n < 1e-6:
        return float(xy[0]), float(xy[1])
    return float(xy[0] + centre_offset_m * dx / n), float(xy[1] + centre_offset_m * dy / n)


def follow_cluster(rover_xyyaw, world_xy, obstacles, lidar_x, max_width_m=CLUSTER_MAX_WIDTH_M, match_m=0.12,
                   centre_offset_m=PAYLOAD_CENTRE_OFFSET_M):
    """Close-range tracking without the camera: the world (odom) xy of the pedestal axis of the ONE pedestal-sized cluster within match_m
    of the tracked position, or None (nothing there, or two candidates = ambiguous)."""
    hits = []
    for x, y, r in obstacles:
        if 2.0 * float(r) > max_width_m:
            continue
        bx, by = push_to_axis((float(x) + lidar_x, float(y)), lidar_x, centre_offset_m)
        wx, wy = to_world(rover_xyyaw, (bx, by))
        d = math.hypot(wx - world_xy[0], wy - world_xy[1])
        if d <= match_m:
            hits.append((d, (wx, wy)))
    if len(hits) != 1:
        return None
    return hits[0][1]


def range_sane(image_range_m, lidar_range_m, gate_m):
    """Sanity gate only (owner rule: no range from the image): False when the camera's ground-plane range disagrees with the LiDAR by
    more than gate_m (<= 0 = gate off)."""
    return gate_m <= 0.0 or abs(float(image_range_m) - float(lidar_range_m)) <= gate_m


def station_leave(regrips_used, regrip_max, failed_picks, confirmed_seen, max_failed_picks=1):
    """Leave rule of the payload station (owner 2026-12-23): skip the station and continue the route when the pick failed after its
    re-grip budget (max_failed_picks failed objects), or when no object was ever confirmed. Returns (leave, reason)."""
    if not confirmed_seen:
        return True, 'no confirmed object at the station'
    if failed_picks >= max_failed_picks:      # a pick fails only after its re-grip budget (grip / slip) or on a real failure (stall, gone)
        return True, f'{failed_picks} failed pick(s), re-grips used {regrips_used} of {regrip_max}'
    return False, ''
