"""Pole + STOP sign fusion (owner request 2026-12-19): a confident STOP sign read together with a LiDAR pole about 2 m ahead = halt now.
Pure function, no ROS. /obstacle_list is in the LiDAR frame (x forward, y left, metres), `lidar_x` = LiDAR forward offset from base_link.
The sign (dist_m, lat_m) is the camera-frame read of /qr_detection (lat + = left)."""
import math


def match_stop_pole(obstacles, sign_dist_m, sign_lat_m, lidar_x=0.0, max_width_m=0.25, min_m=1.2, max_m=1.8,
                    bearing_tol_rad=0.5, lat_tol_m=0.6):
    """True if one obstacle (x, y, radius) is a pole that belongs to the sign: a small cluster (2*radius <= max_width_m) whose range from
    base_link is in [min_m, max_m], and whose bearing is within bearing_tol_rad of the sign bearing OR whose lateral offset is within lat_tol_m
    of the sign lateral. Sign size is not used."""
    d = max(float(sign_dist_m), 0.1)
    sign_bearing = math.atan2(float(sign_lat_m), d)
    for x, y, r in obstacles:
        if 2.0 * float(r) > max_width_m:
            continue
        px = float(x) + lidar_x
        rng = math.hypot(px, float(y))
        if not (min_m <= rng <= max_m):
            continue
        diff = math.atan2(float(y), px) - sign_bearing
        diff = math.atan2(math.sin(diff), math.cos(diff))
        if abs(diff) <= bearing_tol_rad or abs(float(y) - float(sign_lat_m)) <= lat_tol_m:
            return True
    return False
