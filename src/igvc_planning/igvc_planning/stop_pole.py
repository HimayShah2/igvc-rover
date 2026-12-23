"""Pole + sign fusion (owner 2026-12-19, generalised 2026-12-23 to every sign / signal class: traffic_rules.match_pole).
Pure functions, no ROS. /obstacle_list is in the LiDAR frame (x forward, y left, metres), `lidar_x` = LiDAR forward offset from base_link.
The camera gives only the BEARING of the sign; the distance is the range of the LiDAR pole. Sign size is not used."""
from igvc_planning.traffic_rules import match_pole, read_bearing   # noqa: F401  (match_pole is the class-agnostic matcher)


def match_stop_pole(obstacles, sign_x, sign_y, lidar_x=0.0, max_width_m=0.25, min_m=1.2, max_m=1.8, bearing_tol_rad=0.5, camera_x=0.0):
    """True if a pole matches the STOP read (sign_x, sign_y) of /qr_detection: only its bearing atan2(y, x) is used (image column)."""
    return match_pole(obstacles, read_bearing(sign_x, sign_y), lidar_x, camera_x, max_width_m, min_m, max_m, bearing_tol_rad) is not None
