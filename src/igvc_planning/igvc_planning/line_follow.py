"""Line following between two waypoints (owner 2026-12-19).

The rover has no wheel encoders and the IMU yaw is its only heading, so a small heading error at the start of a leg grows into a
lateral drift. Steering at the waypoint POINT corrects that drift slowly and gives a curve. Steering at a point ON the line A->B,
`lookahead` metres ahead of the rover's projection, holds the line (pure pursuit). Pure functions: no ROS imports.
"""
import math


def line_pursuit_point(ax, ay, bx, by, rx, ry, lookahead):
    """Pursuit point on the leg A->B for a rover at (rx, ry).

    Returns (px, py, e, s, leg):
      (px, py) point on the line at s + lookahead along A->B, never past B (within `lookahead` of B it is B),
      e   signed cross-track error in m (+ = the rover is LEFT of the line, looking from A to B),
      s   along-track position of the rover's projection in m (0 at A, `leg` at B; can be < 0 or > leg),
      leg length of A->B in m.
    A zero-length leg returns B with e = s = leg = 0.
    """
    dx, dy = bx - ax, by - ay
    leg = math.hypot(dx, dy)
    if leg < 1e-9:
        return bx, by, 0.0, 0.0, 0.0
    ux, uy = dx / leg, dy / leg
    rel_x, rel_y = rx - ax, ry - ay
    s = rel_x * ux + rel_y * uy
    e = -rel_x * uy + rel_y * ux          # left normal of the line is (-uy, ux)
    t = s + max(0.0, float(lookahead))
    if t >= leg:
        return bx, by, e, s, leg
    t = max(0.0, t)
    return ax + t * ux, ay + t * uy, e, s, leg
