"""Sensor-measured centring for narrow surfaces (bridge) and the guard that stops a forward drive into a sensed obstacle.

Pure Python + numpy, no ROS. Frames: REP 103 base_link, x forward, y left (+ = left), yaw + = left.

Why: the narrow mode steers on a line drawn from the map in the odom frame. Skid-steer scrub moves the real rover sideways without
the pose estimate noticing (PoC map 2: 0.29 m, the right front wheel then drove into the curb end). The sensors measure the opening
itself: LiDAR points of the curbs / ramp sides / walls on both sides of the path, and the side ultrasonic ranges when they see a wall.

measure_offset  : points (base_link) -> signed offset of the opening centre from the rover along the line (+ = centre is to the left)
shift_from_measure : turns that into the lateral shift (m, + = left) to apply to the map line
LineShift       : low-pass + hold + fallback to 0 (the map line) when no measurement is good
guard_hit       : True when a point lies inside the swept footprint (+ margin) within a distance ahead
BackoffGuard    : bounded back-off / retry state machine for the guard
"""
import math

import numpy as np


def measure_offset(P, line_dir_b, half_gap, gap_tol=0.2, u_min=-0.2, u_max=2.0, q_inner=0.25, q_outer=1.0,
                   min_pts=4, min_span=0.15, single_side=True):
    """Offset of the opening centre from the rover.

    P            : (N, 2) points in base_link.
    line_dir_b   : direction of the tracked line in base_link (rad, + = left of the rover heading).
    half_gap     : expected distance from the opening centre to each inner edge (m); 0.60 for a 1.2 m bridge.
    gap_tol      : accepted error of the measured gap width (m); outside it both sides are rejected as 'not the opening'.
    u_min, u_max : window along the line (m, from the rover origin): a little behind the nose to 2 m ahead.
    q_inner/outer: window across the line (m): points closer than q_inner to the line are the way ahead, not a boundary.
    min_pts      : returns needed on a side. min_span: they must spread along the line by this much (a wall / curb, not one post).
    single_side  : with one good side (at least 2 x min_pts returns), use it with the expected half gap.

    Returns (offset, n_left, n_right, width) or None. offset > 0: the centre is to the LEFT of the rover (steer left).
    The inner edge of a side is the near (small |q|) part of its returns, so a curb face and a ramp edge both give the edge.
    """
    P = np.asarray(P, dtype=float)
    if P.ndim != 2 or P.shape[0] < min_pts:
        return None
    c, s = math.cos(line_dir_b), math.sin(line_dir_b)
    u = P[:, 0] * c + P[:, 1] * s
    q = -P[:, 0] * s + P[:, 1] * c
    sel = (u > u_min) & (u < u_max)

    def edge(mask):
        if int(mask.sum()) < min_pts or np.ptp(u[mask]) < min_span:
            return None
        return float(np.percentile(np.abs(q[mask]), 25.0)), int(mask.sum())

    L = edge(sel & (q > q_inner) & (q < q_outer))
    R = edge(sel & (q < -q_inner) & (q > -q_outer))
    if L and R:
        width = L[0] + R[0]
        if abs(width - 2.0 * half_gap) <= gap_tol:
            return 0.5 * (L[0] - R[0]), L[1], R[1], width
        return None
    if single_side and L and L[1] >= 2 * min_pts:
        return L[0] - half_gap, L[1], 0, math.nan
    if single_side and R and R[1] >= 2 * min_pts:
        return half_gap - R[0], 0, R[1], math.nan
    return None


def shift_from_measure(map_cross, offset):
    """Lateral shift of the map line (m, + = left) that puts it through the measured centre.
    map_cross = signed offset of the rover from the map line (+ = left of the line); offset = measured centre left of the rover."""
    return map_cross + offset


class LineShift:
    """Low-pass, hold and fallback for the line shift. update() returns the shift to apply (0 = map line)."""

    def __init__(self, alpha=0.4, hold_s=2.0, max_shift=0.4):
        self.alpha, self.hold_s, self.max_shift = float(alpha), float(hold_s), float(max_shift)
        self.s = 0.0
        self.t_good = None

    def reset(self):
        self.s, self.t_good = 0.0, None

    def update(self, now, shift):
        """shift = new measured line shift or None. Returns (applied shift, state) with state 'measured' | 'held' | 'map'."""
        if shift is not None:
            shift = max(-self.max_shift, min(self.max_shift, shift))
            self.s = shift if self.t_good is None else self.s + self.alpha * (shift - self.s)
            self.t_good = now
            return self.s, 'measured'
        if self.t_good is not None and now - self.t_good <= self.hold_s:
            return self.s, 'held'
        self.reset()
        return 0.0, 'map'


def shift_line(a, b, shift):
    """Move the line a -> b sideways by `shift` m (+ = left of its direction)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    if n < 1e-9 or shift == 0.0:
        return a, b
    nx, ny = -dy / n, dx / n
    return (a[0] + shift * nx, a[1] + shift * ny), (b[0] + shift * nx, b[1] + shift * ny)


def guard_hit(P, half_w, front_x, margin, max_ahead, v=0.0, w=0.0):
    """Nearest distance ahead (m beyond the nose, front_x = nose x) of a point inside the swept footprint corridor
    (|y| < half_w + margin, straight ahead), or None. A turning command widens nothing here: the corridor is straight, as the
    footprint sweep of the rover on a bridge is (the tracked line is straight)."""
    P = np.asarray(P, dtype=float)
    if P.ndim != 2 or P.shape[0] == 0:
        return None
    m = (P[:, 0] > front_x - 0.02) & (P[:, 0] < front_x + max_ahead) & (np.abs(P[:, 1]) < half_w + margin)
    if not m.any():
        return None
    return float(P[m, 0].min() - front_x)


class BackoffGuard:
    """Stop / back off / retry. Feed it the hit distance each cycle with `step`; it returns the action:
      ('go', None)           no hit, or retries used up and the hit is ignored (the caller's own stop rule still applies)
      ('stop', None)         hit inside stop_m: forward motion is 0
      ('back', v)            reversing (v < 0) for back_m
      ('retry', None)        back-off done: re-centre on the measured opening (the caller does this), then drive on
    After `max_retries` back-offs the guard holds 'stop' for exhaust_hold_s (never drives into the hit), reports `exhausted`, then allows one more round."""

    def __init__(self, stop_m=0.15, back_m=0.25, back_v=0.1, max_retries=2, settle_s=1.0, exhaust_hold_s=5.0):
        self.stop_m, self.back_m, self.back_v = float(stop_m), float(back_m), float(back_v)
        self.max_retries, self.settle_s = int(max_retries), float(settle_s)
        self.exhaust_hold_s, self.t_ex = float(exhaust_hold_s), None
        self.retries = 0
        self.state = 'idle'
        self.t0 = 0.0
        self.travel = 0.0
        self.t_last = None
        self.exhausted = False

    def reset(self):
        self.retries, self.state, self.exhausted, self.travel, self.t_last, self.t_ex = 0, 'idle', False, 0.0, None, None

    def step(self, now, hit):
        dt = 0.0 if self.t_last is None else max(0.0, min(0.5, now - self.t_last))
        self.t_last = now
        if self.state == 'back':
            self.travel += self.back_v * dt
            if self.travel >= self.back_m:
                self.state, self.t0 = 'settle', now
                return 'retry', None
            return 'back', -self.back_v
        if self.state == 'settle':
            if now - self.t0 < self.settle_s:
                return 'retry', None
            self.state = 'idle'
        if hit is None or hit > self.stop_m:
            if hit is None and self.state == 'idle':
                self.exhausted = False
            return 'go', None
        if self.retries >= self.max_retries:
            if self.t_ex is None:
                self.t_ex = now
            self.exhausted = True
            if now - self.t_ex < self.exhaust_hold_s:
                return 'stop', None
            self.retries, self.t_ex, self.exhausted = 0, None, False      # held long enough: one more bounded round
        self.retries += 1
        self.state, self.travel = 'back', 0.0
        return 'back', -self.back_v
