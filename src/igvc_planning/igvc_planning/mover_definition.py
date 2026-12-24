"""What counts as a MOVER (user decision 2026-12-06) and how it is classed against the rover heading. No ROS imports: unit-tested on its own.

A track is a mover only when ALL of these hold (limits: MoverLimits, every one is a ROS parameter of local_planner_node, mover_*):
  size        compact cluster, diameter 0.1 - 0.8 m
  view        the cluster is fully in the LiDAR view (not at the edge of the field of view or of the range)
  place       inside the lane corridor + 1.0 m (lane cue), or inside boundary_polygon when that is set
  rover turn  the rover turned slower than 0.35 rad/s during the whole measuring window (a fast turn sweeps static things; slower turns
              are compensated in mover_tracker, Block 2b)
  motion      net displacement >= 0.3 m within >= 1.0 s. The window is the last 2.5 s (as before), lengthened up to HIST_KEEP_S only
              as far as needed to cover both (motion_window, Block 2b): a 0.10 m/s mover needs 3 s for 0.3 m
  speed       0.10 - 0.6 m/s (Block 2b: was 0.15; the tracker's slowest mover is 0.10)
  path        direction spread < 30 deg and a near-straight path (rms of the line fit)
  rest        confirmed again while the rover is at rest (crossing_wait.rest_check); until then the track is only a CANDIDATE
Direction class against the rover heading (angle between the mover velocity and the heading):
  crossing  37 - 143 deg  -> wait-and-dash (crossing_wait)
  static    > 143 deg (head-on) or < 37 deg (same way) -> treated as a static obstacle (LiDAR memory), no band
  unsure    within `unsure_deg` of 37 or 143 deg -> slow, band shut, NO dash
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class MoverLimits:
    min_diameter_m: float = 0.1
    max_diameter_m: float = 0.8
    view_half_angle_rad: float = 1.807    # the mounted LiDAR sees +-115 deg (owner 2026-12-23): keep 0.2 rad inside; the node passes the robot_geometry value
    view_max_range_m: float = 5.8
    corridor_margin_m: float = 1.0        # beyond the lane half width
    max_rover_turn_rad_s: float = 0.35
    min_disp_m: float = 0.3
    min_span_s: float = 1.0
    min_speed: float = 0.10
    max_speed: float = 0.6
    max_step_speed: float = 1.2           # no single step between two sightings faster than this (a track that jumps to the next cone)
    max_dir_spread_deg: float = 30.0
    max_path_rms_m: float = 0.12
    cross_min_deg: float = 37.0
    cross_max_deg: float = 143.0
    unsure_deg: float = 8.0
    min_step_m: float = 0.15              # sightings closer than this are not separate steps in the direction check


HIST_KEEP_S = 6.0     # s: world history the planner keeps per track (a 0.10 m/s mover covers min_disp_m 0.3 m in 3 s)


BASE_SPAN_S = 2.5     # s: the window before Block 2b; the window is never shorter than this when that much history exists


def motion_window(hist, min_span_s, min_disp_m, max_span_s=HIST_KEEP_S, base_span_s=BASE_SPAN_S):
    """Recent part of a world history [(t, x, y), ...] (oldest first) that the motion checks judge: the last base_span_s (the old fixed
    window, so the straight-path and direction checks see as much as before), lengthened up to max_span_s only as far as needed for
    >= min_span_s AND >= min_disp_m of net displacement (a slow mover). Nothing qualifies: the whole history within max_span_s."""
    if not hist:
        return hist
    t1, x1, y1 = hist[-1][0], hist[-1][1], hist[-1][2]
    i_base = next(i for i, h in enumerate(hist) if t1 - h[0] <= base_span_s)
    first = i_base
    for i in range(len(hist) - 1, -1, -1):
        h = hist[i]
        if t1 - h[0] > max_span_s:
            break
        first = i
        if t1 - h[0] >= min_span_s and math.hypot(x1 - h[1], y1 - h[2]) >= min_disp_m:
            return hist[min(i, i_base):]
    return hist[first:]


def _wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def heading_angle_deg(vx, vy, yaw):
    """Angle (0..180 deg) between the velocity (vx, vy) and the rover heading."""
    if math.hypot(vx, vy) < 1e-9:
        return 90.0
    return abs(math.degrees(_wrap(math.atan2(vy, vx) - yaw)))


def classify_direction(vx, vy, yaw, lim=None):
    """-> 'crossing' | 'static' (head-on or same way) | 'unsure' (within lim.unsure_deg of a class limit)."""
    lim = lim or MoverLimits()
    a = heading_angle_deg(vx, vy, yaw)
    if abs(a - lim.cross_min_deg) < lim.unsure_deg or abs(a - lim.cross_max_deg) < lim.unsure_deg:
        return 'unsure'
    return 'crossing' if lim.cross_min_deg < a < lim.cross_max_deg else 'static'


def in_view(bearing, rng, lim=None):
    """True when a cluster at `bearing` (rad, LiDAR frame, 0 = ahead) and range `rng` (m) is clear of the edge of the field of view."""
    lim = lim or MoverLimits()
    return abs(bearing) <= lim.view_half_angle_rad and 0.0 < rng <= lim.view_max_range_m


def point_in_polygon(poly, x, y):
    """Even-odd test. poly: (N, 2) array."""
    a, b = np.asarray(poly, float), np.roll(np.asarray(poly, float), -1, axis=0)
    c = ((a[:, 1] > y) != (b[:, 1] > y)) & (x < (b[:, 0] - a[:, 0]) * (y - a[:, 1]) / np.where(b[:, 1] == a[:, 1], 1e-12, b[:, 1] - a[:, 1]) + a[:, 0])
    return bool(c.sum() % 2 == 1)


def place_ok(wx, wy, rover_xy_yaw, boundary=None, lane=None, lane_half_width=0.88, lim=None):
    """The mover lies where one could matter: inside boundary_polygon when it is set, else inside the lane corridor + corridor_margin_m.
    lane = (lateral offset of the rover from the lane centre in m, + = rover left of the centre; confidence 0..1) or None.
    With no polygon and no lane cue (confidence < 0.35) the place cannot be judged: True (the other checks still apply)."""
    lim = lim or MoverLimits()
    if boundary is not None:
        return point_in_polygon(boundary, wx, wy)
    if lane is None or lane[1] < 0.35:
        return True
    rx, ry, yaw = rover_xy_yaw
    dx, dy = wx - rx, wy - ry
    left = -dx * math.sin(yaw) + dy * math.cos(yaw)        # lateral position of the point in the rover frame (+ = left)
    from_centre = left + lane[0]                            # the rover is `lane[0]` left of the centre: the point is that much more left of it
    return abs(from_centre) <= lane_half_width + lim.corridor_margin_m


def motion_verdict(hist, lim=None):
    """Kinematic part of the definition on a world-frame history [(t, x, y), ...] (oldest first).
    -> (ok, reason, (vx, vy)). The velocity is the net displacement over the span."""
    lim = lim or MoverLimits()
    if len(hist) < 4:
        return False, 'too few sightings', (0.0, 0.0)
    t = np.array([h[0] for h in hist], float)
    x = np.array([h[1] for h in hist], float)
    y = np.array([h[2] for h in hist], float)
    span = float(t[-1] - t[0])
    if span < lim.min_span_s:
        return False, f'seen only {span:.2f} s', (0.0, 0.0)
    disp = math.hypot(float(x[-1] - x[0]), float(y[-1] - y[0]))
    if disp < lim.min_disp_m:
        return False, f'net displacement {disp:.2f} m', (0.0, 0.0)
    vx, vy = float(x[-1] - x[0]) / span, float(y[-1] - y[0]) / span
    sp = math.hypot(vx, vy)
    if not lim.min_speed <= sp <= lim.max_speed:
        return False, f'speed {sp:.2f} m/s', (vx, vy)
    dt = np.maximum(np.diff(t), 1e-3)
    step = np.hypot(np.diff(x), np.diff(y)) / dt
    if float(step.max()) > lim.max_step_speed:
        return False, f'a step of {float(step.max()):.2f} m/s (the track jumped)', (vx, vy)
    # direction spread: directions of steps between sightings at least min_step_m apart, against the net direction
    net = math.atan2(vy, vx)
    devs, last = [], 0
    for i in range(1, len(t)):
        d = math.hypot(float(x[i] - x[last]), float(y[i] - y[last]))
        if d >= lim.min_step_m:
            devs.append(math.degrees(_wrap(math.atan2(float(y[i] - y[last]), float(x[i] - x[last])) - net)))
            last = i
    if devs and (max(devs) - min(devs)) >= lim.max_dir_spread_deg:
        return False, f'direction spread {max(devs) - min(devs):.0f} deg', (vx, vy)
    # near-straight: rms of the residual of a line fit over time
    tc = t - t.mean()
    den = float(np.dot(tc, tc))
    fx, fy = float(np.dot(tc, x - x.mean())) / den, float(np.dot(tc, y - y.mean())) / den
    res = np.hypot(x - x.mean() - fx * tc, y - y.mean() - fy * tc)
    rms = float(np.sqrt(np.mean(res * res)))
    if rms > lim.max_path_rms_m:
        return False, f'path rms {rms:.2f} m', (vx, vy)
    return True, 'ok', (vx, vy)


@dataclass
class Verdict:
    ok: bool
    reason: str
    cls: str = ''                 # 'crossing' | 'static' | 'unsure' (only when ok)
    v: tuple = (0.0, 0.0)


def judge(hist, diameter, bearing, rng, max_rover_turn, place, yaw, lim=None):
    """Full definition for one candidate. hist: world-frame [(t, x, y)] of the track (the motion_window of it is judged); diameter: cluster
    size (m); bearing / rng: of the latest sighting in the LiDAR frame; max_rover_turn: largest |yaw rate| (rad/s) of the rover over the
    window (motion_window(hist, lim.min_span_s, lim.min_disp_m)[0][0] onwards); place: place_ok
    result; yaw: rover yaw (world). -> Verdict. The rest confirmation is NOT part of it (crossing_wait does that, at rest)."""
    lim = lim or MoverLimits()
    hist = motion_window(hist, lim.min_span_s, lim.min_disp_m)
    if not lim.min_diameter_m <= diameter <= lim.max_diameter_m:
        return Verdict(False, f'cluster size {diameter:.2f} m')
    if not in_view(bearing, rng, lim):
        return Verdict(False, 'not fully in the LiDAR view')
    if not place:
        return Verdict(False, 'outside the lane corridor / boundary')
    if max_rover_turn >= lim.max_rover_turn_rad_s:
        return Verdict(False, f'rover turning at {max_rover_turn:.2f} rad/s')
    ok, why, v = motion_verdict(hist, lim)
    if not ok:
        return Verdict(False, why, v=v)
    return Verdict(True, 'ok', classify_direction(v[0], v[1], yaw, lim), v)
