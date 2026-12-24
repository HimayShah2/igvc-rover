import os
import math
import random
import numpy as np

from igvc_planning import grid_path, line_follow
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist, PoseStamped, Vector3
from std_msgs.msg import Bool, Float32
from igvc_msgs.msg import ObstacleList
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import os, time
from sensor_msgs.msg import LaserScan, Imu, Range
from rclpy.qos import qos_profile_sensor_data
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default
try:
    from igvc_description.geometry import camera_ground_view
except ImportError:
    camera_ground_view = None
try:
    from igvc_description.geometry import lidar_self_mask
except ImportError:
    def lidar_self_mask(x, y, margin=None):
        m = geo('lidar_self_margin', 0.03) if margin is None else margin
        return (np.abs(np.asarray(x) + geo('lidar_x', 0.28)) < geo('footprint_length', 0.98) / 2.0 + m) & (
            np.abs(np.asarray(y)) < geo('footprint_width', 0.71) / 2.0 + m)
from igvc_planning.crossing_wait import CrossingWait, Decision as CwDecision
from igvc_planning.ultrasonic_avoidance import ULTRASONIC_NAMES, UltrasonicMemory, compute_sensor_poses, range_to_base_point
from igvc_planning.approach_limits import turn_speed_cap, parking_speed_cap
from igvc_planning.detour_recovery import SideLock, choose_side, pref_side, pref_value, nose_gap_ahead, rev_commit_tick, reverse_needed, side_commit_extend
from igvc_planning.sensor_use import SensorUse, arc_cut_source
from igvc_planning.tilt_gate import TiltGate, quat_roll_pitch
from igvc_planning.tilt_zero import TiltZero
from igvc_planning.soft_map import corridor_segments, load_optional_map, soft_map_penalty, lidar_tilt_blocked, scan_alive
from igvc_planning.narrow_staging import NarrowStaging, Out
from igvc_planning.narrow_centre import BackoffGuard, LineShift, guard_hit, measure_offset, shift_from_measure, shift_line
from igvc_planning.mover_definition import MoverLimits, judge, place_ok, motion_window, HIST_KEEP_S
from igvc_planning.mover_zone import MoverZoneGate, load_route_waypoints, tagged_points
from igvc_planning.mover_relevance import planned_path, relevance, on_map_wall
from igvc_planning.mover_definition import classify_direction
from igvc_planning.mover_model import (Mover, motion_from_history, on_straight_wall, ray_state, door_open, timed_clearance, band_clearance, MOVER_KEEP_S,
                                       CROSS_COS_MAX, MOVE_SPAN_S, MOVE_DISP_M)


def parse_boundary(values):
    """Flat [x0, y0, x1, y1, ...] -> ((N, 2) array, None), or (None, None) when empty (boundary off), or (None, error text)."""
    v = [float(q) for q in (values if values is not None else [])]
    if not v:
        return None, None
    if len(v) % 2 or len(v) < 6:
        return None, 'boundary_polygon needs an even count of values and at least 3 vertices'
    return np.array(v, dtype=float).reshape(-1, 2), None


def footprint_polygon_gap(poly, cx, cy, th, half_l, half_w):
    """Gap (m) between the footprint rectangle at each world pose (cx, cy, th: equal-length arrays) and the boundary of `poly`
    ((N, 2) vertices). Positive = the footprint is inside, by that distance to the nearest edge. Negative = outside, or an edge
    touches it (-1e-9). Exact: the distance is taken from every polygon edge to the rectangle, the sign from its centre."""
    cx, cy, th = np.asarray(cx, float), np.asarray(cy, float), np.asarray(th, float)
    a, b = poly, np.roll(poly, -1, axis=0)
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]

    def local(px, py):
        dx, dy = px[None, :] - cx[:, None], py[None, :] - cy[:, None]
        return dx * c + dy * s, -dx * s + dy * c
    ax, ay = local(a[:, 0], a[:, 1])                       # (poses, edges): edge ends in the footprint frame
    bx, by = local(b[:, 0], b[:, 1])

    def to_box(px, py):
        return np.hypot(np.maximum(np.abs(px) - half_l, 0.0), np.maximum(np.abs(py) - half_w, 0.0))
    d = np.minimum(to_box(ax, ay), to_box(bx, by))
    ex, ey = bx - ax, by - ay
    den = np.maximum(ex * ex + ey * ey, 1e-12)
    for kx, ky in ((half_l, half_w), (half_l, -half_w), (-half_l, half_w), (-half_l, -half_w)):   # box corners to each edge
        t = np.clip(((kx - ax) * ex + (ky - ay) * ey) / den, 0.0, 1.0)
        d = np.minimum(d, np.hypot(kx - (ax + t * ex), ky - (ay + t * ey)))
    # an edge that crosses the rectangle has distance 0: separating-axis test (box x, box y, edge normal)
    sep = (np.maximum(ax, bx) < -half_l) | (np.minimum(ax, bx) > half_l) | (np.maximum(ay, by) < -half_w) | (np.minimum(ay, by) > half_w)
    nx, ny = -ey, ex
    sep |= np.abs(nx * ax + ny * ay) > half_l * np.abs(nx) + half_w * np.abs(ny)
    touch = ~sep
    d = np.where(touch, 0.0, d).min(axis=1)
    # centre inside polygon (even-odd rule)
    x0, y0, x1, y1 = a[:, 0][None, :], a[:, 1][None, :], b[:, 0][None, :], b[:, 1][None, :]
    py_, px_ = cy[:, None], cx[:, None]
    crossing = ((y0 > py_) != (y1 > py_)) & (px_ < (x1 - x0) * (py_ - y0) / np.where(y1 == y0, 1e-12, y1 - y0) + x0)
    inside = (crossing.sum(axis=1) % 2) == 1
    return np.where((d <= 0.0) | ~inside, -np.maximum(d, 1e-9), d)


def points_outside_zones(P, rx, ry, yaw, zones):
    """P = (N, 2) scan points in base_link; zones = (x0, y0, x1, y1) rectangles in odom. Returns the points that lie outside every zone."""
    if not zones or P.shape[0] == 0:
        return P
    c, s = math.cos(yaw), math.sin(yaw)
    wx = rx + c * P[:, 0] - s * P[:, 1]
    wy = ry + s * P[:, 0] + c * P[:, 1]
    inside = np.zeros(P.shape[0], dtype=bool)
    for z in zones:
        inside |= (wx >= z[0]) & (wx <= z[2]) & (wy >= z[1]) & (wy <= z[3])
    return P[~inside]


def parse_rects(values):
    """Flat [x0, y0, x1, y1, ...] -> list of (xmin, ymin, xmax, ymax); None / empty / all-zero = no rectangle."""
    z = [float(v) for v in (values or [])]
    out = []
    for i in range(0, len(z) - 3, 4):
        a = z[i:i + 4]
        if any(abs(v) > 1e-9 for v in a):
            out.append((min(a[0], a[2]), min(a[1], a[3]), max(a[0], a[2]), max(a[1], a[3])))
    return out


def rect_distance(x, y, rect):
    """Distance (m) from the point to the rectangle (0 inside)."""
    return math.hypot(max(rect[0] - x, 0.0, x - rect[2]), max(rect[1] - y, 0.0, y - rect[3]))


def segment_hits_rect(ax, ay, bx, by, rect, pad=0.0):
    """True when the segment a-b touches the rectangle grown by `pad` (slab test)."""
    x0, y0, x1, y1 = rect[0] - pad, rect[1] - pad, rect[2] + pad, rect[3] + pad
    t0, t1 = 0.0, 1.0
    for a, d, lo, hi in ((ax, bx - ax, x0, x1), (ay, by - ay, y0, y1)):
        if abs(d) < 1e-12:
            if a < lo or a > hi:
                return False
        else:
            ta, tb = (lo - a) / d, (hi - a) / d
            if ta > tb:
                ta, tb = tb, ta
            t0, t1 = max(t0, ta), min(t1, tb)
            if t0 > t1:
                return False
    return True


def narrow_line_cmd(rx, ry, yaw, ax, ay, bx, by, lookahead=0.6, v_max=0.25, w_max=0.6, v_min=0.08, max_dev=0.35):
    """Pure-pursuit tracking of the LINE a -> b for a narrow surface (bridge, ramp) where leaving sideways means falling off.
    Returns (v, w, cross, herr): cross = signed offset of the rover from the line (+ = left of the line direction), herr = rover yaw minus
    line direction (wrapped). The aim point lies `lookahead` m along the line from the rover's projection (clamped to the end b), so a
    sideways offset or a yaw error is corrected at once. Speed falls with the heading error to the aim point (0.08 m/s floor, never
    stops to spin: a 0.95 m long body turned on the spot sweeps wider than a 1.2 m deck); w = 2 v sin(alpha) / L (pure pursuit)."""
    dx, dy = bx - ax, by - ay
    n = math.hypot(dx, dy)
    if n < 1e-6:
        return 0.0, 0.0, 0.0, 0.0
    ux, uy = dx / n, dy / n
    along = (rx - ax) * ux + (ry - ay) * uy
    cross = -(rx - ax) * uy + (ry - ay) * ux
    la = min(max(along, 0.0) + lookahead, n)
    tx, ty = ax + la * ux, ay + la * uy
    ex, ey = tx - rx, ty - ry
    dist = max(math.hypot(ex, ey), 0.2)
    line_dir = math.atan2(uy, ux)
    herr = math.atan2(math.sin(yaw - line_dir), math.cos(yaw - line_dir))
    # the aim heading may differ from the line direction by at most max_dev: a large offset is closed at a shallow angle, so the
    # body (0.95 m long) never swings its corners over the edge while it re-centres
    dev = math.atan2(math.sin(math.atan2(ey, ex) - line_dir), math.cos(math.atan2(ey, ex) - line_dir))
    aim = line_dir + max(-max_dev, min(max_dev, dev))
    alpha = math.atan2(math.sin(aim - yaw), math.cos(aim - yaw))
    v = max(v_min, v_max * max(0.0, math.cos(alpha)))
    if abs(alpha) > 1.2:
        v = v_min
    v = min(v, v_max)
    w = 2.0 * max(v, 0.15) * math.sin(alpha) / dist
    return v, max(-w_max, min(w_max, w)), cross, herr


def points_inside_footprint(wx, wy, rx, ry, yaw, half_l, half_w, shrink=0.05):
    """Mask of world points that lie inside the rover footprint shrunk by `shrink` m on every side. The rover is physically there, so
    such a point cannot be a real obstacle: it is a ghost (floor return from a nose-down pitch, a wall smeared by the pose)."""
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = np.asarray(wx) - rx, np.asarray(wy) - ry
    bx, by = dx * c + dy * s, -dx * s + dy * c
    return (np.abs(bx) < half_l - shrink) & (np.abs(by) < half_w - shrink)


def pitch_range_gate(pitch, lidar_h, gate_deg, r_min=0.8, max_r=5.0):
    """Range (m from the LiDAR) beyond which a return is not trusted while the nose points down (REP 103: pitch > 0 = nose down).
    The scan plane is rigid with the body. Pitched down by `pitch` on a ramp end or crest, it meets the floor `lidar_h / tan(pitch)` ahead
    (more where the floor is lower than the ramp): a straight 'wall' that is no obstacle, and, as the rover moves, a 'mover'. Inactive
    (inf) below `gate_deg` or when gate_deg <= 0; otherwise 0.9 * lidar_h / tan(pitch), never below r_min."""
    if gate_deg <= 0.0 or pitch < math.radians(gate_deg):
        return math.inf
    r = 0.9 * lidar_h / math.tan(min(pitch, 1.2))
    return math.inf if r >= max_r else max(r_min, r)    # floor hit beyond the used range: nothing to gate


def lane_lat_along(x, y, line):
    """Lane-frame offset (m, + = left of the centre line) and along-lane distance of world points (arrays) for line = (px, py, a, kappa),
    the lane centre as an exact circle arc (same model as lane_edge_gap; the old parabola was 0.5 m off at R 1.5 and 2.5 m along)."""
    px, py, a, k = line
    ca, sa = math.cos(a), math.sin(a)
    dx, dy = np.asarray(x, dtype=float) - px, np.asarray(y, dtype=float) - py
    if abs(k) < 1e-3:
        return -dx * sa + dy * ca, dx * ca + dy * sa
    R, sg = 1.0 / abs(k), (1.0 if k > 0 else -1.0)
    cx, cy = px - sg * R * sa, py + sg * R * ca
    vx, vy = dx - (cx - px), dy - (cy - py)
    rho = np.hypot(vx, vy)
    u0x, u0y = sg * sa, -sg * ca
    sig = R * sg * np.arctan2(u0x * vy - u0y * vx, u0x * vx + u0y * vy)
    return sg * (R - rho), sig


def lane_edge_gap(x, y, th, line, half_lane, half_l, half_w):
    """Gap (m) from the footprint (world centre x, y, heading th; arrays) to the nearer lane tape. line = (px, py, a, kappa): a point
    on the lane centre line, its direction a and its curvature kappa (1/m, + = bends left). The lane centre is modelled as a circle arc
    from (px, py) (exact circle, not a parabola: at R 1.5 and 2.5 m along the parabola is 0.5 m off). At along-distance s the lateral
    offset is the circle distance and the direction is a + kappa s. Beyond 2.5 m along there is no curvature extrapolation: the arc end
    is continued along its tangent (the arc model is fitted to ~2 m of view, audit 2026-12-04). Positive = inside the tapes."""
    px, py, a, k = line
    ca, sa = math.cos(a), math.sin(a)
    xa, ya = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    dx, dy = xa - px, ya - py
    if abs(k) < 1e-3:
        s_ = dx * ca + dy * sa
        sc = np.clip(s_, -2.5, 2.5)
        d = -dx * sa + dy * ca - 0.5 * k * sc * sc - k * sc * (s_ - sc)
        dirn = a + k * sc
    else:
        R, sg = 1.0 / abs(k), (1.0 if k > 0 else -1.0)
        cx, cy = px - sg * R * sa, py + sg * R * ca            # centre: left of the line for a left bend
        vx, vy = xa - cx, ya - cy
        rho = np.hypot(vx, vy)
        u0x, u0y = -sg * (-sa), -sg * ca                       # unit vector centre -> start point
        theta = sg * np.arctan2(u0x * vy - u0y * vx, u0x * vx + u0y * vy)
        sig = R * theta                                        # arc length of the foot point
        sc = np.clip(sig, -2.5, 2.5)
        d_in = sg * (R - rho)
        dirn = a + k * sc
        ex_ = px + (np.sin(a + k * sc) - sa) / k
        ey_ = py - (np.cos(a + k * sc) - ca) / k
        d_out = -(xa - ex_) * np.sin(dirn) + (ya - ey_) * np.cos(dirn)
        d = np.where(np.abs(sig) <= 2.5, d_in, d_out)
    rel = np.asarray(th) - dirn
    ext = half_l * np.abs(np.sin(rel)) + half_w * np.abs(np.cos(rel))
    return half_lane - (np.abs(d) + ext)


def lane_widest_gap(lat, rad, half_lane):
    """Widest free stretch (m) across the lane between the tapes at +-half_lane, given obstacle discs at lateral offsets lat
    (m from the lane centre, + = left) with radii rad. Used to allow the soft wall only when no legal gap exists."""
    iv = sorted((max(float(d) - float(r), -half_lane), min(float(d) + float(r), half_lane)) for d, r in zip(lat, rad)
                if float(d) + float(r) > -half_lane and float(d) - float(r) < half_lane)
    best, edge = 0.0, -half_lane
    for lo, hi in iv:
        best = max(best, lo - edge)
        edge = max(edge, hi)
    return max(best, half_lane - edge)


def side_choice(lat, rad, ref_lat, half_lane, half_w, margin, edge_margin, tie=1.0, pref=0.0):
    """Ordered side choice for a static obstacle that blocks the path (old rpi stage-2 logic: look at both sides, take the freer one; here
    inside the lane FIRST, outside the tape second). lat/rad = obstacle discs of the cross-section (lane frame, + = left); ref_lat = lateral
    offset of the blocker. Free stretches across the lane (tape centre lines at +-half_lane) have room = width - (body width + margins).
    Returns (side, kind, room, cross); tie = side taken when both rooms are equal within 2 cm. kind 'inside' = the footprint fits (side with more room, ties left; cross 0); kind 'outside' = neither
    side fits, side with the SMALLER tape crossing (cross m = -room, the soft pass then crosses by about that much)."""
    need = 2.0 * half_w + margin + edge_margin
    iv = sorted((max(float(d) - float(r), -half_lane), min(float(d) + float(r), half_lane)) for d, r in zip(lat, rad)
                if float(d) + float(r) > -half_lane and float(d) - float(r) < half_lane)
    free, edge = [], -half_lane
    for lo, hi in iv:
        free.append((edge, max(lo, edge)))
        edge = max(edge, hi)
    free.append((edge, half_lane))
    best = {1.0: None, -1.0: None}
    for a_, b_ in free:
        sd = 1.0 if 0.5 * (a_ + b_) > ref_lat else -1.0
        room = (b_ - a_) - need
        if best[sd] is None or room > best[sd][0]:
            best[sd] = (room, 0.5 * (a_ + b_))
    rl = best[1.0][0] if best[1.0] else -need
    rr = best[-1.0][0] if best[-1.0] else -need
    side = (pref or tie) if abs(rl - rr) <= 0.02 else (1.0 if rl > rr else -1.0)      # equal room: the owner's preferred side, else away from the blocker (tie)
    if pref != 0.0 and rl >= 0.0 and rr >= 0.0:
        side = pref                                  # both sides fit the body: the owner's preferred side (avoid_side_preference)
    room = rl if side > 0 else rr
    if max(rl, rr) >= 0.0:
        return side, 'inside', room, 0.0
    return side, 'outside', room, -room


def side_commit_valid(commit, rx, ry, yaw, now, half_l):
    """The committed side holds until the rover has passed the obstacle (its centre is more than half the footprint + 0.3 m behind the
    base_link origin along the heading) or the hold time ran out: no flip-flop while the obstacle is beside the body."""
    if commit is None or now > commit['until']:
        return False
    ahead = math.cos(yaw) * (commit['wx'] - rx) + math.sin(yaw) * (commit['wy'] - ry)
    return ahead > -(half_l + 0.3)


def lane_end_cost(lat, hdg, xe, ye, te, lat_ref=0.8):
    """Lane-keeping cost of an arc end pose (xe, ye, te in base_link). lat / hdg = camera lane cue (rover offset left of the
    lane centre in m, rover heading left of the lane in rad). Returns (|lateral offset of the end|/lat_ref capped at 1, |end heading error|/pi)."""
    lat_e = lat + xe * math.sin(hdg) + ye * math.cos(hdg)
    h_e = math.atan2(math.sin(hdg + te), math.cos(hdg + te))
    return min(abs(lat_e) / lat_ref, 1.0), abs(h_e) / math.pi



TURN_SWING_M = 0.10   # m: a body corner swings out this much while the rover turns toward the lane centre


def lane_leg_ok(wx, wy, wth, pose, line, half_lane, half_l, half_w, margin=0.0):
    """(steps,) bool: the footprint at world poses (wx, wy, wth) stays inside the taped path by `margin`, or at least does not
    go further out than it is at `pose` (so a rover already over the tape may come back in). Same rule as the rollout cut."""
    g0 = float(lane_edge_gap(pose[0], pose[1], pose[2], line, half_lane, half_l, half_w))
    lg = np.atleast_1d(lane_edge_gap(wx, wy, wth, line, half_lane, half_l, half_w))
    ok = (lg >= margin) | (lg >= g0 - 0.01)
    if g0 < margin and lg[-1] > g0 + 0.01:
        ok |= lg >= g0 - TURN_SWING_M       # already over the tape and the leg ends further in: allow the corner swing of the turn
    return ok

class ModeArbiter:
    """ONE owner of /cmd_vel per cycle. Pure logic (no ROS): `select` takes which modes want control and returns the highest-priority one.

    mode          enter (wants control)                                   exit                                         hold / hysteresis
    SAFETY_STOP   no /scan for scan_timeout_s                             a fresh scan                                 none (note() from plan_step)
    NARROW        inside / 1.5 m before a narrow_zones rectangle on the   leaves the zone; v=0 for narrow_stop_release_s  zone entry margin; release = normal planner,
                  previous-goal -> goal line                              on the line hands that cycle to the planner  forward only
    CORRIDOR      both walls fitted, goal along them                      no fit for corridor_hold_s (1.5 s); v=0 for  last command held (slower) while the fit is
                                                                          corridor_release_s while centred -> normal   missing
    HEADING       within goal_tol of a waypoint with a wanted heading     heading within 6 deg or the turn is blocked  none (note() from plan_step)
    RECOVERY      escape waypoint / detour / back-out / closing reflex    its own timers (3.5 s / 14 s / 3 s / 1.2 s)  own timers; never inside NARROW or CORRIDOR
    NORMAL        otherwise (rollout planner, final creep)               a higher mode wants control                  none
    Priority = order of PRIORITY. A mode that keeps v < 0.02 for `release_s` is reported by `stalled`; its owner then hands that cycle to
    the next mode that can move forward (the normal planner, forward arcs only, never a reverse or a spin inside NARROW / CORRIDOR)."""
    PRIORITY = ('SAFETY_STOP', 'NARROW', 'CORRIDOR', 'HEADING', 'RECOVERY', 'NORMAL')

    def __init__(self, release_s=4.0):
        self.mode, self.since, self.release_s, self.zero_since = 'NORMAL', None, release_s, None

    def select(self, now, wants):
        """wants: dict mode -> reason string (truthy) for the modes that want control. Returns (mode, message or None on a change)."""
        for m in self.PRIORITY:
            if wants.get(m):
                return self.note(now, m, str(wants[m]))
        return self.note(now, 'NORMAL', 'nothing else wants control')

    def note(self, now, mode, reason=''):
        msg = None
        if mode != self.mode:
            msg = f'mode: {self.mode} -> {mode} ({reason})'
            self.mode, self.since, self.zero_since = mode, now, None
        return mode, msg

    def stalled(self, now, v):
        """True once the current mode has commanded v < 0.02 for release_s (call once per cycle with the command it publishes)."""
        if v >= 0.02:
            self.zero_since = None
            return False
        if self.zero_since is None:
            self.zero_since = now
        return now - self.zero_since > self.release_s


class LocalPlannerNode(Node):
    """
    Sample-and-score local planner (Dynamic-Window / DWB style, the Nav2 default family).

    Every cycle it:
      1. keeps obstacles in a world-frame memory (the 230 deg LiDAR only sees ahead of the rover, so an
         obstacle that is beside the body must not be forgotten),
      2. rolls out candidate constant-(v, w) arcs over a short horizon,
      3. rejects arcs whose swept rover footprint (0.98 x 0.71 m rectangle) would hit an obstacle
         or that cannot be stopped before the contact point,
      4. picks the arc with the best weighted score of goal progress, end-heading, clearance, speed and a small obstacle-repulsion
         term (the apf_* parameters; they only rank safe arcs, never veto one).

    The old artificial-potential-field force law (APF) is gone; a stall detector still injects an escape
    waypoint for the local-minimum case (report section 4.4).
    """

    # rover footprint in base_link (wheels outermost). Overall 0.98 x 0.71 m (robot_geometry footprint_length / footprint_width; was the 0.954 x 0.733 m document footprint)
    HALF_L = geo('footprint_length', 0.98) / 2.0
    HALF_W = geo('footprint_width', 0.71) / 2.0
    LIDAR_X = geo('lidar_x', 0.28)         # lidar_link offset ahead of base_link

    def __init__(self):
        super().__init__('local_planner_node')
        geo('footprint_length', 0.98, self.get_logger())   # warns once when robot_geometry.yaml is missing
        # Footprint and LiDAR offset as parameters (default = robot_geometry.yaml = the class values above); read once: restart after a change
        self.HALF_L = float(self.declare_parameter('footprint_length', geo('footprint_length', 0.98)).value) / 2.0
        self.HALF_W = float(self.declare_parameter('footprint_width', geo('footprint_width', 0.71)).value) / 2.0
        self.LIDAR_X = float(self.declare_parameter('lidar_x', geo('lidar_x', 0.28)).value)
        self.declare_parameter('max_v', 0.6)               # m/s (firmware full-duty speed 0.74 m/s, V_FULL_DUTY_M_S; was 0.628 m/s at r 0.10 m)
        self.declare_parameter('max_w', 1.4)               # rad/s
        # approach slow-down: v_cap = max(approach_v_min, approach_gain * goal distance). Was 0.12 / 0.9: the rover crawled into
        # every intermediate waypoint (S9 e00 2026-12-02: mean 0.21 m/s). Precise stops (pick, parking) set /speed_limit or drive themselves.
        self.declare_parameter('approach_v_min', 0.15)     # m/s
        self.declare_parameter('approach_gain', 0.9)       # 1/s
        self.declare_parameter('speed_score_w', 0.15)      # rollout score weight of v / max_v
        # Stop accuracy (2026-12-05): the rover stopped 0.20-0.30 m short with 0.15 (rollout picks v = 0 near the goal, then it stops
        # commanding inside the tolerance). 0.07 m: the final creep (CREEP_V 0.06 m/s, goal_tol < dist < 0.6) closes the last decimetres.
        # No overshoot: v_cap floor 0.15 m/s brakes in 0.009 m at max_decel 1.2 m/s^2 (0.014 m at 0.8), the stop command is given 0.07 m before the goal.
        self.declare_parameter('goal_tolerance', 0.07)     # m
        self.declare_parameter('horizon_s', 3.0)
        self.declare_parameter('safety_margin', 0.07)      # m of free space kept around the footprint
        self.declare_parameter('max_decel', 1.2)           # m/s^2 used for the stoppability check
        self.declare_parameter('max_accel', 100.0)         # m/s^2 ramp-up limit (100 = OFF: the 0.8 window starved the rollouts beside obstacles, S9 e00 2026-12-03) on the published forward speed (braking is not limited)
        self.declare_parameter('speed_change_w', 0.0)      # 0 = OFF; rollout score weight of |v - last v| / max_v: holds a steady speed (cmd jumped 0.1<->0.5 each cycle)
        self.declare_parameter('obstacle_memory_s', 1e9)    # whole run (user 2026-12-03): a point goes only when the LiDAR sees its spot empty, or on a pose jump
        self.declare_parameter('pose_jump_reset_m', 1.5)   # pose step between two ticks above this = teleport: drop all world-frame state
        # A 2D LiDAR cannot tell a climbable ramp from a wall. Rectangles [xmin, ymin, xmax, ymax, ...] (world frame)
        # where LiDAR returns are NOT treated as obstacles. Empty by default: nothing about the field layout is assumed.
        # The mission/state-machine layer (or a test) declares a climbable structure here; all-zero = no zone.
        self.declare_parameter('traversable_zones', [0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('lane_topic', '/lane_offset_v2')  # camera lane cue from the colour-agnostic lane_estimator_node
        self.declare_parameter('lane_enabled', True)       # camera lane cue ON: passes s1c 160/160 (archive/2026-12-06/docs/UPDATES.md); LiDAR rollouts still veto unsafe arcs
        # Camera lane cue = soft path guidance: the goal is moved sideways (along the lane normal) by
        #   -(lane_gain * lat + lane_ki * integral(lat dt)), clamped to lane_max_shift,
        # so a waypoint that is off by localisation drift (a slowly varying bias: hence the integral) is pulled back to the lane
        # centre. The LiDAR rollouts still decide what is admissible, so the camera can never steer into an obstacle.
        self.declare_parameter('lane_gain', 1.5)
        self.declare_parameter('lane_ki', 0.4)             # 1/s
        self.declare_parameter('lane_max_shift', 0.8)      # m
        self.declare_parameter('lane_goal_cone', 1.05)     # rad: only when the goal lies roughly along the lane (not a turn-off)
        # Arena boundary: flat [x0, y0, x1, y1, ...] in the odom frame; empty = off. A rollout whose swept footprint comes within
        # boundary_margin_m of an edge, or leaves the polygon, is cut at that point like an obstacle hit; escape waypoints must lie inside.
        self.declare_parameter('boundary_polygon', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('boundary_margin_m', 0.10)
        # Narrow surfaces (bridge deck, ramp): flat [x0, y0, x1, y1, ...] in the odom frame; empty = off. Inside a zone, or within
        # narrow_entry_m before it while the line previous goal -> current goal runs through it, the planner tracks that line (pure
        # pursuit, narrow_lookahead_m, narrow_v m/s), with no rollouts, escapes, detours or reverse arcs. A LiDAR obstacle ahead stops it.
        self.declare_parameter('narrow_zones', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('narrow_entry_m', 1.5)
        self.declare_parameter('narrow_lookahead_m', 0.6)
        self.declare_parameter('look_ext_w', 0.3)          # score penalty (x fraction of look_ext_m left) for an arc whose straight continuation meets an obstacle; 0 = off
        self.declare_parameter('look_ext_m', 1.2)          # m the arc is continued straight for that test
        self.declare_parameter('tape_only_cap_m', 0.8)         # m past the tape margin the soft pass may cross when no LiDAR obstacle is in the lane ahead and no hard arc exists; 0 = off
        self.declare_parameter('rev_accel', 0.25)             # m/s^2 ramp of the reverse speed in and out (0 = off); gentle back-out with a payload on the deck
        self.declare_parameter('narrow_v', 0.25)
        self.declare_parameter('memory_inside_shrink_m', 0.20)  # m: a remembered point deeper than this inside the nominal footprint is a ghost and is dropped. NOT shallower: the real body is smaller than the nominal footprint, a pole touching it lies inside the skin and must be remembered (S9 run 8: 400 s pressed against the decision signpost)
        self.declare_parameter('corridor_hold_s', 1.5)         # s the last corridor command is held (slower) when the wall fit fails for a cycle
        self.declare_parameter('corridor_release_s', 4.0)      # s the corridor may stand still on the centre line before the normal planner gets a forward cycle
        self.declare_parameter('narrow_stop_margin', 0.02)     # m: the swept footprint along the tracked line must come this close to a LiDAR disc to stop it (not safety_margin: a wall beside the body is no obstacle ahead)
        # Sensor-measured centring (narrow_centre.py): the LiDAR returns of the curbs / ramp sides on both sides of the path give the
        # opening centre; the map line is shifted onto it. No good measurement = the map line (as before).
        self.declare_parameter('narrow_centre_enabled', True)
        # Turn-rate speed cap and parking approach cap (approach_limits.py). PoC map 5, 2026-12-07: v 0.6 with w -1.4 at 1.3 m from a parking
        # goal swung the footprint 0.87 m over the tape. An arc with |w| above turn_cap_w_free may not go faster than the line from max_v
        # (at turn_cap_w_free) to turn_cap_v (at max_w). A goal with a wanted heading (/target_heading: parking, pick bay) is approached at
        # most parking_v_cap m/s inside parking_slow_radius_m. Free speed (dash, evading) and reverse arcs are never capped. 0 = off.
        self.declare_parameter('turn_cap_w_free', 0.9)           # rad/s: turn rate up to which max_v is allowed (0 = no turn cap)
        self.declare_parameter('turn_cap_v', 0.2)                # m/s: speed cap at max_w
        # Lateral-acceleration cap: v * |w| <= max_lat_accel (m/s^2; 0 = off). PoC maps 2/4 2026-12-08: the first bend was entered at
        # v 0.6 / w 0.7 (0.42 m/s^2), the body swung wide, the bottom camera lost the tape and the rover left the lane.
        self.declare_parameter('max_lat_accel', 0.25)
        self.declare_parameter('parking_slow_radius_m', 2.5)     # m: distance to a goal with a wanted heading inside which parking_v_cap applies (0 = off)
        self.declare_parameter('parking_v_cap', 0.3)             # m/s
        # Tilt-gated tape recording (tilt_gate.py): no tape point is recorded while |pitch| or |roll| from /imu/data exceeds tape_tilt_angle_rad,
        # the pitch rate exceeds tape_tilt_rate_rad_s, or the planner's own tilted flag is set, and for tape_tilt_settle_s after.
        self.declare_parameter('tape_tilt_gate', True)
        self.declare_parameter('tape_tilt_angle_rad', 0.05)
        self.declare_parameter('tape_tilt_rate_rad_s', 0.15)
        self.declare_parameter('tape_tilt_settle_s', 0.8)
        self.declare_parameter('sensor_use_log_s', 30.0)         # period of the "sensor use:" log line (also written at shutdown); 0 = off
        self.declare_parameter('narrow_half_gap_m', 0.60)         # m: opening centre to each inner edge (1.2 m bridge). Used for one-sided fits
        self.declare_parameter('narrow_gap_tol_m', 0.20)          # m: a two-sided gap this far from 2 x half gap is not the opening
        self.declare_parameter('narrow_meas_min_pts', 4)          # returns needed on a side
        self.declare_parameter('narrow_meas_ahead_m', 2.0)        # m: look this far ahead of the rover for the opening
        self.declare_parameter('narrow_shift_alpha', 0.4)         # low-pass gain of the measured shift per cycle
        self.declare_parameter('narrow_shift_hold_s', 2.0)        # s the last measured shift is held when the measurement drops out
        self.declare_parameter('narrow_max_shift_m', 0.40)        # m: largest shift of the map line
        self.declare_parameter('narrow_enter_tol_m', 0.08)        # m: before the zone, a measured offset above this slows the approach
        self.declare_parameter('narrow_enter_v', 0.08)            # m/s: approach speed while the rover is off the measured centre
        self.declare_parameter('narrow_guard_stop_m', 0.15)       # m: a sensed point this close ahead of the nose, in the footprint, stops and backs off
        self.declare_parameter('narrow_guard_margin_m', 0.03)     # m: margin added to the half width of the guard corridor
        self.declare_parameter('narrow_guard_back_m', 0.25)       # m: back-off distance before a retry
        self.declare_parameter('narrow_guard_retries', 2)         # back-off retries before the guard holds the stop
        self.declare_parameter('narrow_stall_s', 2.0)             # s: commanded >= 0.1 m/s but measured below narrow_stall_v: counts as a hit
        self.declare_parameter('narrow_stall_v', 0.03)            # m/s: measured speed below this is standing still
        # Staging before a narrow zone (narrow_staging.py, 2026-12-08): drive to a point on the bridge axis, turn there (flat ground), stand
        # still, measure the opening, re-align sideways, then hand over to the line tracker. Never a turn on the ramp.
        self.declare_parameter('narrow_stage_enabled', True)
        self.declare_parameter('narrow_stage_dist_m', 1.2)         # m: staging point before the ramp foot (zone entry edge), on the axis
        self.declare_parameter('narrow_stage_trigger_m', 4.0)      # m: staging starts when the rover is this close to the zone and the goal is at / past it
        self.declare_parameter('narrow_stage_tol_m', 0.06)         # m: measured offset of the opening centre that counts as aligned
        self.declare_parameter('narrow_stage_measure_s', 1.0)      # s: stand still this long and measure
        self.declare_parameter('narrow_stage_measure_timeout_s', 4.0)   # s: no measurement by then: go on with the map line
        self.declare_parameter('narrow_stage_max_tries', 3)        # re-align S-moves before going on
        self.declare_parameter('narrow_stage_retries', 2)          # back-to-staging retries (guard hit / bad state) before the hold
        self.declare_parameter('narrow_stage_hold_s', 15.0)        # s: hold after the retries are used up, then one more round
        self.declare_parameter('narrow_stage_meas_ahead_m', 2.5)   # m: look-ahead of the staging measurement
        self.declare_parameter('narrow_stage_retreat_max_m', 3.0)  # m: no retreat to the staging point from deeper than this on the deck
        self.declare_parameter('narrow_stage_bad_yaw_deg', 25.0)   # deg: in the zone a heading error above this sends the rover back out
        self.declare_parameter('narrow_stage_bad_cross_m', 0.22)   # m: in the zone an offset from the tracked line above this sends it back out
        self.declare_parameter('narrow_ramp_pitch_rad', 0.08)      # rad: pitch above this = on the ramp
        self.declare_parameter('narrow_ramp_w_max', 0.15)          # rad/s: yaw rate limit on the ramp (the slope allows no turning)
        self.declare_parameter('narrow_stop_release_s', 4.0)   # s a narrow-mode stop may hold on a straight line before the normal planner gets that cycle (forward arcs only)
        # Repulsion SCORE TERM inside the rollout score (user 2026-12-03). The planner is NOT APF (retired): the apf_* names only keep the
        # old term name. For each arc end the score loses apf_w * tanh(u / 5), where u = sum over remembered obstacles within apf_range_m of
        # gain * (1/d - 1/apf_range_m)^2 and d = distance from the arc end to the obstacle centre minus HALF_W (min 0.05 m). The gain runs
        # from apf_front_gain (obstacle straight ahead of the rover) to apf_rear_gain (straight behind), so obstacles behind / beside rank
        # arcs harder than obstacles in front: the rover prefers arcs that move past an obstacle. It never vetoes an arc: only the hard
        # footprint and stop rules do.
        self.declare_parameter('apf_enabled', True)
        self.declare_parameter('apf_w', 0.6)               # score weight of the repulsion
        self.declare_parameter('apf_range_m', 1.5)         # obstacles farther than this from the arc end do not push
        self.declare_parameter('apf_front_gain', 0.5)      # obstacle straight ahead of the rover
        self.declare_parameter('apf_rear_gain', 2.0)       # obstacle straight behind (beside = the mean)
        # steering limit: an arc whose turn rate differs from the last one by more than w_slew pays steeply, so it is used only when
        # no gentler safe arc exists (never a hard filter: that could leave no safe arc). Not applied while evading a mover.
        self.declare_parameter('early_detour', True)       # overtake / parked lean without waiting for the 6 s stall (2026-12-03)
        self.declare_parameter('w_slew', 0.5)              # rad/s per planner cycle
        # blocked-nose recovery (2026-12-08, map 2 barrel deadlock): reverse straight first, then one committed side
        self.declare_parameter('rev_commit_enabled', True)
        self.declare_parameter('rev_commit_trigger_m', 0.35)     # m: nose gap below this (rover still) starts the straight reverse
        self.declare_parameter('rev_commit_turn_clear_m', 0.70)  # m: nose gap wanted after the reverse (room to turn)
        self.declare_parameter('rev_commit_max_m', 1.0)          # m: longest straight reverse
        self.declare_parameter('rev_commit_min_m', 0.15)         # m: less free room behind than this = no reverse
        self.declare_parameter('rev_commit_still_s', 1.5)        # s the rover must stand still before the reverse starts
        self.declare_parameter('rev_commit_max_tries', 3)        # reverses per obstacle (90 s window), then the old escape logic
        self.declare_parameter('side_hold_s', 12.0)              # s the side chosen after the reverse is kept (no left / right flip)
        self.declare_parameter('side_commit_max_s', 90.0)        # s a side commitment is renewed while the same obstacle still blocks
        self.declare_parameter('evade_hold_s', 2.5)        # s the evade stays latched (mover predicted from its last measured state) after the measured track is lost
        self.declare_parameter('line_follow_enabled', False)     # steer at a point ON the line previous waypoint -> current waypoint (pure pursuit); off = steer at the waypoint point (sim default)
        self.declare_parameter('line_lookahead_m', 1.0)          # m ahead of the rover's projection on the leg; within this of the waypoint the waypoint itself
        self.declare_parameter('line_follow_min_leg_m', 1.0)     # legs shorter than this are not line-followed
        self.declare_parameter('lane_score_w', 1.0)        # rollout score weight of the arc END offset from the lane centre (0 = off); needs the lane cue
        self.declare_parameter('lane_score_hw', 0.5)       # same for the arc end heading versus the lane direction
        # Competition map (2026-12-15, no painted guide line): venue YAML with the arena boundary (hard cut) and SOFT prior walls (soft_map.py).
        # A soft wall only subtracts soft_map_w * penalty (0..1) from an arc's score; the LiDAR clearance term alone is worth up to 0.7 + far_clear_w.
        self.declare_parameter('soft_map_file', '')             # '' = off
        self.declare_parameter('corridor_width_m', 0.0)         # > 0: soft walls of a corridor this wide along the route (owner 2026-12-18)
        self.declare_parameter('corridor_route_file', '')       # route yaml the corridor follows (rover_bringup passes route_file)
        self.declare_parameter('soft_map_w', 0.25)              # moderate: well below the LiDAR clearance term; LiDAR / ultrasonics keep the hard veto
        self.declare_parameter('soft_map_range_m', 0.30)        # m between the body edge and a soft wall where the cost starts
        # LiDAR scan tilt gate: while |pitch| or |roll| from /imu/data is above this the scan is ignored (no insert, no clearing): ramp ends and the
        # 30 mm uneven blocks tilt the scan plane. 0 = off. (The older nose-down range gate pitch_gate_deg stays; this one is symmetric and has roll.)
        self.declare_parameter('scan_tilt_gate_deg', 0.0)
        # IMU level at start (owner 2026-12-19): the roll / pitch of the first tilt_zero_s seconds count as level (tilt_zero.py); every tilt gate here uses the
        # difference. False = raw IMU tilt (simulator).
        self.declare_parameter('tilt_zero_at_start', False)
        self.declare_parameter('tilt_zero_s', 1.0)
        self.declare_parameter('tilt_zero_max_deg', 12.0)
        self.declare_parameter('lane_max_abs_lat', 0.9)    # m: a reported offset beyond this would put the rover outside the lane: ignore
        # Lane edge = HARD path constraint (2026-12-03: the rover must stay on the path while it avoids). From the camera lane cue a lane
        # centre line is kept in the world frame (held lane_edge_hold_s after the cue drops: an obstacle being passed hides the tape).
        # A rollout whose swept footprint comes closer than lane_edge_margin_m to a tape CENTRE line is cut there like an obstacle hit,
        # unless it is already that close at the start (then it may only get better). 0.05 = just off the tape (half width 0.045): with 0.0 the
        # footprint could reach the tape centre (S9 e00 2026-12-03); 0.08 left no room to pass cone_2 in the 1.76 m two-tape lane.
        self.declare_parameter('lane_edge_enabled', True)
        self.declare_parameter('lane_half_width', 0.88)    # m: tape centre lines from the lane centre (ASSUMED arena, tools/sim/gen_course_tape.py)
        self.declare_parameter('lane_edge_margin_m', 0.05)
        self.declare_parameter('squeeze_pad_use_m', 0.03)  # m of the LiDAR cluster pad (0.05) the cone side may use in a cone-vs-tape squeeze
        self.declare_parameter('lane_edge_hold_s', 60.0)   # cap only: the hold is by DISTANCE (lane_edge_hold_m)
        # 2026-12-04: an 8 s TIME hold expired while the rover stood waiting for a mover / dodging, then nothing kept it in the
        # lane (S3 lane_out 1.15-1.46 m). The held edge now lasts until the rover drove lane_edge_hold_m past the last sighting.
        self.declare_parameter('lane_edge_hold_m', 3.0)
        self.declare_parameter('lane_edge_stale_cone', 0.6)  # rad: a HELD lane edge (cue lost) is ignored when the goal bearing differs from the edge direction by more (U-turn apex); 0 = off
        # Lane tracing (senior's advice 2026-12-04): with a known lane and a far goal, aim at the lane centre lane_carrot_m ahead along
        # the lane arc instead of straight at the goal (a far waypoint around a curve pulled the rover to the inside, into a cone).
        self.declare_parameter('lane_carrot_m', 2.5)     # 0 = off
        # Soft wall (user 2026-12-04): while an obstacle sits in the lane ahead (x 0..lane_soft_ahead_m, |y| < lane_half_width), the
        # rover may cross the tape by at most lane_soft_cap_m past the normal margin, paying lane_soft_w per m of excursion. The lane
        # can be narrower than rover + cone (S11 cone on the centre line), so a hard wall leaves only standing still.
        self.declare_parameter('lane_soft_cap_m', 0.25)   # 0.15 left no forward arc past a centre cone (planner cone ~5 cm wider than true); the excursion penalty keeps the real crossing near the minimum (0.12 m in the course sim)
        self.declare_parameter('tape_curvature', True)  # lane curvature from a circle fit to the tape map (else the heading history)
        self.declare_parameter('goal_chord_curvature', True)  # bend prior from a goal well off the lane direction (no tape fit); only with an obstacle ahead in the lane (Gazebo S1c uturns without cones: max_dev 0.39 -> 0.53 when always on)
        self.declare_parameter('gap_aim', True)          # shift the goal into the legal gap beside the static obstacles ahead (lane arc known)
        self.declare_parameter('lane_soft_ahead_m', 2.5)
        self.declare_parameter('lane_soft_w', 4.0)
        # Standing still is not free (2026-12-04, S11 cone livelock measured): with the goal > 1 m away a v=0 candidate pays this, else
        # its clearance and repulsion (apf_*) terms (it does not approach anything) beat every slow forward arc and the rover waits forever.
        self.declare_parameter('stand_still_pen', 0.4)
        # Cross a mover band fast (user 2026-12-04): an arc whose crossing enters a band with the door OPEN, or any arc while the
        # rover is inside a band, earns cross_speed_w * v / max_v, so the time spent in the mover's path is short.
        self.declare_parameter('cross_speed_w', 1.0)
        self.declare_parameter('lane_cue_timeout_s', 0.5)
        self.declare_parameter('scan_timeout_s', 0.6)
        self.declare_parameter('corridor_mode', True)
        self.corridor_mode = True
        self.declare_parameter('ultrasonic_enabled', True)
        self.declare_parameter('ultrasonic_mem_s', 2.0)
        self.declare_parameter('ultrasonic_range_max_use_m', 1.8)
        self.declare_parameter('ultrasonic_point_radius_m', 0.05)
        self.declare_parameter('ultrasonic_clear_margin_m', 0.12)
        self.declare_parameter('ultrasonic_min_range', geo('ultrasonic_min_range', 0.05))
        self.declare_parameter('ultrasonic_max_range', geo('ultrasonic_max_range', 2.5))
        self.declare_parameter('ultrasonic_z', geo('ultrasonic_z', 0.365))
        self.declare_parameter('chassis_length', geo('chassis_length', 0.75))
        self.declare_parameter('chassis_width', geo('chassis_width', 0.45))
        self.declare_parameter('ultrasonic_corner_inset_x', geo('ultrasonic_corner_inset_x', 0.04))
        self.declare_parameter('ultrasonic_corner_inset_y', geo('ultrasonic_corner_inset_y', 0.03))
        self.declare_parameter('ultrasonic_rear_inset_x', geo('ultrasonic_rear_inset_x', 0.03))
        self.declare_parameter('ultrasonic_fl_yaw', geo('ultrasonic_fl_yaw', 0.7854))
        self.declare_parameter('ultrasonic_fr_yaw', geo('ultrasonic_fr_yaw', -0.7854))
        self.declare_parameter('ultrasonic_rl_yaw', geo('ultrasonic_rl_yaw', 2.3562))
        self.declare_parameter('ultrasonic_rr_yaw', geo('ultrasonic_rr_yaw', -2.3562))
        self.declare_parameter('ultrasonic_rear_yaw', geo('ultrasonic_rear_yaw', 3.1416))
        self.declare_parameter('ultrasonic_fov', geo('ultrasonic_fov', 0.5236))
        self.declare_parameter('ultrasonic_topics', [f'/ultrasonic/{n}' for n in ULTRASONIC_NAMES])

        self.us_enabled = bool(self.get_parameter('ultrasonic_enabled').value)
        self.us_mem_s = float(self.get_parameter('ultrasonic_mem_s').value)
        self.us_max_use_m = float(self.get_parameter('ultrasonic_range_max_use_m').value)
        self.us_pt_r = float(self.get_parameter('ultrasonic_point_radius_m').value)
        self.us_clear_margin_m = float(self.get_parameter('ultrasonic_clear_margin_m').value)
        self.us_min_range = float(self.get_parameter('ultrasonic_min_range').value)
        self.us_z = float(self.get_parameter('ultrasonic_z').value)
        self.us_fov = float(self.get_parameter('ultrasonic_fov').value)
        self.us_mem = UltrasonicMemory(cell_size=0.06)
        self.us_pending = {}
        self.us_latest = {}  # name -> (range_m, t_sec)
        self.us_poses = self._build_us_poses()      # tunnel: two parallel walls -> centre between them and drive straight      # s without /scan -> hold still  # s: an older /lane_offset_v2 sample is stale (the estimator stopped): not used

        self.max_v = self.get_parameter('max_v').value
        self.max_w = self.get_parameter('max_w').value
        self.approach_v_min = float(self.get_parameter('approach_v_min').value)
        self.approach_gain = float(self.get_parameter('approach_gain').value)
        self.speed_score_w = float(self.get_parameter('speed_score_w').value)
        self.goal_tol = self.get_parameter('goal_tolerance').value
        # lowest turn rate of the turn on the spot at a heading waypoint (rad/s). 0.25 = sim value; the real skid-steer may need more
        # duty to break away in a pivot (rover_params.yaml, ASSUMED until the pivot breakaway calibration)
        self.declare_parameter('pivot_enabled', True)         # False: never turn on the spot (owner 2026-12-18: pivots stall on high-grip floor); turns are forward arcs only
        self.declare_parameter('avoid_side_preference', 'none')   # 'none' | 'left' | 'right': side tried first around a static obstacle when BOTH sides are passable (owner 2026-12-19: left); the other side only when this one is too narrow
        self.declare_parameter('grid_path_enabled', False)    # A* over the LiDAR memory when the goal corridor is blocked; ignores tape: on only without lane tape (real rover yaml)
        self.declare_parameter('grid_path_res_m', 0.1)        # m per grid cell (8 x 8 m grid around the rover)
        self.declare_parameter('grid_path_lookahead_m', 1.2)
        self.declare_parameter('grid_path_pivot_rad', 0.6)    # rad: route bearing above this = turn on the spot first  # m along the route: the point the rollouts steer to
        self.declare_parameter('min_drive_v', 0.06)          # m/s: a smaller forward command is raised to this (motor breakaway; 0 = off)
        self.declare_parameter('no_escape_near_goal_m', 0.5)  # m: no stall escape leg this close to the goal
        self.declare_parameter('final_hold_lat_m', 0.35)   # m: within 0.8 m of a goal and this far beside it, drive straight on (0 = off)
        self.declare_parameter('heading_min_w', 0.25)
        self.heading_min_w = float(self.get_parameter('heading_min_w').value)
        self.hd_stall_t = None
        self.hd_back_from = None
        self.lane_w = self.get_parameter('lane_score_w').value
        self.lane_hw = self.get_parameter('lane_score_hw').value
        if not self.get_parameter('lane_enabled').value:
            self.lane_w = self.lane_hw = 0.0               # lane switch off (launch arg lane_enabled:=false): no lane term at all
        self.T = self.get_parameter('horizon_s').value
        self.margin = self.get_parameter('safety_margin').value
        self.a_dec = self.get_parameter('max_decel').value
        self.a_acc = float(self.get_parameter('max_accel').value)
        self.speed_change_w = float(self.get_parameter('speed_change_w').value)
        self.mem_s = self.get_parameter('obstacle_memory_s').value
        self.pose_jump_m = float(self.get_parameter('pose_jump_reset_m').value)
        z = list(self.get_parameter('traversable_zones').value)
        self.zones = [tuple(z[i:i + 4]) for i in range(0, len(z) - 3, 4) if any(abs(v) > 1e-9 for v in z[i:i + 4])]
        self.boundary, err = parse_boundary(self.get_parameter_or('boundary_polygon', Parameter('boundary_polygon', Parameter.Type.DOUBLE_ARRAY, [])).value)   # unset = off
        if err:
            self.get_logger().error(err)
        self.boundary_margin = float(self.get_parameter('boundary_margin_m').value)
        self.soft_segs = None
        self.soft_w = float(self.get_parameter('soft_map_w').value)
        self.soft_range = float(self.get_parameter('soft_map_range_m').value)
        self.scan_tilt_lim = math.radians(float(self.get_parameter('scan_tilt_gate_deg').value))
        self.scan_tilted = False
        self.tilt_zero = (TiltZero(float(self.get_parameter('tilt_zero_s').value), float(self.get_parameter('tilt_zero_max_deg').value), self.get_logger())
                          if self.get_parameter('tilt_zero_at_start').value else None)
        self._cmd_moving = False
        self.side_pref = pref_value(self.get_parameter('avoid_side_preference').value)
        segs, bnd = load_optional_map(self.get_parameter('soft_map_file').value)     # '' = off; a bad file stops the node at start on purpose
        self.map_segs = segs               # venue-map walls only (NOT the virtual route corridor): known static structure for the mover veto
        if segs is not None:
            self.soft_segs = segs
            if self.boundary is None and bnd:
                self.boundary, err = parse_boundary(bnd)
                if err:
                    self.get_logger().error(err)
            self.get_logger().info(f'Soft map ON: {len(self.soft_segs)} soft wall segments, weight {self.soft_w}, boundary {"set" if self.boundary is not None else "off"} from {self.get_parameter("soft_map_file").value}')
        else:
            self.get_logger().info('Soft map OFF (map_file empty): waypoints + LiDAR + ultrasonics only, no soft walls, no boundary')
        cw_ = float(self.get_parameter('corridor_width_m').value)
        rf_ = str(self.get_parameter('corridor_route_file').value)
        if cw_ > 0.0 and rf_:
            import yaml
            with open(os.path.expanduser(rf_)) as f_:
                wps_ = [(float(w[0]), float(w[1])) for w in (yaml.safe_load(f_) or {}).get('waypoints', [])]
            cs_ = corridor_segments(wps_, cw_)
            self.soft_segs = cs_ if self.soft_segs is None else np.vstack([self.soft_segs, cs_])
            self.get_logger().info(f'Route corridor ON: {cw_:.2f} m wide soft walls along {len(wps_)} waypoints of {rf_} '
                                   f'({len(cs_)} segments, weight {self.soft_w}; LiDAR / ultrasonics keep the hard veto, avoidance may cross them)')
        self.narrow = parse_rects(self.get_parameter_or('narrow_zones', Parameter('narrow_zones', Parameter.Type.DOUBLE_ARRAY, [])).value)
        self.narrow_on = False             # narrow-surface mode active (logged on change)
        self.narrow_line = None            # ((ax, ay), (bx, by)) line being tracked
        self.narrow_stop_t = None          # time the narrow-mode stop began (None = not stopped)
        self.nshift = LineShift()          # measured lateral shift of the narrow line (narrow_centre.py)
        self.nguard = BackoffGuard()       # stop / back off / retry for narrow + corridor mode
        self.stage = NarrowStaging()       # staging before a narrow zone (narrow_staging.py)
        self.stage_latch = None            # zone already staged for this crossing
        self.stage_msg = ''
        self.nar_last = (0.0, 0.0)         # (cross, herr) of the last narrow-mode cycle
        self.stall_t = None                # time the commanded motion started to produce no measured speed
        self.guard_msg_t = -1e9
        self._contact = False              # a LiDAR point touches / lies inside the footprint (set by _best_arc_once)
        self.cor_last = None               # (corridor command, time) of the last cycle in which both walls fitted
        self.arbiter = ModeArbiter(float(self.get_parameter('corridor_release_s').value))
        self.prev_target = None            # (x, y): the goal before the current one (start of the line to track)
        self.line_start = None             # (x, y): rover pose when the first waypoint arrived (start of the first leg)
        self.line_log_t = -1e9
        self.add_on_set_parameters_callback(self._params_cb)   # the mission layer may declare the bridge/ramp zone at run time
        self.rev_cycles = 0
        self.meas_speed, self.prev_pose_t = 0.0, None
        self.heading = None                # (x, y, yaw): final heading wanted at the waypoint (x, y), from /target_heading
        self.dyn_last_raw = None
        self.yield_state, self.yield_t0 = 'GO', 0.0
        self.yield_seen_t = 0.0
        self.evading = False
        self.evade_hold_s = float(self.get_parameter('evade_hold_s').value)
        self.evade_ghost = None            # last measured intruder track (x, y, vx, vy, r, t): predicted at constant velocity during the hold
        self.evade_last_t = -1e9           # last time a MEASURED intruder was seen
        self.unmeasured_ok_after = 0.0     # until this time an UNMEASURED track cannot start a stop (it already timed out once: a wall edge)
        self.cl_hist = []                  # (t, wx, wy, cx, cy): nearest scan point straight ahead + centroid of its cluster
        self.far_clear_w = 0.4
        self.dyn_rejects = 0
        self.unc_off_until = 0.0           # ladder step 1: until then unmeasured tracks get no 'could move' region
        self.hold = None                   # (t0, cause) of the current stop
        self.dyn_pad = 0.20                # m extra radius around a moving obstacle (prediction error)
        self.yield_resume_t = -1e9
        self.movers = []                   # mover_model.Mover: band (where it has been seen) + bounce prediction, kept 25 s
        self.in_band = False               # rover footprint inside a mover band this tick
        # crossing_wait.py (user design 2026-12-05): watch a mover that crosses the path from a stop, learn its period, dash through the band
        self.cw = self._new_cw()
        self.cw_dec = CwDecision()
        self.cw_static = []                # (x, y) of movers found static at rest: not made movers again
        self.yaw_rate_hist = []            # (t, |yaw rate| rad/s) of the last 4 s: no mover is measured while the rover turns
        self.mover_lim = MoverLimits()
        self.unsure_near = False           # an unsure mover (class limit within mover_unsure_deg) is within mover_unsure_range_m: speed cap
        self.declare_parameter('yield_fsm', False)   # old stop-wait-resume FSM (replaced by the band + door model)
        # Mover definition (mover_definition.py, user 2026-12-06). movers_enabled False (PoC): /dynamic_obstacles is ignored, no track,
        # band, wait or dash exists; every obstacle is an ordinary LiDAR-memory obstacle.
        self.declare_parameter('movers_enabled', False)
        self.declare_parameter('mover_min_diameter_m', 0.1)       # m: compact cluster size, smallest
        self.declare_parameter('mover_max_diameter_m', 0.8)       # m: compact cluster size, largest
        self.declare_parameter('mover_view_half_angle_rad', math.radians(geo('lidar_fov_deg', 230.0) / 2.0) - 0.2)  # rad: the cluster must lie within this bearing of the LiDAR axis (fully in view): half the LiDAR view minus 0.2 rad (was 1.2 for the 160 deg view)
        self.declare_parameter('mover_view_max_range_m', 5.8)     # m: ... and within this range
        self.declare_parameter('mover_corridor_margin_m', 1.0)    # m beyond the lane half width where a mover still counts
        self.declare_parameter('mover_max_rover_turn_rad_s', 0.35) # rad/s: no mover is measured while the rover turns faster than this (Block 2b: 0.3 -> 0.35, the tracker compensates slower turns)
        self.declare_parameter('mover_min_disp_m', 0.3)           # m: net displacement ...
        self.declare_parameter('mover_min_span_s', 1.0)           # s: ... within at least this time
        self.declare_parameter('mover_min_speed', 0.10)           # m/s (Block 2b: was 0.15; the tracker's slowest mover is 0.10)
        self.declare_parameter('mover_max_speed', 0.6)            # m/s
        self.declare_parameter('mover_max_step_speed', 1.2)       # m/s: a single step between two sightings above this = the track jumped (ID swap)
        self.declare_parameter('mover_max_dir_spread_deg', 30.0)  # deg: spread of the step directions
        self.declare_parameter('mover_max_path_rms_m', 0.12)      # m: rms of the straight-line fit of the path
        self.declare_parameter('mover_cross_min_deg', 37.0)       # deg: crossing class starts (angle between mover velocity and rover heading)
        self.declare_parameter('mover_cross_max_deg', 143.0)      # deg: crossing class ends; beyond = head-on = static obstacle
        self.declare_parameter('mover_unsure_deg', 8.0)           # deg: within this of a class limit = unsure (slow, band shut, no dash)
        self.declare_parameter('mover_unsure_speed_cap', 0.25)    # m/s: speed cap while an unsure mover is within mover_unsure_range_m
        self.declare_parameter('mover_unsure_range_m', 3.0)       # m
        self.declare_parameter('mover_unsure_hold_s', 20.0)       # s: an unsure mover that stays unsure this long becomes a static obstacle
        # Mover zones (mover_zone.py, Block 2 2026-12-23): with movers_enabled true and route waypoints whose name holds mover_zone_tag,
        # the mover stack runs only on the legs to those waypoints; elsewhere the planner is exactly the movers-off PoC planner.
        self.declare_parameter('mover_path_horizon_s', 4.0)       # s: a mover is relevant when its predicted track meets the planned path within this
        self.declare_parameter('mover_path_look_m', 6.0)          # m: length of the planned path (command arc on a curve) the movers are checked against
        self.declare_parameter('mover_zone_tag', 'dynamic zone')  # case-insensitive substring of a route waypoint name; '' = no zones
        self.declare_parameter('mover_zone_route_file', '')       # route yaml with the tags; '' = corridor_route_file (rover_bringup: route_file)
        self.declare_parameter('mover_zone_match_m', 0.25)        # m: /target_waypoint within this of a tagged waypoint = in the zone
        rfz_ = str(self.get_parameter('mover_zone_route_file').value) or str(self.get_parameter('corridor_route_file').value)
        zpts_ = tagged_points(load_route_waypoints(rfz_), str(self.get_parameter('mover_zone_tag').value))
        self.mover_gate = MoverZoneGate(zpts_, float(self.get_parameter('mover_zone_match_m').value))
        self.movers_active = False         # per tick: the mover stack runs (movers_enabled and, with zones, in a zone)
        if zpts_:
            self.get_logger().info(f'Mover zones: {len(zpts_)} tagged waypoints in {rfz_} ({zpts_}); movers run only on the legs to them'
                                   + ('' if self.get_parameter('movers_enabled').value else ' (movers_enabled is false: zones have no effect)'))

        self.dt = 0.15
        self.steps = int(round(self.T / self.dt))
        self.v_samples = np.array([0.0, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60]) * (self.max_v / 0.6)
        fr = np.array([0.02, 0.05, 0.10, 0.18, 0.28, 0.4, 0.55, 0.7, 0.85, 1.0])   # dense near 0 for corridors
        self.w_samples = np.concatenate([-self.max_w * fr[::-1], [0.0], self.max_w * fr])
        self.rev_v = -0.15

        self.current_pose = None
        self.target_waypoint = None
        self.obstacles = []
        self.mem = {}                      # cell -> (wx, wy, t_last_seen): raw LiDAR points in the world frame
        self.scan_pts = np.zeros((0, 2))   # latest scan in base_link
        self.scan_raw = None               # (angle_min, angle_increment, ranges) of the latest scan, lidar frame
        self.scan_t = None                 # node-clock time of the latest scan
        self.scan_gated_t = None           # node-clock time of the latest scan that the tilt gate ignored (feeds the scan watchdog only)
        self.scan_pose = None              # /pose (x, y, yaw) when the latest scan arrived
        self.scan_new = False              # the latest scan has not been put into the world memory yet
        self.CELL = 0.06
        self.PT_R = 0.04                   # radius given to every LiDAR point

        self.lane_lat_err = 0.0
        self.lane_hdg_err = 0.0
        self.lane_conf = 0.0
        self.lane_t = -1e9                 # node-clock time of the last /lane_offset_v2 sample
        self.lane_hist = []               # recent (lat, hdg) samples: the camera is only trusted while it is self-consistent

        self.lane_shift = 0.0              # m, low-passed lateral goal correction from the camera
        self.lane_cost_cue = None          # (lat, hdg) while the lane cue is in use this cycle, else None
        self.lane_line = None              # (px, py, a, kappa, t) lane centre in the world frame from the camera cue
        self.lane_line_hist = []           # (s travelled, a) samples for the curvature estimate
        self.odo_s = 0.0                   # m travelled (pose steps), for the curvature estimate
        self.odo_last = None
        self.lane_int = 0.0                # m*s, integral of the camera lateral offset (leaks away while the camera is not usable)
        self.last_plan_t = None
        self.prev_w = 0.0
        self.prev_v = 0.0
        self.prev_v_t = None
        # Skid-steer scrub: the rover turns slower than commanded (measured ~0.65x in sim; real 6WD skid-steers vary with
        # ground). The rollouts assume the commanded w is achieved, so the achieved/commanded yaw-rate ratio is learned
        # from the IMU heading and the command is scaled by its inverse (feed-forward, slow low-pass, clamped).
        self.yaw_gain = 1.0
        self.last_cmd = (0.0, 0.0)         # (v, w) actually sent last cycle
        self.last_yaw = None               # (yaw, t)
        self.progress_ref = None           # (distance, time)
        self.escape_goal = None            # (x, y, expiry_time)
        self.arrived = None                # (x, y): waypoint with a heading requirement that the rover has reached (latched)
        self.creep_ref = None              # (dist, t): final-approach creep progress reference
        self.creep_t = -1e9                # last time the final creep was commanded
        self.backout_until = 0.0           # after a stall escape: reverse arcs are candidates until this time
        self.backout_plan = None           # geometric back-off: dict(x0, y0, dist, side, why); ends when the distance is driven (or backout_until passes)
        self.bo_counts = {}                # per blocking obstacle (0.5 m world cell): (geometric back-offs so far, last time)
        self._bo_ctx = None                # (goal_b, obs, pose) of the last planning tick, for _hold_account
        self.detour = None                 # (side, expiry): lean the goal bearing to one side to pass an obstacle that sits on the goal line
        self.gap_shift = 0.0               # smoothed sideways goal shift into the legal gap (_gap_aim)
        self.side_commit = None            # ordered side choice (side_choice): dict(side, kind, wx, wy, until) held until the obstacle is passed
        self.approach_cap = 0.0            # m/s cap while a static obstacle blocks the path within 1.5 m of the nose (0 = none)
        self.early_start_t = -1e9          # time of the last early lean-past detour start
        self.rev_commit = None             # straight reverse before a detour: dict(x0, y0, dist, side, t0, tmax)
        self.rc_counts = {}                # obstacle cell -> (reverses started, time)
        self.side_lock = SideLock()        # side chosen at the reverse, held side_hold_s
        self.grid_wp = None                # grid path waypoint (base_link) this cycle, or None
        self.still_since = None            # time the rover has been standing still since
        self.early_block_until = 0.0       # no early static lean before this time (the last lean ended in the cycle it started)
        self.early_detours = []            # (time, dist_goal) of early lean-past detours started in the last 20 s (futility check)

        self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        # Tape map (user 2026-12-03): every confirmed tape point the camera saw is kept in the world frame for the whole run and is a
        # WALL for the footprint, also behind and beside the rover where the camera cannot see.
        self.declare_parameter('tape_map_enabled', True)
        self.declare_parameter('tape_confirm_hits', 3)        # frames that must see a cell before it is a wall (2 = a 70-130 ms glare artefact, audit)
        self.declare_parameter('tape_view_x', [0.8, 2.2])      # m ahead: band the camera reliably sees (cells there that stay unseen fade)
        self.declare_parameter('tape_view_hfov', geo('camera_hfov', 1.229))        # rad, camera horizontal FOV (camera_node 16:9 stub)
        # tape_view_down: the tape comes from the DOWNWARD front camera (launch argument down_camera): a cell fades only when it lies in that camera's
        # ground footprint (camera_down_* in robot_geometry.yaml, 20 px kept free at the image border) AND in the band tape_view_down_x.
        self.declare_parameter('tape_view_down', False)
        self.declare_parameter('tape_view_down_x', [0.65, 1.9])   # m ahead: band the down camera reliably sees (ground x 0.57-2.2 m at the default mount)
        self.declare_parameter('map_save_dir', '~/.ros/igvc_maps')   # after the run: map saved here (kept, never read back)
        self.tape = {}                     # cell -> [x, y, hits, last seen]
        self.pose_hist = []                # (stamp, x, y, yaw) for placing tape points at their image time
        self.create_subscription(PointCloud2, '/lane_tape_points', self.tape_cb, 10)
        self.create_subscription(PoseStamped, '/target_waypoint', self.wp_cb, 10)
        self.create_subscription(ObstacleList, '/obstacle_list', self.obs_cb, 10)
        self.declare_parameter('grid_side_hold_s', 8.0)   # s: a grid path side, once chosen, is kept this long (refreshed while used)
        self.declare_parameter('scan_min_intensity', 0.0)   # 0 = off; returns weaker than this are dropped (ground graze of a tilted LiDAR)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        for nm, topic in zip(ULTRASONIC_NAMES, list(self.get_parameter('ultrasonic_topics').value)):
            self.create_subscription(Range, topic, lambda m, n=nm: self.ultrasonic_cb(n, m), qos_profile_sensor_data)
        self.declare_parameter('pitch_gate_deg', 1.0)      # (was 4.0: at 3.9 deg the 0.15 m-high scan plane meets the floor 2.2 m ahead, S1 ramp exit phantoms) nose down by more than this: ignore LiDAR returns beyond pitch_range_gate (floor hits); 0 = off
        self.pitch_gate_deg = float(self.get_parameter('pitch_gate_deg').value)
        self.lidar_h = geo('wheel_radius', 0.09) + 0.05    # scan plane height above the support plane (URDF lidar_joint)
        self.gate_r = math.inf                             # current range gate (from /imu/data pitch)
        self.pitch_hist = []                               # last ~1 s of IMU pitch samples (rad)
        self.tilt_gate = TiltGate()
        self.sensor_use = SensorUse()
        self.n_us_obs = 0                                  # rows at the END of the obstacle array that come from the ultrasonic memory
        self._cut = set()                                  # sources that cut a candidate arc this cycle (sensor_use)
        self._shadow = False                               # True while the re-plan without the ultrasonic points runs
        self.goal_has_heading = False                      # the current goal carries a /target_heading (parking, pick bay)
        self.tilted = False                                # pitched or rocking: the scan plane sweeps static walls, so they look like movers
        self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        if self.tilt_zero is not None:
            self.create_subscription(Twist, '/cmd_vel', self._cmd_seen_cb, 10)     # only to end the tilt-zero window when the rover is first commanded to move
        su_s_ = float(self.get_parameter('sensor_use_log_s').value)
        if su_s_ > 0.0:
            self.create_timer(su_s_, self._log_sensor_use)
        self.create_subscription(Vector3, self.get_parameter('lane_topic').value, self.lane_cb, 10)
        # moving obstacles: world-frame tracks with a velocity estimate; rollouts are scored against where each one WILL be
        self.dyn_tracks = []               # dicts x, y, vx, vy, r, t (world frame)
        self.dyn_pending = None            # latest /dynamic_obstacles message not yet consumed
        self.create_subscription(ObstacleList, '/dynamic_obstacles', self.dyn_cb, 10)
        self.speed_limit = 0.0             # m/s from /speed_limit (<= 0 means no limit)
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.create_subscription(Vector3, '/target_heading', self.heading_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float32, '/speed_limit', self.speed_limit_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # /planner_pause (latched): True = another node (the vision grasp) drives /cmd_vel; the planner then publishes nothing
        self.paused = False
        # /estop (std_msgs/Bool): True = latched by the safety source / test harness / the Mega (serial_bridge_node merges both). While True the
        # planner publishes a zero /cmd_vel and holds; on False it plans again from the current pose.
        self.estop = False
        self.create_subscription(Bool, '/estop', self.estop_cb, 10)
        self.create_subscription(Bool, '/planner_pause', self.pause_cb,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_timer(0.1, self.plan_step)   # 10 Hz
        self.get_logger().info('LocalPlannerNode (rollout planner with obstacle memory) running at 10 Hz.')

    # ---------------------------------------------------------------- callbacks
    def _params_cb(self, params):
        for p in params:
            if p.name == 'traversable_zones':
                z = [float(v) for v in p.value]
                self.zones = [tuple(z[i:i + 4]) for i in range(0, len(z) - 3, 4) if any(abs(v) > 1e-9 for v in z[i:i + 4])]
            elif p.name == 'boundary_polygon':
                poly, err = parse_boundary(p.value)
                if err:
                    return SetParametersResult(successful=False, reason=err)
                self.boundary = poly
            elif p.name == 'boundary_margin_m':
                self.boundary_margin = float(p.value)
            elif p.name == 'soft_map_w':
                self.soft_w = float(p.value)
            elif p.name == 'avoid_side_preference':
                self.side_pref = pref_value(p.value)
            elif p.name == 'scan_tilt_gate_deg':
                self.scan_tilt_lim = math.radians(float(p.value))
            elif p.name == 'narrow_zones':
                self.narrow = parse_rects(p.value)
            elif p.name == 'ultrasonic_enabled':
                self.us_enabled = bool(p.value)
            elif p.name == 'ultrasonic_mem_s':
                self.us_mem_s = float(p.value)
            elif p.name == 'ultrasonic_range_max_use_m':
                self.us_max_use_m = float(p.value)
            elif p.name == 'ultrasonic_point_radius_m':
                self.us_pt_r = float(p.value)
            elif p.name == 'ultrasonic_clear_margin_m':
                self.us_clear_margin_m = float(p.value)
            elif p.name == 'ultrasonic_min_range':
                self.us_min_range = float(p.value)
            elif p.name == 'ultrasonic_fov':
                self.us_fov = float(p.value)
            elif p.name in ('chassis_length', 'chassis_width', 'ultrasonic_corner_inset_x', 'ultrasonic_corner_inset_y',
                            'ultrasonic_rear_inset_x', 'ultrasonic_fl_yaw', 'ultrasonic_fr_yaw',
                            'ultrasonic_rl_yaw', 'ultrasonic_rr_yaw', 'ultrasonic_rear_yaw'):
                self.us_poses = self._build_us_poses(override={p.name: float(p.value)})
        return SetParametersResult(successful=True)

    def _boundary_gap(self, x, y, th, pose):
        """Footprint-to-boundary gap along a base-frame rollout (x, y, th) from world pose (rx, ry, yaw). Positive = inside."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return footprint_polygon_gap(self.boundary, pose[0] + c * x - s * y, pose[1] + s * x + c * y, pose[2] + th, self.HALF_L, self.HALF_W)

    def _lane_ok(self, wx, wy, wth, pose):
        """(steps,) bool: the footprint at world poses (wx, wy, wth) stays inside the taped path (or does not go further out than it is
        at `pose`). All True when no lane is known. Same rule as the rollout cut, so a recovery move never aims out of the path."""
        if self.lane_line is None or not self.get_parameter('lane_edge_enabled').value:
            return np.ones(np.shape(wx), dtype=bool)
        return lane_leg_ok(wx, wy, wth, pose, self.lane_line[:4], float(self.get_parameter('lane_half_width').value),
                           self.HALF_L, self.HALF_W, float(self.get_parameter('lane_edge_margin_m').value))

    def _escape_in_bounds(self, rx, ry, ang, yaw=None):
        """True when a straight 1.5 m escape leg at world bearing `ang` keeps the footprint inside the boundary by the margin and
        inside the taped path."""
        st = np.arange(1, 16) * 0.1
        wx, wy, wth = rx + st * math.cos(ang), ry + st * math.sin(ang), np.full(st.shape, ang)
        now = self.get_clock().now().nanoseconds * 1e-9
        if (self.lane_line is None and self.get_parameter('lane_edge_enabled').value and self.lane_conf >= 0.5
                and now - self.lane_t < 10.0):
            return False      # on a taped path whose edge is not known right now: no sideways escape leg (S9 e00: one crossed the tape)
        if not bool(np.all(self._lane_ok(wx, wy, wth, (rx, ry, ang if yaw is None else yaw)))):
            return False
        yaw0 = ang if yaw is None else yaw
        tape = self._tape_pts(rx, ry, yaw0)
        if tape.shape[0]:
            rel = ang - yaw0
            g = self._clearance(st * math.cos(rel), st * math.sin(rel), np.full(st.shape, rel), tape)
            g0 = float(self._clearance(np.zeros(1), np.zeros(1), np.full(1, rel), tape)[0])    # same heading as the leg (audit)
            if bool(np.any((g < float(self.get_parameter('lane_edge_margin_m').value)) & (g < g0 - 0.01))):
                return False                                 # the leg would cross remembered tape
        if self.boundary is None:
            return True
        gap = footprint_polygon_gap(self.boundary, wx, wy, wth, self.HALF_L, self.HALF_W)
        return bool(gap.min() >= self.boundary_margin)

    def pause_cb(self, msg):
        self.paused = bool(msg.data)

    def speed_limit_cb(self, msg):
        self.speed_limit = float(msg.data)

    def pose_cb(self, msg):
        self.current_pose = msg
        q = msg.pose.orientation
        self.pose_hist = (self.pose_hist + [(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, msg.pose.position.x, msg.pose.position.y,
                                             math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))])[-100:]

    TAPE_CELL = 0.05

    def tape_cb(self, msg):
        if not self.get_parameter('tape_map_enabled').value or not self.pose_hist:
            return
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t_, px, py, pyaw = min(self.pose_hist, key=lambda e: abs(e[0] - st))
        if abs(t_ - st) > 0.15:
            return                                         # no pose at the image time: placing the points would smear them
        if self.get_parameter('tape_tilt_gate').value and self.tilt_gate.tilt_at(st):
            # the camera projects onto the flat floor; on a ramp / while rocking that plane is wrong. Nothing is recorded and nothing fades.
            self.sensor_use.add('tape_skipped_tilt')
            return
        self.sensor_use.add('tape_frames')
        P = point_cloud2.read_points_numpy(msg, field_names=('x', 'y'))
        now = self.get_clock().now().nanoseconds * 1e-9
        c, s = math.cos(pyaw), math.sin(pyaw)
        seen = set()
        for bx, by in P:
            wx, wy = px + c * bx - s * by, py + s * bx + c * by
            key = (int(wx // self.TAPE_CELL), int(wy // self.TAPE_CELL))
            if key in seen:
                continue
            seen.add(key)
            e = self.tape.get(key)
            if e is None:
                self.tape[key] = [float(wx), float(wy), 1, now]
            else:
                e[0] += 0.3 * (wx - e[0]); e[1] += 0.3 * (wy - e[1]); e[2] = min(e[2] + 1, 10); e[3] = now
        # A cell inside the band the camera sees well that this frame did NOT confirm loses a hit (a false tape fades). A cell next
        # to a LiDAR obstacle is skipped: the lane estimator drops tape hidden behind obstacles, so 'not seen' there is no evidence.
        down = bool(self.get_parameter('tape_view_down').value) and camera_ground_view is not None
        x0, x1 = self.get_parameter('tape_view_down_x' if down else 'tape_view_x').value
        th = math.tan(0.45 * float(self.get_parameter('tape_view_hfov').value))
        mem = np.array([m[:2] for m in self.mem.values()]) if self.mem else np.zeros((0, 2))
        for key, e in list(self.tape.items()):
            if key in seen or now - e[3] < 1.0:
                continue
            dx, dy = e[0] - px, e[1] - py
            bx, by = dx * c + dy * s, -dx * s + dy * c
            if down:
                if not (x0 <= bx <= x1 and bool(camera_ground_view(
                        bx, by, geo('camera_down_x', 0.24), geo('camera_down_y', 0.145), geo('camera_down_z', 0.30), geo('camera_down_pitch', 0.611),
                        geo('camera_down_hfov', 1.4), geo('camera_down_width_px', 640), geo('camera_down_height_px', 360), 20.0))):
                    continue
            elif not (x0 <= bx <= x1 and abs(by) <= bx * th):
                continue
            if mem.shape[0] and float(np.min(np.hypot(mem[:, 0] - e[0], mem[:, 1] - e[1]))) < 0.5:
                continue
            e[2] -= 1
            if e[2] <= 0:
                del self.tape[key]

    def _tape_pts(self, rx, ry, yaw, radius=3.5):
        """Confirmed tape cells within radius, in base_link as (n, 3) discs of radius 0 (the _clearance format)."""
        if not self.tape or not self.get_parameter('tape_map_enabled').value:
            return np.zeros((0, 3))
        k = int(self.get_parameter('tape_confirm_hits').value)
        arr = np.array([e[:2] for e in self.tape.values() if e[2] >= k])
        if arr.shape[0] == 0:
            return np.zeros((0, 3))
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = arr[:, 0] - rx, arr[:, 1] - ry
        bx, by = dx * c + dy * s, -dx * s + dy * c
        sel = np.hypot(bx, by) < radius
        return np.stack([bx[sel], by[sel], np.zeros(int(sel.sum()))], axis=1)

    def _gap_aim(self, obs, rx, ry, yaw):
        """Sideways goal shift (m, + = left of the lane direction) towards the legal gap beside the static obstacles ahead. The lane cue is
        off while something sits in front of the nose, so a cone on the INNER side of a bend let the rover drift to the outer tape, where
        no hard arc was left and the soft pass crossed the tape by up to 0.7 m although the outer gap was legal (course sim 2026-12-05).
        Free interval for the rover CENTRE across the lane = tape limits minus every obstacle inflated by half width and margins. Zero while
        the centre is already inside one, or when no legal interval exists (the soft-pass rules decide that case)."""
        if self.lane_line is None or not obs.shape[0] or not self.get_parameter('gap_aim').value:
            return 0.0
        hl = float(self.get_parameter('lane_half_width').value)
        ahead = obs[(obs[:, 0] > -0.2) & (obs[:, 0] < float(self.get_parameter('lane_soft_ahead_m').value) + 0.5)]
        if not ahead.shape[0]:
            return 0.0
        c, s_ = math.cos(yaw), math.sin(yaw)
        wx, wy = rx + c * ahead[:, 0] - s_ * ahead[:, 1], ry + s_ * ahead[:, 0] + c * ahead[:, 1]
        line = self.lane_line[:4]
        lat, _ = lane_lat_along(wx, wy, line)
        keep = np.abs(lat) < hl + 0.1
        if not bool(np.any(keep)):
            return 0.0
        lat, rad = lat[keep], ahead[keep, 2]
        me = float(lane_lat_along([rx], [ry], line)[0][0])
        lim = hl - self.HALF_W              # raw gap (body centre limits, no margins): the margins are what the shift centres inside
        pad = self.HALF_W
        iv = sorted((float(d) - float(r) - pad, float(d) + float(r) + pad) for d, r in zip(lat, rad))
        free, lo = [], -lim
        for a_, b_ in iv:
            if a_ > lo:
                free.append((lo, min(a_, lim)))
            lo = max(lo, b_)
        if lo < lim:
            free.append((lo, lim))
        need = self.margin + float(self.get_parameter('lane_edge_margin_m').value)
        free = [(a_, b_) for a_, b_ in free if b_ - a_ > need]
        if not free:
            return 0.0
        cm_ = self.side_commit
        if cm_ is not None and cm_['kind'] == 'inside' and side_commit_valid(cm_, rx, ry, yaw, self.get_clock().now().nanoseconds * 1e-9, self.HALF_L):
            ref_ = float(lane_lat_along([cm_['wx']], [cm_['wy']], line)[0][0])
            same_ = [f for f in free if (0.5 * (f[0] + f[1]) - ref_) * cm_['side'] > 0.0]
            free = same_ or free                                 # hold the chosen side's gap, aim at its centre
        a_, b_ = min(free, key=lambda f: 0.0 if f[0] <= me <= f[1] else min(abs(me - f[0]), abs(me - f[1])))
        if b_ - a_ < 0.3:
            tgt = 0.5 * (a_ + b_)           # narrow gap: its middle keeps both margins
            if abs(me - tgt) < 0.04:
                return 0.0
        else:
            tgt = min(max(me, a_ + 0.1), b_ - 0.1)
        return max(-0.8, min(0.8, tgt - me))

    def _tape_curvature(self, px, py, a, rx, ry):
        """Lane curvature (1/m, + = bends left) from a circle fit to the confirmed tape cells around the rover (own tape map, no new
        topic). One side only (the tapes are concentric in a bend): the side with more cells. The lane radius is the tape circle radius
        -/+ half the lane width. None when the map holds too little tape or the circle does not fit. Replaces the lagging heading-
        history curvature at a bend entry (it read 0.05 in a R 1.5 U-turn that needs 0.67; course sim 2026-12-05)."""
        if not self.tape or not self.get_parameter('tape_map_enabled').value:
            return None
        hits = int(self.get_parameter('tape_confirm_hits').value)
        arr = np.array([e[:2] for e in self.tape.values() if e[2] >= hits])
        if arr.shape[0] < 10:
            return None
        arr = arr[np.hypot(arr[:, 0] - rx, arr[:, 1] - ry) < 3.5]
        ca, sa = math.cos(a), math.sin(a)
        lat = -(arr[:, 0] - px) * sa + (arr[:, 1] - py) * ca
        hl = float(self.get_parameter('lane_half_width').value)
        best = None
        for sgn in (1.0, -1.0):
            side = arr[(lat * sgn > 0.5 * hl) & (lat * sgn < 1.6 * hl)]
            if side.shape[0] >= 10 and (best is None or side.shape[0] > best[1].shape[0]):
                best = (sgn, side)
        if best is None:
            return None
        ts, pts = best
        along = (pts[:, 0] - px) * ca + (pts[:, 1] - py) * sa
        if float(along.max() - along.min()) < 1.2:
            return None
        A = np.column_stack([2.0 * pts[:, 0], 2.0 * pts[:, 1], np.ones(pts.shape[0])])
        b = pts[:, 0] ** 2 + pts[:, 1] ** 2
        try:
            sol = np.linalg.lstsq(A, b, rcond=None)[0]
        except np.linalg.LinAlgError:
            return None
        cx, cy = float(sol[0]), float(sol[1])
        r2 = float(sol[2]) + cx * cx + cy * cy
        if r2 <= 0.0:
            return None
        Rt = math.sqrt(r2)
        rms = float(np.sqrt(np.mean((np.hypot(pts[:, 0] - cx, pts[:, 1] - cy) - Rt) ** 2)))
        if rms > 0.05:
            return None
        if Rt > 30.0:
            return 0.0                                       # straight
        cs = 1.0 if (-(cx - px) * sa + (cy - py) * ca) > 0.0 else -1.0
        Rl = Rt + hl if cs == ts else Rt - hl                # tape on the centre's side = inner tape
        if Rl < 0.6:
            return None
        return max(-0.8, min(0.8, cs / Rl))

    def save_map(self):
        """After the run: obstacle memory and tape map to <map_save_dir>/map_<time>.csv (kind,x,y in odom). Kept, never read back."""
        try:
            d = os.path.expanduser(str(self.get_parameter('map_save_dir').value))
            os.makedirs(d, exist_ok=True)
            path = os.path.join(d, time.strftime('map_%Y%m%d_%H%M%S.csv'))
            with open(path, 'w') as f:
                f.write('# local_planner_node map, odom frame. kind: obstacle (LiDAR memory) / tape (confirmed tape cells)\nkind,x,y\n')
                for m in self.mem.values():
                    f.write('obstacle,%.3f,%.3f\n' % (m[0], m[1]))
                k = int(self.get_parameter('tape_confirm_hits').value)
                for e in self.tape.values():
                    if e[2] >= k:
                        f.write('tape,%.3f,%.3f\n' % (e[0], e[1]))
            print(f'local_planner_node: map saved to {path} ({len(self.mem)} obstacle cells, {len(self.tape)} tape cells)', flush=True)
        except Exception as ex:
            print(f'local_planner_node: map not saved: {ex}', flush=True)

    def wp_cb(self, msg):
        if self.target_waypoint is None and self.line_start is None and self.current_pose is not None:
            self.line_start = (self.current_pose.pose.position.x, self.current_pose.pose.position.y)
        if self.target_waypoint is None or math.hypot(
            msg.pose.position.x - self.target_waypoint.pose.position.x,
            msg.pose.position.y - self.target_waypoint.pose.position.y,
        ) > 0.20:
            if self.target_waypoint is not None:
                self.prev_target = (self.target_waypoint.pose.position.x, self.target_waypoint.pose.position.y)
            self.progress_ref = None
            self.escape_goal = None
            self.detour = None
            self.rev_commit = None
            self.side_lock.clear()
            self.arrived = None
            self.creep_ref = None
        self.target_waypoint = msg

    def heading_cb(self, msg):
        self.heading = (float(msg.x), float(msg.y), float(msg.z))

    def obs_cb(self, msg):
        self.obstacles = msg.obstacles

    def dyn_cb(self, msg):
        if not self.movers_active:
            self.dyn_pending = None
            return                       # movers off: /dynamic_obstacles is not used
        cur = [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles]
        if cur == self.dyn_last_raw:
            return                       # dynamic_obstacle_node re-sends its last detection (lidar frame) for ~1.5 s: stale, not a sighting
        self.dyn_last_raw = cur
        self.dyn_pending = cur

    def _new_cw(self):
        """crossing_wait with the rover footprint, the LiDAR view (robot_geometry lidar_fov_deg) and the LiDAR offset."""
        return CrossingWait(self.HALF_L, self.HALF_W, self.dyn_pad, self.margin, self.max_v, self.a_acc,
                            fov_half=math.radians(geo('lidar_fov_deg', 230.0) / 2.0), lidar_x=self.LIDAR_X)

    def _planned_path(self, rx, ry, yaw):
        """mover_relevance.planned_path of the last command (the arc on a curve, else the line to the target waypoint)."""
        tw_ = self.target_waypoint
        return planned_path(rx, ry, yaw, self.last_cmd[0], self.last_cmd[1],
                            None if tw_ is None else (tw_.pose.position.x, tw_.pose.position.y),
                            float(self.get_parameter('mover_path_look_m').value))

    def _mover_limits(self):
        g = lambda n: float(self.get_parameter(n).value)      # noqa: E731
        return MoverLimits(min_diameter_m=g('mover_min_diameter_m'), max_diameter_m=g('mover_max_diameter_m'),
                           view_half_angle_rad=g('mover_view_half_angle_rad'), view_max_range_m=g('mover_view_max_range_m'),
                           corridor_margin_m=g('mover_corridor_margin_m'), max_rover_turn_rad_s=g('mover_max_rover_turn_rad_s'),
                           min_disp_m=g('mover_min_disp_m'), min_span_s=g('mover_min_span_s'), min_speed=g('mover_min_speed'),
                           max_speed=g('mover_max_speed'), max_step_speed=g('mover_max_step_speed'),
                           max_dir_spread_deg=g('mover_max_dir_spread_deg'), max_path_rms_m=g('mover_max_path_rms_m'),
                           cross_min_deg=g('mover_cross_min_deg'), cross_max_deg=g('mover_cross_max_deg'), unsure_deg=g('mover_unsure_deg'))

    def _judge_track(self, tr, rx, ry, yaw, now):
        """mover_definition.judge for a track with a >= 4 point world history: -> Verdict."""
        lim = self.mover_lim
        wh = motion_window(tr['wh'], lim.min_span_s, lim.min_disp_m)     # the window judge() uses: the rover turn is taken over it
        c, s = math.cos(yaw), math.sin(yaw)
        bx = c * (tr['x'] - rx) + s * (tr['y'] - ry) - self.LIDAR_X
        by = -s * (tr['x'] - rx) + c * (tr['y'] - ry)
        turn = max([r for t_, r in self.yaw_rate_hist if t_ >= wh[0][0]] + [0.0])
        lane = (self.lane_lat_err, self.lane_conf) if now - self.lane_t < 1.0 else None
        place = place_ok(tr['x'], tr['y'], (rx, ry, yaw), self.boundary, lane, float(self.get_parameter('lane_half_width').value), lim)
        return judge(wh, 2.0 * tr.get('r0', 0.1), math.atan2(by, bx), math.hypot(bx, by), turn, place, yaw, lim)

    def _update_dyn(self, rx, ry, yaw, now):
        """Track /dynamic_obstacles (lidar frame) in the world frame. A 2D LiDAR sees a different arc of a cylinder as the viewpoint
        changes, so a centroid measured from a MOVING rover drifts like the rover itself. Velocity is therefore learned only while the
        rover is (nearly) stationary: a new track is 'unmeasured' (vok False) until it has 4 such updates. A track survives 3 s
        without a detection."""
        if self.last_yaw is not None and 1e-3 < now - self.last_yaw[1] < 0.5:
            self.yaw_rate_hist.append((now, abs(math.atan2(math.sin(yaw - self.last_yaw[0]), math.cos(yaw - self.last_yaw[0]))) / (now - self.last_yaw[1])))
        while self.yaw_rate_hist and now - self.yaw_rate_hist[0][0] > 4.0:
            self.yaw_rate_hist.pop(0)
        tw_ = self.target_waypoint
        act_, chg_ = self.mover_gate.update(bool(self.get_parameter('movers_enabled').value),
                                            None if tw_ is None else (tw_.pose.position.x, tw_.pose.position.y), busy=self.cw.active)
        self.movers_active = act_
        if chg_ is not None and self.mover_gate.has_zones:
            self.get_logger().info(f'Mover zone {chg_}: mover stack ' + ('ON (dynamic section)' if act_ else 'OFF (PoC planner)'))
        if not act_:
            if self.dyn_tracks or self.movers:
                self.dyn_tracks, self.movers = [], []      # as the movers-off PoC planner (the closing probe adds its tracks after this)
            if chg_ == 'EXIT':
                # a stale WATCH / WAIT decision would keep publishing v = 0 after the zone ends: reset crossing_wait completely
                self.cw = self._new_cw()
                self.cw_dec = CwDecision()
                self.unsure_near = False
                self.dyn_pending = None
            return
        self.mover_lim = self._mover_limits()
        c, s = math.cos(yaw), math.sin(yaw)
        still = self.meas_speed < 0.08 and not self.tilted   # tilted scan plane: wall hit points shift, no velocity learning
        if still and self.last_yaw is not None and now - self.last_yaw[1] > 1e-3:
            # last_yaw still holds the previous tick's (yaw, t) here: it is overwritten later in the same tick
            yaw_rate = abs(math.atan2(math.sin(yaw - self.last_yaw[0]), math.cos(yaw - self.last_yaw[0]))) / (now - self.last_yaw[1])
            still = yaw_rate < 0.15                     # turning on the spot also sweeps the LiDAR arc: no velocity learning
        if self.dyn_pending is not None:
            for ox, oy, orad in self.dyn_pending:
                if math.hypot(ox, oy) > self.gate_r:
                    continue                 # nose down: floor beyond the ramp end, not an object
                bx = ox + self.LIDAR_X
                if on_straight_wall(self.scan_pts, bx, oy):
                    continue                 # piece of a long straight wall: its centroid slides with the rover, not a mover
                wx, wy = rx + c * bx - s * oy, ry + s * bx + c * oy
                if any(z[0] <= wx <= z[2] and z[1] <= wy <= z[3] for z in self.zones):
                    continue                 # ramp / bridge edge seen by the LiDAR: not a mover
                best, bd = None, 0.8
                for tr in self.dyn_tracks:
                    d = math.hypot(wx - tr['x'], wy - tr['y'])
                    if d < bd and tr['t'] != now:
                        best, bd = tr, d
                if best is None:
                    self.dyn_tracks.append(dict(x=wx, y=wy, vx=0.0, vy=0.0, r=max(orad, 0.2), r0=orad, t=now, n=1, ns=0, vok=False, ref=(wx, wy, now), a0=(wx, wy, now), stat=False))
                else:
                    if still:
                        m0 = best.setdefault('m0', (wx, wy, now))   # first still sample: net displacement check below
                        rx0, ry0, rt0 = best['ref']
                        span = now - rt0
                        if span >= 0.4:                        # velocity from a 0.4 s+ baseline: centroid jitter / span stays small
                            vx, vy = (wx - rx0) / span, (wy - ry0) / span
                            sp = math.hypot(vx, vy)
                            if sp > 2.0:
                                vx, vy = vx * 2.0 / sp, vy * 2.0 / sp
                            if best['vok'] and math.hypot(vx - best['vx'], vy - best['vy']) > 0.25:
                                best['vok'], best['ns'] = False, 1           # it turned round or changed speed: measure again
                                best['m0'] = (wx, wy, now)
                            a = 0.5 if best['ns'] >= 1 else 1.0
                            best['vx'] += a * (vx - best['vx']); best['vy'] += a * (vy - best['vy'])
                            best['ns'] += 1
                            best['ref'] = (wx, wy, now)
                            best['vt'] = now
                            # Net displacement must agree with the velocity: a wall fragment whose centroid jitters between
                            # neighbouring fragments gets 0.2 m/s from 0.4 s baselines but does not go anywhere (S1 tunnel 2026-12-01).
                            mspan = now - m0[2]
                            disp = math.hypot(wx - m0[0], wy - m0[1])
                            sp_est = math.hypot(best['vx'], best['vy'])
                            moved = disp >= max(self.VOK_MIN_DISP, self.VOK_DISP_FRAC * sp_est * mspan)
                            if best['ns'] >= 3 and moved:
                                best['vok'] = True
                            elif best['vok'] and mspan >= 2.0 and not moved:
                                best['vok'], best['ns'] = False, 1           # velocity not borne out by its position: unmeasured again
                                best['m0'] = (wx, wy, now)
                    else:
                        best.pop('m0', None)
                        best['ref'] = (wx, wy, now)             # moving rover: restart the baseline, keep the old velocity
                    best.update(x=wx, y=wy, r=max(orad, 0.2), r0=orad, t=now, n=best['n'] + 1)
                    # Static while DRIVING (2026-12-03, S1 cones+barrels: 7 unmeasured cone/barrel tracks kept 'could move' regions
                    # and stopped the rover 16 s): velocity is learned only while the rover stands still, so a cone seen while driving
                    # never got measured. A track that stays within STATIC_TRACK_R of where it was first seen for STATIC_TRACK_S
                    # (world frame, so rover motion does not matter) is static: the LiDAR memory points describe it.
                    a0 = best.setdefault('a0', (wx, wy, now))
                    if math.hypot(wx - a0[0], wy - a0[1]) > self.STATIC_TRACK_R:
                        best['a0'], best['stat'] = (wx, wy, now), False
                    elif now - a0[2] >= self.STATIC_TRACK_S and best['n'] >= 6:
                        best['stat'] = True
            self.dyn_pending = None
        self.dyn_tracks = [t for t in self.dyn_tracks if now - t['t'] < 3.0]
        self._update_movers(now, rx, ry, yaw)

    DYN_MEM_S = 30.0         # s: memory life of points that arrived near a moving track
    STATIC_TRACK_R = 0.25    # m: a track staying this close to its first sighting ...
    STATIC_TRACK_S = 1.5     # s: ... for this long (and >= 6 sightings) is static, also while the rover drives
    # (MOVER_MIN_V 0.15 replaced by the mover_min_speed parameter, Block 2b)
    MOVER_ASSOC_M = 0.8      # m: a detection this close to a mover's predicted position belongs to it

    def _spot_ray(self, wx, wy, rx, ry, yaw):
        """ray_state of the world spot (wx, wy) in the latest raw scan ('unseen' outside the 6 m / lidar_fov_deg view minus 0.1 rad)."""
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * (wx - rx) + s * (wy - ry) - self.LIDAR_X, -s * (wx - rx) + c * (wy - ry)
        rng, brg = math.hypot(bx, by), math.atan2(by, bx)
        if abs(brg) > math.radians(geo('lidar_fov_deg', 230.0) / 2.0) - 0.1 or not 0.3 <= rng <= 6.0 or self.scan_raw is None:
            return 'unseen'
        return ray_state(self.scan_raw[2], self.scan_raw[0], self.scan_raw[1], brg, rng)

    def _vacated(self, wx, wy, rx, ry, yaw):
        """True when the LiDAR beams pass clearly THROUGH (wx, wy): the spot is empty now. A gap between the sparse points of a wall
        seen at a shallow angle is not 'through' (1 deg beams are ~0.3 m apart along such a wall: S9 e00 tunnel wall became a mover)."""
        return self._spot_ray(wx, wy, rx, ry, yaw) == 'through'

    def _occupied(self, wx, wy, rx, ry, yaw):
        """True when a LiDAR beam returns at (wx, wy)."""
        return self._spot_ray(wx, wy, rx, ry, yaw) == 'hit'

    def _update_movers(self, now, rx=0.0, ry=0.0, yaw=0.0):
        """Feed the mover models. A track becomes a mover when its velocity was measured with the rover still, OR (rover driving)
        when it moved a net >= 0.45 m along a straight line over >= 1.2 s and the scan shows nothing at its old spot
        (motion_from_history + _vacated). Any other fresh detection close to a mover's predicted position updates that mover's
        position only: the mover stays tracked while the rover drives (its direction then follows its positions: turns are seen)."""
        for tr in self.dyn_tracks:
            if tr.get('syn') or tr['t'] != now:
                continue
            wh = tr.setdefault('wh', [])
            wh.append((now, tr['x'], tr['y']))
            while wh and now - wh[0][0] > HIST_KEEP_S:
                wh.pop(0)                    # Block 2b: 2.5 -> 6 s, a slow mover needs 3 s for the 0.3 m of the definition
            sp = math.hypot(tr['vx'], tr['vy'])
            measured = (tr['vok'] and sp >= float(self.get_parameter('mover_min_speed').value) and tr['n'] >= 6
                        and not self._static_at(tr['x'], tr['y'], now))
            if measured and tr.get('mover') is None:
                ox, oy = wh[0][1], wh[0][2]
                if math.hypot(tr['x'] - ox, tr['y'] - oy) >= 0.3 and self._occupied(ox, oy, rx, ry, yaw):
                    measured = False         # its old spot still returns: a wall fragment whose centroid hops, not a mover
            if not measured and tr.get('mover') is None:
                mv_ = motion_from_history(wh)
                w0_ = motion_window(wh, MOVE_SPAN_S, MOVE_DISP_M)[0]      # start of the window motion_from_history used
                if (mv_ is not None and self._vacated(w0_[1], w0_[2], rx, ry, yaw)
                        and not self._static_at(tr['x'], tr['y'], now)):
                    tr['vx'], tr['vy'] = mv_
                    tr['vt'] = now
                    measured = True
            m = tr.get('mover')
            if m is None or m not in self.movers:
                m, bd = None, self.MOVER_ASSOC_M
                for mv in self.movers:
                    px, py, _ = mv.predict(now, np.zeros(1))
                    d = math.hypot(tr['x'] - px[0], tr['y'] - py[0])
                    if d < bd:
                        m, bd = mv, d
            if m is None and measured and any(math.hypot(tr['x'] - sx, tr['y'] - sy) < 0.8 for sx, sy in self.cw_static):
                measured = False             # found static while the rover stood still (crossing_wait)
            verdict = None
            if m is None and measured:
                verdict = self._judge_track(tr, rx, ry, yaw, now) if len(wh) >= 4 else None
                if verdict is None or not verdict.ok:
                    measured = False         # not a mover by the definition (mover_definition.py): an ordinary obstacle
                    tr['stat'] = True
                    if verdict is not None:
                        self.get_logger().info(f'mover: rejected at ({tr["x"]:.2f},{tr["y"]:.2f}): {verdict.reason}', throttle_duration_sec=2.0)
                elif on_map_wall(tr['x'], tr['y'], tr.get('r0', 0.1), self.map_segs):
                    measured = False         # on a wall of the venue map: known static structure, not a mover
                    tr['stat'] = True
                    self.get_logger().info(f'mover: rejected at ({tr["x"]:.2f},{tr["y"]:.2f}): on a venue-map wall', throttle_duration_sec=2.0)
                else:
                    # geometry against the PLANNED path (mover_relevance.py, owner 2026-12-23): the arc of the command on a curve
                    path_ = self._planned_path(rx, ry, yaw)
                    rel_, pyaw_ = relevance(tr['x'], tr['y'], tr['vx'], tr['vy'], path_, self.HALF_W, tr['r'], self.dyn_pad,
                                            float(self.get_parameter('mover_path_horizon_s').value))
                    if rel_ == 'ignore':
                        measured = False     # moving away / parallel outside the corridor: not a mover (LiDAR memory keeps its points)
                        self.get_logger().info(f'mover: ignored at ({tr["x"]:.2f},{tr["y"]:.2f}): does not meet the planned path', throttle_duration_sec=2.0)
                    elif rel_ == 'along' or (verdict.cls == 'static' and classify_direction(tr['vx'], tr['vy'], pyaw_, self.mover_lim) == 'static'):
                        measured = False     # head-on or same way along the path: treated as a static obstacle (LiDAR memory)
                        tr['stat'] = True
                        self.get_logger().info(f'mover: at ({tr["x"]:.2f},{tr["y"]:.2f}) moves along the path: treated as a static obstacle', throttle_duration_sec=2.0)
                    elif classify_direction(tr['vx'], tr['vy'], pyaw_, self.mover_lim) == 'unsure':
                        verdict.cls = 'unsure'
                    else:
                        verdict.cls = 'crossing'
            if m is None and measured:
                m = Mover(now, tr['x'], tr['y'], tr['vx'], tr['vy'], tr['r'])
                m.unsure = verdict is not None and verdict.cls == 'unsure'
                m.born = now
                self.movers.append(m)
                self.get_logger().info(f'mover: new at ({tr["x"]:.2f},{tr["y"]:.2f}) v=({tr["vx"]:.2f},{tr["vy"]:.2f})' + (' UNSURE class: slow, band shut, no dash' if m.unsure else ''))
            elif m is not None:
                fresh_v = measured and tr.get('vt') == now
                m.update(now, tr['x'], tr['y'], tr['vx'] if fresh_v else None, tr['vy'] if fresh_v else None, tr['r'])
            if m is not None:
                tr['mover'] = m
        for m in self.movers:
            p_ = m.period()
            if p_ is not None and not getattr(m, 'period_logged', False):
                m.period_logged = True
                self.get_logger().info(f'mover: periodic patrol, period {p_:.1f} s near ({m.x:.2f},{m.y:.2f}): band kept while unseen')
        for m in self.movers:
            ux_, uy_ = m.axis()
            m.assume_turn = abs(ux_ * math.cos(yaw) + uy_ * math.sin(yaw)) < CROSS_COS_MAX     # crosses the rover's path: its unseen ends may be turn points
        # a periodic patrol returns: its band is kept up to 3 periods unseen (mapped), others MOVER_KEEP_S
        self.movers = [m for m in self.movers if now - m.t < max(MOVER_KEEP_S, 3.0 * (m.period() or 0.0))]
        hold_s = float(self.get_parameter('mover_unsure_hold_s').value)
        for m in [q for q in self.movers if getattr(q, 'unsure', False) and now - getattr(q, 'born', now) > hold_s]:
            self.get_logger().info(f'mover: unsure for {hold_s:.0f} s at ({m.x:.2f},{m.y:.2f}): treated as a static obstacle')
            self.cw_static.append((m.x, m.y))
            self.movers = [q for q in self.movers if q is not m]
            for tr in self.dyn_tracks:
                if tr.get('mover') is m:
                    tr['mover'], tr['stat'] = None, True
        rng_u = float(self.get_parameter('mover_unsure_range_m').value)
        self.unsure_near = any(getattr(m, 'unsure', False) and math.hypot(m.x - rx, m.y - ry) < rng_u for m in self.movers)
        # Block 2b: crossing geometry along the planned path (the command arc on a curve)
        self.cw_dec = self.cw.step(now, rx, ry, yaw, abs(self.prev_v), self.movers, path=self._planned_path(rx, ry, yaw))
        for msg in self.cw_dec.logs:
            self.get_logger().info(msg)
        for m in self.cw_dec.drop:
            self.cw_static.append((m.x, m.y))
            self.movers = [q for q in self.movers if q is not m]
            for tr in self.dyn_tracks:
                if tr.get('mover') is m:
                    tr['mover'], tr['stat'] = None, True

    POSE_STEP_M = 0.05       # m: a pose step between two planner ticks above this (and above 1.5x max-speed travel) is a position fix, not driving. Was 0.25: LiDAR fixes of 3-25 cm left the obstacle memory misplaced against the rover
    STATIC_AGE_S = 3.0
    STATIC_CELLS = 3

    def _static_at(self, wx, wy, now):
        """True when the LiDAR memory holds cells within 0.35 m of (wx, wy) that have been occupied for STATIC_AGE_S or more
        without a gap (a cell is dropped as soon as the LiDAR sees its spot empty): a wall, post or parked object, not a mover."""
        c = self.CELL
        n, k = 0, int(math.ceil(0.35 / c))
        cx, cy = int(wx // c), int(wy // c)
        for i in range(cx - k, cx + k + 1):
            for j in range(cy - k, cy + k + 1):
                m = self.mem.get((i, j))
                if m is not None and len(m) > 3 and now - m[3] >= self.STATIC_AGE_S and math.hypot(m[0] - wx, m[1] - wy) < 0.35:
                    n += 1
        return n >= self.STATIC_CELLS

    def _build_us_poses(self, override=None):
        ov = override or {}
        g = lambda k: float(ov[k] if k in ov else self.get_parameter(k).value)
        yaws = {n: g(f'ultrasonic_{n}_yaw') for n in ULTRASONIC_NAMES}
        return compute_sensor_poses(
            g('chassis_length'), g('chassis_width'),
            g('ultrasonic_corner_inset_x'), g('ultrasonic_corner_inset_y'), g('ultrasonic_rear_inset_x'),
            yaws,
        )

    def ultrasonic_cb(self, name: str, msg: Range):
        if not self.us_enabled:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        cp = self.current_pose
        pose = None
        if cp is not None:
            q = cp.pose.orientation
            pose = (cp.pose.position.x, cp.pose.position.y,
                    math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
        self.us_latest[name] = (float(msg.range), now)
        self.us_pending[name] = (float(msg.range), now, pose)

    def _shift_world(self, dx, dy):
        """The pose estimate stepped by (dx, dy) (a position fix): everything stored in the world frame moves with it. Headings are
        never reset, so this is a pure translation."""
        self.mem = {k: (m[0] + dx, m[1] + dy) + tuple(m[2:]) for k, m in self.mem.items()}
        self.us_mem.shift(dx, dy)
        for e in self.tape.values():
            e[0] += dx; e[1] += dy
        # audit 2026-12-04: the held lane line, the pose history (tape placement) and the scan pose live in the world frame too
        if self.lane_line is not None:
            self.lane_line = (self.lane_line[0] + dx, self.lane_line[1] + dy) + tuple(self.lane_line[2:])
        self.pose_hist = [(t_, x_ + dx, y_ + dy, a_) for t_, x_, y_, a_ in self.pose_hist]
        if self.scan_pose is not None:
            self.scan_pose = (self.scan_pose[0] + dx, self.scan_pose[1] + dy, self.scan_pose[2])
        for tr in self.dyn_tracks:
            tr['x'] += dx; tr['y'] += dy
            for key in ('ref', 'm0', 'y0', 'a0'):
                if key in tr:
                    a = tr[key]
                    tr[key] = (a[0] + dx, a[1] + dy) + tuple(a[2:])
            if 'wh' in tr:
                tr['wh'] = [(t_, a + dx, b + dy) for t_, a, b in tr['wh']]
        for m in self.movers:
            m.hist = [(a + dx, b + dy) for a, b in m.hist]
            m.turns = [(a + dx, b + dy) for a, b in m.turns]
            m.far = (m.far[0] + dx, m.far[1] + dy)
            m.x += dx; m.y += dy
        if self.evade_ghost is not None:
            self.evade_ghost = dict(self.evade_ghost, x=self.evade_ghost['x'] + dx, y=self.evade_ghost['y'] + dy)
        self.cl_hist = [(t, a + dx, b + dy, c + dx, d + dy) for t, a, b, c, d in self.cl_hist]
        if self.escape_goal is not None:
            self.escape_goal = (self.escape_goal[0] + dx, self.escape_goal[1] + dy, self.escape_goal[2])
        if self.progress_ref is not None:
            self.progress_ref = None

    def _track_base(self, tr, rx, ry, yaw):
        """Track position and velocity in the base frame."""
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = tr['x'] - rx, tr['y'] - ry
        return (dx * c + dy * s, -dx * s + dy * c, tr['vx'] * c + tr['vy'] * s, -tr['vx'] * s + tr['vy'] * c)

    VOK_MIN_DISP = 0.10      # m: a track must move this far (rover still) before its velocity counts
    VOK_DISP_FRAC = 0.5      # net displacement >= this x speed x time since the first still sample
    EVADE_MAX_HOLD_S = 10.0  # s: longest evade latch without a new measurement (while the predicted mover still approaches)
    EVADE_T = 10.0
    PROBE_CLUSTER_R = 0.5    # m: scan points this close to the probe's nearest point form its cluster (centroid direction check)
    YIELD_STILL_S = 6.0      # s: a yield track that moved less than YIELD_STILL_M in this time is not a mover
    YIELD_STILL_M = 0.30     # m: a real mover at >= 0.10 m/s covers >= 0.6 m in 6 s
    YIELD_UNMEASURED_MAX_S = 20.0   # s: longest hold for a moving but unmeasured track in or near the corridor

    def _closing_probe(self, rx, ry, yaw, now):
        """Direct check for something coming at us along our heading, independent of the cluster tracker (a head-on mover is split
        into fragments that never become a measured track). Follows the nearest scan point inside a narrow cone ahead in the WORLD
        frame: a wall or parked object stays put (speed ~0), a mover coming at the rover moves towards it. A consistent track of that
        point at 0.12-1.0 m/s towards the rover becomes a synthetic measured track, so the evade rule sees it."""
        P = self.scan_pts
        self.dyn_tracks = [t for t in self.dyn_tracks if not t.get('syn')]
        P = points_outside_zones(P, rx, ry, yaw, self.zones)   # a ramp / bridge slope is not a mover: its nearest point 'closes in' as the rover pitches onto it
        if P.shape[0]:
            sel = P[(P[:, 0] > 0.5) & (np.abs(P[:, 1]) < 0.6)]
        else:
            sel = P
        if sel.shape[0] == 0:
            self.cl_hist = []
            return
        k = int(np.argmin(sel[:, 0] ** 2 + sel[:, 1] ** 2))
        c, s_ = math.cos(yaw), math.sin(yaw)
        wx = rx + c * sel[k, 0] - s_ * sel[k, 1]
        wy = ry + s_ * sel[k, 0] + c * sel[k, 1]
        awx = rx + c * P[:, 0] - s_ * P[:, 1]
        awy = ry + s_ * P[:, 0] + c * P[:, 1]
        near = (awx - wx) ** 2 + (awy - wy) ** 2 < self.PROBE_CLUSTER_R ** 2
        cx, cy = (float(np.mean(awx[near])), float(np.mean(awy[near]))) if np.any(near) else (wx, wy)
        if self.cl_hist and math.hypot(wx - self.cl_hist[-1][1], wy - self.cl_hist[-1][2]) > 0.35:
            self.cl_hist = []                                       # a different object: start again
        self.cl_hist = [h for h in self.cl_hist if now - h[0] <= 1.5] + [(now, wx, wy, cx, cy)]
        t0, x0, y0, cx0, cy0 = self.cl_hist[0]
        span = now - t0
        if span < 1.0 or len(self.cl_hist) < 6:
            return
        # a real mover has LEFT its earlier position: the scan must show nothing there now. A wall (or tunnel edge) the nearest point
        # merely slid along is still there.
        if int(np.count_nonzero((awx - x0) ** 2 + (awy - y0) ** 2 < 0.15 ** 2)) >= 2:
            return
        ux, uy = rx - wx, ry - wy
        un = math.hypot(ux, uy)
        if un < 0.3:
            return
        # Both the nearest point AND the centroid of the points around it must come at us. A mover crossing the cone makes the
        # nearest point slide along its surface towards the rover (a false head-on); its centroid moves sideways (S3 2026-12-01).
        for qx, qy in ((wx - x0, wy - y0), (cx - cx0, cy - cy0)):
            q = math.hypot(qx, qy) / span
            if not 0.12 <= q <= 1.0 or (qx * ux + qy * uy) / (q * span * un) < 0.8:
                return                                              # not coming at us
        vx, vy = (cx - cx0) / span, (cy - cy0) / span
        ex, ey = (wx - rx) / un, (wy - ry) / un
        self.dyn_tracks.append(dict(x=wx + 0.25 * ex, y=wy + 0.25 * ey, vx=vx, vy=vy, r=0.25, t=now, n=10, ns=3, vok=True,
                                    ref=(wx, wy, now), syn=True))

    def _intruder(self, rx, ry, now, yaw=None):
        """True when a measured mover, at constant velocity, will pass within reach of the rover's CURRENT spot inside EVADE_T seconds
        (head-on along the lane, or a patrol sweeping over us). Waiting is wrong then: the rover must get out of the way."""
        reach = max(self.HALF_L, self.HALF_W) + self.dyn_pad + 0.25
        for tr in self.dyn_tracks:
            if not tr['vok'] or now - tr['t'] > 1.0:
                continue
            if tr['n'] < 10 and not tr.get('syn'):
                continue                         # a short-lived fragment (wall edge) is not a mover
            sp2 = tr['vx'] ** 2 + tr['vy'] ** 2
            if sp2 < 0.20 ** 2:
                continue                         # slower than a walking-pace mover: measurement noise on a wall fragment (~0.1 m/s)
            reach_ = reach
            if yaw is not None and abs((tr['vx'] * math.cos(yaw) + tr['vy'] * math.sin(yaw)) / math.sqrt(sp2)) < CROSS_COS_MAX:
                reach_ = self.HALF_L + self.dyn_pad + 0.05   # a mover crossing the heading sweeps the NOSE, not the width: a rover waiting at the band edge is not 'in its way' (it spun round and left)
            px, py = rx - tr['x'], ry - tr['y']                  # mover -> rover
            t = max(0.0, min(self.EVADE_T, (px * tr['vx'] + py * tr['vy']) / sp2))
            if t > 0.0 and math.hypot(px - tr['vx'] * t, py - tr['vy'] * t) < reach_ + tr['r']:
                self.evade_ghost = dict(x=tr['x'], y=tr['y'], vx=tr['vx'], vy=tr['vy'], r=tr['r'], t=tr['t'], syn=bool(tr.get('syn')))
                self.evade_last_t = now
                return True
        return False

    def _ghost_active(self, rx, ry, yaw, now):
        """True while the evade is latched: a measured intruder was seen within evade_hold_s and, predicted at constant velocity from
        its last measured state, it has not yet passed the rover (more than 1 m behind, or past closest approach and > 1 m away).
        A re-association to a fresh fragment (no velocity) must not end the evade mid-pass."""
        g = self.evade_ghost
        if g is None:
            return False
        lag = min(now - g['t'], self.EVADE_MAX_HOLD_S)
        dx, dy = g['x'] + g['vx'] * lag - rx, g['y'] + g['vy'] * lag - ry
        # The hold lasts while the predicted mover still APPROACHES (2026-12-03, S3 head-on: evading moved the mover out of the probe
        # cone, it was not re-measured, the 2.5 s hold ran out with the mover still 1.5 m ahead and closing, the rover drove into it).
        approaching = dx * g['vx'] + dy * g['vy'] < 0.0
        since = now - self.evade_last_t
        if since > self.EVADE_MAX_HOLD_S or (since > self.evade_hold_s and not approaching):
            self.evade_ghost = None
            return False
        bx = dx * math.cos(yaw) + dy * math.sin(yaw)
        if bx < -1.0 or (dx * g['vx'] + dy * g['vy'] > 0.0 and math.hypot(dx, dy) > 1.0):
            self.evade_ghost = None
            return False
        return True

    HOLD_RELAX_S, HOLD_BACKOFF_S, HOLD_ESCAPE_S = 5.0, 9.0, 14.0

    def _hold_account(self, v, w, dist_goal, now, cause, gx=0.0, gy=0.0):
        """Every stop has a cause and a time limit. Logged when it ends ('stop: cause, duration'). Ladder, same for every cause:
        wait (< HOLD_RELAX_S) -> drop the 'could move' regions of unmeasured tracks and plan the best arc around -> back off
        (reverse arcs) -> escape waypoint (stall detector)."""
        stopped = v < 0.03 and abs(w) < 0.05 and dist_goal > self.goal_tol
        if stopped:
            if self.hold is None:
                self.hold = (now, cause, 0)
                return
            t0, c0, step = self.hold
            d = now - t0
            if step < 1 and d > self.HOLD_RELAX_S:
                self.unc_off_until = now + 8.0
                self.hold = (t0, c0, 1)
                self.get_logger().info(f'stop: {c0} for {d:.1f} s: ladder 1, no could-move regions for 8 s')
            elif step < 2 and d > self.HOLD_BACKOFF_S:
                self._start_backoff(now, 2.5, self._bo_ctx)
                self.hold = (t0, c0, 2)
                self.get_logger().info(f'stop: {c0} for {d:.1f} s: ladder 2, backing off')
            elif step < 3 and d > self.HOLD_ESCAPE_S:
                self.progress_ref = (dist_goal, now - 7.0, gx, gy)
                self.hold = (t0, c0, 3)
                self.get_logger().info(f'stop: {c0} for {d:.1f} s: ladder 3, escape waypoint')
        elif self.hold is not None:
            t0, c0, _ = self.hold
            if now - t0 >= 1.0:
                self.get_logger().info(f'stop ended: {c0}, {now - t0:.1f} s')
            self.hold = None

    def _update_evade(self, rx, ry, yaw, now):
        """Evade mode: a measured mover is coming for the spot the rover stands on. Latched (ghost) until it has passed."""
        was_evading = self.evading
        self.evading = self._intruder(rx, ry, now, yaw) or self._ghost_active(rx, ry, yaw, now)
        if self.evading and not was_evading:
            # side commitment (research 2026-12-03: hysteresis, as Nav2/social-nav planners): latch the side AWAY from the mover
            # when the evade starts and keep it until the evade ends, so the rover does not swap sides mid-pass
            g = self.evade_ghost
            my = (-(g['x'] - rx) * math.sin(yaw) + (g['y'] - ry) * math.cos(yaw)) if g else 0.0
            self.evade_side = 1.0 if my <= 0.0 else -1.0
        elif not self.evading:
            self.evade_side = 0.0
        if self.evading != was_evading:
            g = self.evade_ghost
            self.get_logger().info('evade: ' + (f'mover at ({g["x"]:.2f},{g["y"]:.2f}) v=({g["vx"]:.2f},{g["vy"]:.2f}) '
                                                f'{"closing probe" if g.get("syn") else "tracker"} -> get out of its way'
                                                if self.evading and g else 'ended'))

    def _yield_hold(self, rx, ry, yaw, now):
        """(OFF by default, parameter yield_fsm.) Stop -> wait -> resume for moving obstacles. True = hold still this tick.
        GO -> YIELD: a moving obstacle is ahead of the nose, close, and we can still stop before it. A mover already beside the body
        (blind, past the nose) never triggers a stop: keep going out of its way.
        YIELD -> GO: nothing seen for 1.5 s, or every mover has a measured velocity (rover standing still) and is outside the
        corridor and either moving away from it or too far from it to arrive before we have crossed."""
        if self.evading:
            if self.yield_state != 'GO':
                self.yield_state = 'GO'
            return False                                   # a mover is coming for the spot we stand on: waiting is the collision
        half_w = self.HALF_W + 0.15
        cross_v = max(self.max_v, 0.2)
        ahead = []
        for tr in self.dyn_tracks:
            bx, by, vbx, vby = self._track_base(tr, rx, ry, yaw)
            ahead.append((tr, bx, by, vbx, vby))
        if self.yield_state == 'GO':
            for tr, bx, by, vbx, vby in ahead:
                if tr['vok'] and math.hypot(tr['vx'], tr['vy']) < 0.10:
                    continue                                # measured stationary: not a mover
                gap = bx - tr['r'] - self.HALF_L
                if not tr['vok'] or self.tilted:
                    continue                                # unmeasured: wall edge or static object (S9 e00 2026-12-03: 11 pointless 5 s stops)
                if now - self.yield_resume_t < 1.5:
                    continue                                # just resumed: no stop/go flicker
                if tr['n'] >= 6 and now - tr['t'] < 0.6 and 0.0 < gap < 3.5 and abs(by) < self.HALF_W + tr['r'] + 1.0:   # n>=6: wall edges give 1-3 sighting flickers
                    stop_d = self.meas_speed ** 2 / (2.0 * self.a_dec) + 0.25
                    if gap > stop_d or abs(by) < self.HALF_W + tr['r']:
                        self.yield_state, self.yield_t0 = 'YIELD', now
                        self.yield_seen_t = now
                        for t_ in self.dyn_tracks:
                            t_.pop('y0', None)             # displacement during this yield is measured from here
                        self.get_logger().info(f'yield: moving obstacle {gap:.2f} m ahead, stopping')
                        break
            if self.yield_state == 'GO':
                return False
        # YIELD (bounded)
        if now - self.yield_t0 > 6.0:
            self.yield_state = 'GO'
            self.yield_resume_t = now + 3.0                 # no new stop for 4.5 s: the arcs steer around it
            self.get_logger().info('yield: 6 s limit, going around')
            return False
        fresh = [a for a in ahead if now - a[0]['t'] <= 1.5]
        if fresh:
            self.yield_seen_t = now
        elif now - self.yield_seen_t > 1.5:
            self.yield_state = 'GO'
            self.yield_resume_t = now
            self.get_logger().info('yield: nothing seen for 1.5 s, resuming')
            return False
        else:
            return True                                    # track missing for a short time: keep holding
        if self.meas_speed > 0.1:
            return True                                    # still braking
        for tr, bx, by, vbx, vby in ahead:
            if now - tr['t'] > 1.5:
                continue                                   # a stale track does not hold us
            if tr['vok'] and math.hypot(tr['vx'], tr['vy']) < 0.10:
                continue                                   # measured stationary: a static object, nothing to wait for
            x0, y0, t0 = tr.setdefault('y0', (tr['x'], tr['y'], now))
            if now - t0 > self.YIELD_STILL_S and math.hypot(tr['x'] - x0, tr['y'] - y0) < self.YIELD_STILL_M:
                if not tr.get('still_logged'):
                    tr['still_logged'] = True
                    self.get_logger().info(f'yield: track at ({tr["x"]:.2f},{tr["y"]:.2f}) moved < {self.YIELD_STILL_M:.2f} m in '
                                           f'{now - t0:.1f} s: not a mover, ignored')
                continue                                  # 'velocity' from wall-fragment jitter: it has not moved (S9 2026-12-01: 24 s hold)
            if not tr['vok']:
                continue                                   # unmeasured: never a reason to hold
            edge = abs(by) - tr['r'] - half_w              # lateral distance from the corridor edge to the mover
            if edge <= 0.0:
                return True                                # inside the corridor: wait
            toward = -vby if by > 0 else vby               # speed towards the corridor centre line
            if toward > 0.02:
                t_enter = edge / toward
                t_cross = (max(bx, 0.0) + tr['r'] + self.HALF_L + 0.2) / cross_v
                if t_enter < t_cross + 1.0:
                    return True                            # it would arrive before we are across: keep waiting
        self.yield_state = 'GO'
        self.yield_resume_t = now
        self.get_logger().info('yield: mover is clear of the corridor, crossing')
        return False

    COULD_MOVE_V = 0.35      # m/s: how fast a detection of unknown velocity may have moved (a walking-pace mover is 0.4)
    COULD_MOVE_MAX = 0.9     # m: cap of that growth
    UNSEEN_V = 0.25          # m/s: extra uncertainty growth per second a track has not been seen

    def _track_clearance(self, x, y, th, rx, ry, yaw, now):
        """ONE model for everything that is not a LiDAR memory point: every dyn track has a position, a velocity (measured, or none)
        and an uncertainty that grows with look-ahead time t and with the time since it was last seen. Rollout step i (time t_i) is
        compared with the track's predicted position at t_i: footprint distance minus (radius + dyn_pad + sigma(t_i)).
        - measured mover: constant velocity, sigma 0.15 + 0.12 t
        - no velocity yet: it stays where it was seen, but may have moved up to COULD_MOVE_V * t (capped): a bounded 'could move'
          region, not a stop. Tracks standing on long-occupied memory cells (walls, posts) are left to the memory points.
        -> (steps,) or None."""
        if not self.dyn_tracks:
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.full(x.shape, 9.0)
        cc, ss = np.cos(th), np.sin(th)
        tt = self.dt * np.arange(1, x.shape[0] + 1)
        used = False
        for tr in self.dyn_tracks:
            if tr.get('mover') is not None and tr['mover'] in self.movers:
                continue                                  # the mover model (band + door) handles it
            age = min(now - tr['t'], 3.0)
            sp = math.hypot(tr['vx'], tr['vy'])
            if tr['vok'] and sp >= 0.10:
                px, py = tr['x'] + tr['vx'] * (tt + age), tr['y'] + tr['vy'] * (tt + age)
                sig = 0.15 + 0.12 * (tt + age)
            elif tr['vok']:
                continue                                  # measured stationary: the memory points describe it
            else:
                if (self.tilted or tr['n'] < 3 or now < self.unc_off_until or tr.get('stat')
                        or self._static_at(tr['x'], tr['y'], now)):
                    continue
                px, py = np.full(tt.shape, tr['x']), np.full(tt.shape, tr['y'])
                sig = np.minimum(self.COULD_MOVE_V * tt, self.COULD_MOVE_MAX) + self.UNSEEN_V * age
            bx = (px - rx) * c + (py - ry) * s
            by = -(px - rx) * s + (py - ry) * c
            dx, dy = bx - x, by - y
            lx, ly = dx * cc + dy * ss, -dx * ss + dy * cc
            d = np.hypot(np.maximum(np.abs(lx) - self.HALF_L, 0.0), np.maximum(np.abs(ly) - self.HALF_W, 0.0)) - (tr['r'] + self.dyn_pad + sig)
            out = np.minimum(out, d)
            used = True
        return out if used else None

    def _dyn_clearance(self, x, y, th, rx, ry, yaw, now):
        """Clearance between the rollout footprint and the WHOLE stretch of path every moving obstacle will cover in the next
        DYN_ZONE_T seconds (constant velocity, padded). Time-independent on purpose: the rover must wait OUTSIDE the line the
        mover is about to sweep, not just avoid its position at each instant. -> (steps,) or None when nothing moves."""
        if not self.dyn_tracks:
            return None
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.full(x.shape, 9.0)
        cc, ss = np.cos(th), np.sin(th)
        for tr in self.dyn_dyn_samples(now):
            wx, wy, rad = tr
            bx = (wx - rx) * c + (wy - ry) * s
            by = -(wx - rx) * s + (wy - ry) * c
            dx, dy = bx[None, :] - x[:, None], by[None, :] - y[:, None]
            lx, ly = dx * cc[:, None] + dy * ss[:, None], -dx * ss[:, None] + dy * cc[:, None]
            d = np.hypot(np.maximum(np.abs(lx) - self.HALF_L, 0.0), np.maximum(np.abs(ly) - self.HALF_W, 0.0)) - (rad + self.dyn_pad)
            out = np.minimum(out, d.min(axis=1))
        return out

    DYN_ZONE_T = 4.0

    EVADE_LOOK_T = 10.0

    def _extend_arc(self, v, x, y, th):
        """The rollout only spans the planning horizon (3 s), but a head-on mover 5 m away arrives later: continue the arc STRAIGHT at
        its final heading and speed up to EVADE_LOOK_T, so an arc counts as leaving the mover's path only if it really gets out of it."""
        n = int(round(self.EVADE_LOOK_T / self.dt)) - self.steps
        if n <= 0:
            return x, y, th
        k = np.arange(1, n + 1) * self.dt * max(v, 0.0)
        te = th[-1]
        return (np.concatenate([x, x[-1] + k * math.cos(te)]), np.concatenate([y, y[-1] + k * math.sin(te)]),
                np.concatenate([th, np.full(n, te)]))

    def _dyn_clearance_timed(self, x, y, th, rx, ry, yaw, now):
        """Like _dyn_clearance but TIME-INDEXED: rollout step i is compared with the mover where it will be at step i (constant
        velocity). Used only while evading: an arc that leaves the mover's path in time is admissible. -> (steps,) or None."""
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.full(x.shape, 9.0)
        cc, ss = np.cos(th), np.sin(th)
        tt = self.dt * np.arange(1, x.shape[0] + 1)
        trs = list(self.dyn_tracks)
        if self.evade_ghost is not None and now - self.evade_last_t <= self.evade_hold_s:
            trs.append(dict(self.evade_ghost, vok=True))    # latched mover: constant velocity from its last measured state
        for tr in trs:
            if not tr['vok'] or math.hypot(tr['vx'], tr['vy']) < 0.10:
                continue
            t = tt + min(now - tr['t'], 3.0)
            wx, wy = tr['x'] + tr['vx'] * t, tr['y'] + tr['vy'] * t
            bx = (wx - rx) * c + (wy - ry) * s
            by = -(wx - rx) * s + (wy - ry) * c
            dx, dy = bx - x, by - y
            lx, ly = dx * cc + dy * ss, -dx * ss + dy * cc
            d = np.hypot(np.maximum(np.abs(lx) - self.HALF_L, 0.0), np.maximum(np.abs(ly) - self.HALF_W, 0.0)) - (tr['r'] + self.dyn_pad)
            out = np.minimum(out, d)
        return out

    def dyn_dyn_samples(self, now):
        """(world x samples, world y samples, radius) of the swept path of each track, from its last seen position."""
        res = []
        for tr in self.dyn_tracks:
            lag = now - tr['t']
            if not tr['vok'] or math.hypot(tr['vx'], tr['vy']) < 0.10:
                continue        # unmeasured: the yield stop measures it; measured-stationary: a static object (the LiDAR memory handles it)
            tt = np.arange(0.0, self.DYN_ZONE_T + 1e-9, 0.2) + min(lag, 3.0)
            res.append((tr['x'] + tr['vx'] * tt, tr['y'] + tr['vy'] * tt, tr['r']))
        return res

    def lane_cb(self, msg):
        self.lane_t = self.get_clock().now().nanoseconds * 1e-9
        self.lane_lat_err = float(msg.x)
        self.lane_hdg_err = float(msg.y)
        self.lane_conf = float(msg.z)
        self.sensor_use.add('lane_frames')
        self.lane_hist = (self.lane_hist + [(self.lane_lat_err, self.lane_hdg_err)])[-8:]

    # ------------------------------------------------------------------ memory
    def _cmd_seen_cb(self, msg):
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self._cmd_moving = True

    def imu_cb(self, msg):
        q = msg.orientation
        if q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 0.5:
            roll_, pitch = quat_roll_pitch(q.x, q.y, q.z, q.w)
            if self.tilt_zero is not None:
                ts0 = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if ts0 <= 0.0:
                    ts0 = self.get_clock().now().nanoseconds * 1e-9
                roll_, pitch = self.tilt_zero.update(ts0, roll_, pitch, self._cmd_moving)
            self.gate_r = pitch_range_gate(pitch, self.lidar_h, self.pitch_gate_deg)
            self.pitch_hist = (self.pitch_hist + [pitch])[-100:]
            self.tilted = abs(pitch) > 0.05 or max(self.pitch_hist) - min(self.pitch_hist) > 0.03
            self.scan_tilted = lidar_tilt_blocked(pitch, roll_, self.scan_tilt_lim)
            gp_ = self.get_parameter
            self.tilt_gate.configure(float(gp_('tape_tilt_angle_rad').value), float(gp_('tape_tilt_rate_rad_s').value), float(gp_('tape_tilt_settle_s').value))
            ts_ = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if ts_ <= 0.0:
                ts_ = self.get_clock().now().nanoseconds * 1e-9
            self.tilt_gate.update(ts_, roll_, pitch, self.tilted)

    def _grid_pref(self, now, gx, gy):
        lk = getattr(self, 'grid_side_lock', None)
        if lk is not None and now < lk[1] and math.hypot(lk[2] - gx, lk[3] - gy) < 0.5:
            return lk[0]
        return self.get_parameter('avoid_side_preference').value

    def scan_cb(self, msg):
        if self.scan_tilted:
            # scan plane not level (ramp end, uneven blocks): this scan neither adds nor clears anything. The LiDAR is alive, so the scan watchdog
            # is fed: without it the planner held still on the ramp slope (no scan for scan_timeout_s) and the tilt never ended (competition sim 2026-12-15).
            self.scan_gated_t = self.get_clock().now().nanoseconds * 1e-9
            self.get_logger().warn(f'LiDAR scan IGNORED: IMU tilt above scan_tilt_gate_deg {math.degrees(self.scan_tilt_lim):.1f} deg '
                                   '(ramp end, or an IMU mount offset: a level rover must read about 0 deg)', throttle_duration_sec=2.0)
            return
        r = np.asarray(msg.ranges, dtype=float)
        thr_i = float(self.get_parameter('scan_min_intensity').value)
        if thr_i > 0.0 and len(msg.intensities) == r.size:   # field 2026-12-19: the tilted LiDAR beam grazes the ground ~0.5-1 m ahead (weak returns,
            r = r.copy(); r[np.asarray(msg.intensities, dtype=float) < thr_i] = np.inf   # intensity 2-5) = phantom obstacle; treated as no return
        self.scan_raw = (float(msg.angle_min), float(msg.angle_increment), r)
        ang = msg.angle_min + msg.angle_increment * np.arange(r.size)
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.05)) & (r < min(msg.range_max, 5.0, self.gate_r))
        lx_, ly_ = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        own = lidar_self_mask(lx_, ly_)                     # wheels / rocker-bogie rods / chassis: the rover itself
        self.scan_pts = np.stack([lx_[~own] + self.LIDAR_X, ly_[~own]], axis=1)
        # the scan goes into the world memory ONCE, with the pose at its arrival (audit B1 / B7, 2026-12-03): re-inserting the last scan
        # every tick with the current pose made a frozen LiDAR's points follow the rover, and a turning rover smeared them
        self.scan_t = self.get_clock().now().nanoseconds * 1e-9
        cp = self.current_pose
        if cp is not None:
            q = cp.pose.orientation
            self.scan_pose = (cp.pose.position.x, cp.pose.position.y,
                              math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))
            self.scan_new = True

    def _update_memory(self, rx, ry, yaw, now):
        """World-frame memory of raw LiDAR points (30 s). The 230 deg LiDAR cannot see beside the body, so points
        are kept; a remembered point is dropped only when the LiDAR can see its location now and returns nothing
        near it (moving obstacles leave no ghosts). Points inside `traversable_zones` (ramps) are ignored."""
        c, s = math.cos(yaw), math.sin(yaw)
        P = self.scan_pts if (self.scan_new and self.scan_pose is not None) else np.zeros((0, 2))
        self.scan_new = False
        sx, sy, syaw = self.scan_pose if self.scan_pose is not None else (rx, ry, yaw)
        sc, ss = math.cos(syaw), math.sin(syaw)
        if P.shape[0]:
            wx = sx + sc * P[:, 0] - ss * P[:, 1]
            wy = sy + ss * P[:, 0] + sc * P[:, 1]
            keep = np.ones(wx.shape, dtype=bool)
            for z in self.zones:
                keep &= ~((wx >= z[0]) & (wx <= z[2]) & (wy >= z[1]) & (wy <= z[3]))
            keep &= ~points_inside_footprint(wx, wy, sx, sy, syaw, self.HALF_L, self.HALF_W, float(self.get_parameter('memory_inside_shrink_m').value))
            wx, wy = wx[keep], wy[keep]       # (a return deeper inside the body than the skin is a floor / self hit, never an obstacle)
        else:
            wx = wy = np.zeros(0)
        # drop stale / contradicted points
        cell = self.CELL
        if self.mem:
            keys = list(self.mem.keys())
            arr = np.array([self.mem[k] for k in keys])
            lx = (arr[:, 0] - sx) * sc + (arr[:, 1] - sy) * ss - self.LIDAR_X        # in the lidar frame of the scan being inserted
            ly = -(arr[:, 0] - sx) * ss + (arr[:, 1] - sy) * sc
            rng, brg = np.hypot(lx, ly), np.arctan2(ly, lx)
            visible = (rng > 0.4) & (rng < min(4.0, self.gate_r)) & (np.abs(brg) < math.radians(geo('lidar_fov_deg', 230.0) / 2.0 - 10.0))
            # whole run for static points; a point that arrived near a moving track keeps DYN_MEM_S (2026-12-03, S3 patrol 0.8:
            # the mover hid its own old positions from the ray check and they became a permanent 3.4 m wall across its path)
            dynp = np.array([len(m) > 4 and bool(m[4]) for m in self.mem.values()]) if arr.shape[1] > 4 else np.zeros(arr.shape[0], bool)
            alive = (now - arr[:, 2]) <= np.where(dynp, self.DYN_MEM_S, self.mem_s)
            if wx.size == 0 or self.scan_raw is None:
                pass                       # no new scan / an empty scan is no evidence that anything is gone: expire by age only
            elif visible.any():
                # drop a remembered point only when the beams clearly pass THROUGH its spot; a point hidden behind something nearer
                # ('blocked') or a sparse return stays (audit B6, 2026-12-03: a wall behind a pole was deleted)
                a0, inc, rr = self.scan_raw
                gone = np.zeros(arr.shape[0], dtype=bool)
                for k in np.nonzero(visible)[0]:
                    gone[k] = ray_state(rr, a0, inc, float(brg[k]), float(rng[k])) == 'through'
                alive &= ~gone
            self.mem = {k: tuple(a) for k, a, ok_ in zip(keys, arr, alive) if ok_}
        mv = [(t['x'], t['y']) for t in self.dyn_tracks if not t.get('stat')] + [(m.x, m.y) for m in self.movers]
        mv = np.array(mv) if mv else np.zeros((0, 2))
        for x_, y_ in zip(wx, wy):
            key = (int(x_ // cell), int(y_ // cell))
            old = self.mem.get(key)
            near_mv = bool(mv.shape[0]) and float(np.min(np.hypot(mv[:, 0] - x_, mv[:, 1] - y_))) < 0.6
            dyn_flag = near_mv or (old is not None and len(old) > 4 and bool(old[4]) and now - old[2] < 2.0)   # old[2] = LAST seen (audit 2026-12-04: was old[3], first seen)
            self.mem[key] = (float(x_), float(y_), now, old[3] if old is not None and len(old) > 3 else now, dyn_flag)   # (x, y, last seen, first seen, near a mover)
        shrink_m = float(self.get_parameter('memory_inside_shrink_m').value)
        us_obs = np.zeros((0, 3))
        if self.us_enabled:
            pitch_now = self.pitch_hist[-1] if self.pitch_hist else 0.0
            us_max_use = min(self.us_max_use_m, pitch_range_gate(abs(pitch_now), self.us_z, 5.0, r_min=0.5, max_r=self.us_max_use_m))
            if self.us_pending:
                pending = self.us_pending
                self.us_pending = {}
                if not self.tilted and abs(pitch_now) <= 0.07:
                    for nm, (r_val, t_val, p_val) in pending.items():
                        sp = self.us_poses.get(nm)
                        if sp is None:
                            continue
                        self.us_mem.update_reading(
                            nm, r_val, sp, p_val if p_val is not None else (rx, ry, yaw), t_val,
                            self.us_min_range, us_max_use, self.us_fov, self.us_clear_margin_m,
                            self.zones, self.HALF_L, self.HALF_W, shrink_m,
                        )
            us_obs = self.us_mem.query_base(rx, ry, yaw, now, self.us_mem_s, self.us_pt_r, self.HALF_L, self.HALF_W, shrink_m)

        self.n_us_obs = int(us_obs.shape[0])
        lidar_obs = np.zeros((0, 3))
        if self.mem:
            arr = np.array(list(self.mem.values()))
            ghost = points_inside_footprint(arr[:, 0], arr[:, 1], rx, ry, yaw, self.HALF_L, self.HALF_W, shrink_m)
            if ghost.any():
                for k_ in [k for k, g_ in zip(list(self.mem.keys()), ghost) if g_]:
                    del self.mem[k_]
                arr = arr[~ghost]
            if arr.shape[0]:
                dx, dy = arr[:, 0] - rx, arr[:, 1] - ry
                bx, by = dx * c + dy * s, -dx * s + dy * c
                sel = np.hypot(bx, by) < 3.5                       # rollouts reach ~2.3 m + footprint
                lidar_obs = np.stack([bx[sel], by[sel], np.full(sel.sum(), self.PT_R)], axis=1)
        if lidar_obs.shape[0] and us_obs.shape[0]:
            return np.vstack([lidar_obs, us_obs])
        return lidar_obs if lidar_obs.shape[0] else us_obs

    # --------------------------------------------------------------- rollouts
    def _rollout(self, v, w):
        th = w * self.dt * np.arange(1, self.steps + 1)
        if abs(w) < 1e-3:
            x = v * self.dt * np.arange(1, self.steps + 1)
            y = np.zeros_like(x)
        else:
            x = v / w * np.sin(th)
            y = v / w * (1.0 - np.cos(th))
        return x, y, th

    def _clearance(self, x, y, th, obs):
        """Free distance between the footprint rectangle and each obstacle disc, per pose. -> (steps,)"""
        if obs.shape[0] == 0:
            return np.full(x.shape, 9.0)
        dx = obs[None, :, 0] - x[:, None]
        dy = obs[None, :, 1] - y[:, None]
        c, s = np.cos(th)[:, None], np.sin(th)[:, None]
        lx = dx * c + dy * s
        ly = -dx * s + dy * c
        ex = np.maximum(np.abs(lx) - self.HALF_L, 0.0)
        ey = np.maximum(np.abs(ly) - self.HALF_W, 0.0)
        d = np.hypot(ex, ey) - obs[None, :, 2]
        return d.min(axis=1)

    def _arc_world(self, x, y, th, pose):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * x - s * y, pose[1] + s * x + c * y, pose[2] + th

    def _mover_band_clr(self, movers, x, y, th, pose, now):
        wx, wy, wth = self._arc_world(x, y, th, pose)
        return band_clearance(movers, now, wx, wy, wth, self.HALF_L, self.HALF_W, self.dyn_pad)

    def _mover_door(self, movers, x, y, th, pose, now):
        wx, wy, wth = self._arc_world(x, y, th, pose)
        return door_open(movers, now, wx, wy, wth, self.dt, self.HALF_L, self.HALF_W, self.dyn_pad, self.margin)

    def _best_arc(self, goal_b, obs, heading_bias, pose=None, now=0.0):
        # Soft wall only as a FALLBACK (2026-12-04, S3 'same direction ahead' crossed the tape by 0.08 with a legal 1.1 m gap):
        # hard tape first; only when that leaves no forward arc, the soft wall (capped, penalised) is tried.
        r = self._best_arc_once(goal_b, obs, heading_bias, pose, now, False)
        if r[0] <= 0.0 and not self._contact and self.get_parameter('lane_soft_cap_m').value > 0.0:     # a contact back-off is never replaced by a soft-wall forward arc
            r2 = self._best_arc_once(goal_b, obs, heading_bias, pose, now, True)
            if r2[0] > 0.0:
                return r2
        return r

    def _best_arc_once(self, goal_b, obs, heading_bias, pose=None, now=0.0, soft=False):
        self._soft_pass = soft
        """Score all arcs. goal_b = goal in base_link frame. Returns (v, w, found)"""
        gdist0 = math.hypot(goal_b[0], goal_b[1])
        v_cap = min(self.max_v, max(self.approach_v_min, self.approach_gain * gdist0))
        if self.speed_limit > 0.0:
            v_cap = min(v_cap, self.speed_limit)
        dash = self.cw_dec.dash if pose is not None else None
        if dash is not None:
            v_cap = self.max_v if self.speed_limit <= 0.0 else min(self.max_v, self.speed_limit)   # crossing_wait DASH: top speed
        if self.approach_cap > 0.0 and dash is None:
            v_cap = min(v_cap, self.approach_cap)
        if self.unsure_near and dash is None:
            v_cap = min(v_cap, float(self.get_parameter('mover_unsure_speed_cap').value))   # unsure mover class: slow
        if self.prev_v_t is not None:      # dynamic window: only speeds reachable with max_accel next cycle, so the scored arc is the one published
            dt_w = max(0.1, min(0.3, self.get_clock().now().nanoseconds * 1e-9 - self.prev_v_t))
            v_cap = min(v_cap, max(self.prev_v, 0.0) + self.a_acc * dt_w)
        evading = self.evading and pose is not None
        gp_ = self.get_parameter
        capped_ = pose is not None and dash is None and not evading
        if capped_:
            pk_ = parking_speed_cap(gdist0, self.goal_has_heading, float(gp_('parking_slow_radius_m').value), float(gp_('parking_v_cap').value))
            v_cap = min(v_cap, pk_)
        wf_, vt_ = float(gp_('turn_cap_w_free').value), float(gp_('turn_cap_v').value)
        # Turn cap applies in every mode with a pose except the dash (straight anyway). Evading was exempt at first; PoC map 5 2026-12-07
        # then swung 1.55 m over the tape with v 0.6 / w 1.4 during an evasion U-turn. A fast sharp turn sweeps the body wide in any mode.
        alat_ = float(gp_('max_lat_accel').value)
        acap = (lambda w_: min(turn_speed_cap(w_, self.max_v, self.max_w, wf_, vt_), alat_ / abs(w_) if alat_ > 0.0 and abs(w_) > 1e-3 else math.inf)) \
            if (pose is not None and dash is None) else (lambda w_: math.inf)
        cands = [(float(v), float(w)) for v in self.v_samples if v <= v_cap + 1e-6 for w in self.w_samples if v <= acap(float(w)) + 1e-6]
        if not self.get_parameter('pivot_enabled').value:
            cands = [c for c in cands if c[0] > 1e-6 or abs(c[1]) < 1e-6]      # no turn on the spot: arcs and the stop only
        if v_cap < self.v_samples[-1]:
            cands += [(float(min(v_cap, acap(float(w)))), float(w)) for w in self.w_samples]
        if dash is not None:               # through at the highest reachable speed, along the frozen path (straight, or its arc: Block 2b)
            top = max(v for v, _ in cands)
            w_path = top * float(getattr(self.cw_dec, 'dash_k', 0.0))
            cd = [(v, w) for v, w in cands if v >= top - 1e-6 and abs(w - w_path) <= 0.3]
            cands = cd or cands
        backing = pose is not None and now < self.backout_until
        movers = [m_ for m_ in self.movers if m_ is not dash] if pose is not None else []
        self.in_band = False
        if movers:
            x0 = np.zeros(1)
            self.in_band = bool(self._mover_band_clr(movers, x0, x0, x0, pose, now)[0] < self.margin)
        tc_stand = None
        if movers and self.in_band:
            # Caught inside a band (a patrol turned round on the rover): every arc meets the predicted mover, so all were cut and the rover
            # stood in the sweep. An arc is then allowed when it is never CLOSER to the predicted mover than standing still (below).
            x_s, y_s, t_s = self._rollout(0.0, 0.0)
            tc_stand = self._mover_door(movers, x_s, y_s, t_s, pose, now)[1][:self.steps]
        # CONTACT: a LiDAR point touches or lies inside the nominal footprint (the real body is smaller). It is never forgotten; the rover backs
        # away from it (reverse arcs join the candidates and win below), instead of choosing a fast arc into it.
        contact_ = pose is not None and bool(obs.shape[0]) and float(self._clearance(np.zeros(1), np.zeros(1), np.zeros(1), obs)[0]) < 0.0
        self._contact = contact_
        if (evading or backing or self.in_band or contact_) and not self._rear_unsafe(pose, now):
            cands += [(self.rev_v, float(w)) for w in self.w_samples]
        # lane-centre cost only once nothing sits in front of the nose: while an obstacle is being dodged the rover must be free to
        # leave the lane (the cost then made it stop before the cone and stall into the detour); it pulls the rover back after the pass
        lane_cue = self.lane_cost_cue
        if lane_cue is not None and obs.shape[0] and np.any((obs[:, 0] > self.HALF_L) & (obs[:, 0] < self.HALF_L + 1.5) & (np.abs(obs[:, 1]) < self.HALF_W + 0.3)):
            lane_cue = None
        lane_edge = None
        if pose is not None and self.lane_line is not None and self.get_parameter('lane_edge_enabled').value:
            lane_edge = self.lane_line[:4]
            # A HELD edge (cue lost) is the last fit extrapolated along its own direction. When the goal lies well off that
            # direction (U-turn apex 45 deg to the right, cue lost at the turn entry) the straight extrapolation puts the inner tape
            # where the rover has to drive and cuts EVERY right-turning arc (course sim 2026-12-04: v 0.1, w ~0, onto the outer
            # tape, 0.8 m over). Then the hard edge is dropped; the tape map (measured points) keeps the wall.
            cone_ = float(self.get_parameter('lane_edge_stale_cone').value)
            if cone_ > 0.0 and now > 0.0 and now - self.lane_line[4] > 0.25:
                gdir_ = pose[2] + math.atan2(goal_b[1], goal_b[0])
                dev_ = abs(math.atan2(math.sin(gdir_ - lane_edge[2]), math.cos(gdir_ - lane_edge[2])))
                if dev_ > cone_ and gdist0 > 0.5:
                    lane_edge = None
        if lane_edge is not None:
            self.lane_half = float(self.get_parameter('lane_half_width').value)
            self.lane_edge_margin = float(self.get_parameter('lane_edge_margin_m').value)
            lane_gap0 = float(lane_edge_gap(pose[0], pose[1], pose[2], lane_edge, self.lane_half, self.HALF_L, self.HALF_W))
        # tape map near the rover: the wall the footprint must not cross. The fitted lane arc (lane_edge) is only the fallback when
        # the map holds no tape around the rover (start of the run, untaped ground).
        tape = self._tape_pts(pose[0], pose[1], pose[2]) if pose is not None else np.zeros((0, 3))
        self.tape_margin = float(self.get_parameter('lane_edge_margin_m').value)
        tape_gap0 = float(self._clearance(np.zeros(1), np.zeros(1), np.zeros(1), tape)[0]) if tape.shape[0] else 9.0
        soft_cap, soft_w = 0.0, 0.0
        if obs.shape[0] and getattr(self, '_soft_pass', False):
            ahead_ = (obs[:, 0] > 0.0) & (obs[:, 0] < float(self.get_parameter('lane_soft_ahead_m').value)) & (np.abs(obs[:, 1]) < float(self.get_parameter('lane_half_width').value))
            if bool(np.any(ahead_)):
                # user rule 2026-12-04: the tape may be crossed only when NO legal gap exists. Widest free stretch across the lane
                # beside the obstacles ahead (lane frame when the lane arc is known, else the rover frame); a gap the footprint
                # fits with both margins keeps the hard wall (course sim 'tight gap': soft pass crossed the tape by 1-2 cm)
                oa = obs[ahead_]
                if lane_edge is not None:
                    c_, s_ = math.cos(pose[2]), math.sin(pose[2])
                    wx_, wy_ = pose[0] + c_ * oa[:, 0] - s_ * oa[:, 1], pose[1] + s_ * oa[:, 0] + c_ * oa[:, 1]
                    px_, py_, a_, k_ = lane_edge
                    dx_, dy_ = wx_ - px_, wy_ - py_
                    lat_, alg_ = lane_lat_along(wx_, wy_, lane_edge)
                else:
                    lat_, alg_ = oa[:, 1], oa[:, 0]
                need_ = 2.0 * self.HALF_W + self.margin + self.tape_margin
                hl_ = float(self.get_parameter('lane_half_width').value)
                # one cross-section per obstacle: only obstacles the body can be beside AT THE SAME TIME (along-lane distance below the
                # footprint length plus both radii) close the gap together; a slalom (cones 1.6 m apart) is not a blocked lane
                blocked_ = False
                for i_ in range(oa.shape[0]):
                    grp_ = np.abs(alg_ - alg_[i_]) < 2.0 * self.HALF_L + oa[:, 2] + oa[i_, 2]
                    if lane_widest_gap(lat_[grp_], oa[grp_, 2], hl_) < need_:
                        blocked_ = True
                        break
                if blocked_:
                    soft_cap = float(self.get_parameter('lane_soft_cap_m').value)
                    soft_w = float(self.get_parameter('lane_soft_w').value)
        if getattr(self, '_soft_pass', False) and soft_cap == 0.0:
            # The soft pass only runs when the HARD pass found no forward arc. If the obstacle gap logic above did not open the soft wall
            # (a legal gap exists, or nothing is in the lane), the arcs were cut by tape alone: map / held edge misplaced by the pose error
            # (S9 run 7: n_obs=0; run 9: obstacles 2.5 m away, 'gap exists', yet every arc cut: 56 s at the U-turn). A tape is never a
            # reason to stop: cross it by the least amount (penalised). LiDAR obstacles and the boundary stay hard.
            if float(self.get_parameter('tape_only_cap_m').value) > 0.0:
                soft_cap = float(self.get_parameter('tape_only_cap_m').value)
                soft_w = float(self.get_parameter('lane_soft_w').value)
        apf = None
        if self.get_parameter('apf_enabled').value and obs.shape[0]:
            rng_ = float(self.get_parameter('apf_range_m').value)
            near_ = obs[np.hypot(obs[:, 0], obs[:, 1]) < rng_ + max(self.max_v * self.T, 0.3) + self.HALF_L]
            gf, gr = float(self.get_parameter('apf_front_gain').value), float(self.get_parameter('apf_rear_gain').value)
            cosb = near_[:, 0] / np.maximum(np.hypot(near_[:, 0], near_[:, 1]), 1e-6)     # bearing from the rover NOW: 1 ahead, -1 behind
            apf = (near_[:, :2], gf + (gr - gf) * (1.0 - cosb) / 2.0, rng_, float(self.get_parameter('apf_w').value))
        look_w = float(self.get_parameter('look_ext_w').value)
        look_m = max(float(self.get_parameter('look_ext_m').value), 0.2)
        w_slew = float(self.get_parameter('w_slew').value)
        best, best_score = None, -1e9
        best_rev, best_rev_score = None, -1e9
        self.dyn_rejects = 0
        horizon_len = max(self.max_v * self.T, 0.3)
        _dbg = [] if os.environ.get('IGVC_ARC_DEBUG') else None
        clr0_static = float(self._clearance(np.zeros(1), np.zeros(1), np.zeros(1), obs)[0]) if obs.shape[0] else 9.0
        # two-sided squeeze (cone on one side, tape on the other, both at their margins): the cone side may use part of the 0.05 m pad
        # lidar_obstacle_node adds to every cluster radius. The tape rule is unchanged. (2026-12-04 course sim 'tight gap' 0.98 m:
        # every arc, reverse too, lost 1 cm on one side and the rover froze in a gap 0.25 m wider than its body)
        obs_margin = self.margin
        if clr0_static < self.margin + 0.02 and min(tape_gap0, lane_gap0 if lane_edge is not None else 9.0) < self.tape_margin + 0.03:
            obs_margin = self.margin - float(self.get_parameter('squeeze_pad_use_m').value)
        for v, w in cands:
            if soft and v <= 0.0:
                continue                          # the soft pass exists only to find a FORWARD way past (stand/reverse: hard pass)
            x, y, th = self._rollout(v, w)
            clr = self._clearance(x, y, th, obs)
            clr_raw = clr
            if _dbg is not None:
                _c = [float(clr.min())]
            dc = None
            cross_bonus = 0.0
            evade_pen = 0.0
            if evading:
                # evade: get as far out of the mover's way as possible. An arc that still meets the predicted mover is NOT dropped
                # (head-on in a lane every arc may meet it: dropping all of them left the rover standing in its path); it pays for
                # how deep it meets it, so the arc that leaves its path fastest wins. Static obstacles still cut the arc.
                xe_, ye_, te_ = self._extend_arc(v, x, y, th)
                dc = self._dyn_clearance_timed(xe_, ye_, te_, pose[0], pose[1], pose[2], now)
                dmin = float(dc.min())
                if dmin < self.margin + 0.30:
                    evade_pen = 3.0 + 6.0 * (self.margin + 0.30 - dmin)
            elif pose is not None:
                du = self._track_clearance(x, y, th, pose[0], pose[1], pose[2], now)
                if du is not None:
                    clr = np.minimum(clr, du)     # unmeasured detections: bounded 'could move' regions
                if movers:
                    # mover band + door: an arc may enter a band (the floor a mover sweeps) only while the time-indexed check of the
                    # whole crossing (arc continued straight to EVADE_LOOK_T) stays clear of the predicted mover. Door shut: the band
                    # is an obstacle, so the stop-before rule makes the rover wait OUTSIDE it, never in the mover's path.
                    xe_, ye_, te_ = self._extend_arc(v, x, y, th)
                    door, tc, bc = self._mover_door(movers, xe_, ye_, te_, pose, now)
                    tc_use = tc[:self.steps]
                    if tc_stand is not None:
                        tc_use = np.where(tc_use >= tc_stand - 0.01, 9.0, tc_use)
                    clr = np.minimum(clr, tc_use)
                    if self.cw_dec.hold and float(bc.min()) < self.margin:
                        door = False               # crossing_wait WATCH / WAIT: the band stays shut until the dash
                    if door and (self.in_band or float(bc.min()) < self.margin):
                        cross_bonus = float(self.get_parameter('cross_speed_w').value) * v / self.max_v
                    if not door:
                        self.dyn_rejects += 1
                        if not self.in_band:
                            clr = np.minimum(clr, bc[:self.steps])
            bad = clr < obs_margin
            if clr0_static < self.margin:
                # already inside the margin (squeezed past a cone): an arc that never gets closer than now is allowed, as for the
                # tape; it lets the rover slide past and away instead of freezing (2026-12-04 course sim, curve + cone)
                bad = bad & (clr < clr0_static - 0.01)
            if self.boundary is not None and pose is not None:
                bad = bad | (self._boundary_gap(x, y, th, pose) < self.boundary_margin)   # leaving / hugging the arena edge cuts the arc
            exc = None                         # (steps,) m past the normal tape margin (soft wall)
            if tape.shape[0]:
                tg = self._clearance(x, y, th, tape)
                worse = tg < tape_gap0 - 0.01
                bad = bad | ((tg < self.tape_margin - soft_cap) & worse)   # crossing remembered tape cuts the arc (never a way back in)
                exc = np.where(worse, np.maximum(self.tape_margin - tg, 0.0), 0.0)
                tape_min_ = float(tg[worse].min()) if bool(worse.any()) else 9.0
            else:
                tape_min_ = 9.0
            if lane_edge is not None:          # both cuts: the map may not yet hold the tape on one side (S3 'two movers': lane_out 0.80)
                wx_, wy_, wth_ = self._arc_world(x, y, th, pose)
                lg = lane_edge_gap(wx_, wy_, wth_, lane_edge, self.lane_half, self.HALF_L, self.HALF_W)
                worse = lg < lane_gap0 - 0.01
                bad = bad | ((lg < self.lane_edge_margin - soft_cap) & worse)   # crossing the tape cuts the arc (never blocks a way back in)
                e2 = np.where(worse, np.maximum(self.lane_edge_margin - lg, 0.0), 0.0)
                exc = e2 if exc is None else np.maximum(exc, e2)
            hit = np.nonzero(bad)[0]
            n_ok = len(clr) if hit.size == 0 else int(hit[0])
            if hit.size and v > 0.0 and not self._shadow and pose is not None:
                # sensor-use counters: which source alone cut this arc (cheap: the per-source clearance is computed only for cut arcs)
                n_l_ = obs.shape[0] - self.n_us_obs
                if self.n_us_obs > 0 and obs.shape[0]:
                    m_l_ = float(self._clearance(x, y, th, obs[:n_l_]).min()) if n_l_ > 0 else 9.0
                    m_u_ = float(self._clearance(x, y, th, obs[n_l_:]).min())
                else:
                    m_l_, m_u_ = (float(clr_raw.min()) if obs.shape[0] else 9.0), 9.0
                self._cut |= arc_cut_source(m_l_, m_u_, tape_min_, obs_margin, self.tape_margin - soft_cap)
            if _dbg is not None and v > 0.0:
                _why = ('obs' if (clr < self.margin).any() else '') + ('tape' if tape.shape[0] and ((tg < self.tape_margin - soft_cap) & (tg < tape_gap0 - 0.01)).any() else '') \
                    + ('edge' if lane_edge is not None and ((lg < self.lane_edge_margin - soft_cap) & (lg < lane_gap0 - 0.01)).any() else '')
                _dbg.append((round(v, 2), round(w, 2), n_ok, _why, round(_c[0], 2)))
            if hit.size:
                travelled = v * self.dt * n_ok
                v_stop = max(v, self.meas_speed)  # the rover still moves at its MEASURED speed while it slows to v (audit B2)
                if v > 0.0 and travelled < v_stop * v_stop / (2.0 * self.a_dec) + 0.05:
                    continue                      # cannot stop in time
                if v < 0.0 and n_ok < 3:
                    continue                      # reversing into something within 0.3 s (audit B3)
                if v == 0.0 and n_ok == 0:
                    continue                      # rotating in place would sweep into something
            if n_ok == 0:
                continue
            xe, ye, te = x[n_ok - 1], y[n_ok - 1], th[n_ok - 1]
            dist_end = math.hypot(goal_b[0] - xe, goal_b[1] - ye)
            progress = (gdist0 - dist_end) / min(horizon_len, max(gdist0, 0.3))
            bearing = math.atan2(goal_b[1] - ye, goal_b[0] - xe) + heading_bias
            herr = abs(math.atan2(math.sin(bearing - te), math.cos(bearing - te))) / math.pi
            min_clr = float(clr[:n_ok].min())
            far_clr = min(min_clr, 2.0) / 2.0     # clearance cost from the sensing range (2 m), for static and moving alike: bend away early
            score = (1.6 * progress - 1.1 * herr + 0.7 * min(min_clr, 0.8) / 0.8 + self.far_clear_w * far_clr
                     + self.speed_score_w * v / self.max_v - 0.12 * abs(w - self.prev_w) / self.max_w
                     - self.speed_change_w * abs(v - self.prev_v) / self.max_v)
            if lane_cue is not None:
                cl_, ch_ = lane_end_cost(lane_cue[0], lane_cue[1], xe, ye, te)
                score -= self.lane_w * cl_ + self.lane_hw * ch_
            if self.soft_segs is not None and pose is not None and self.soft_w > 0.0:
                wx_s, wy_s, _ = self._arc_world(x[:n_ok], y[:n_ok], th[:n_ok], pose)
                score -= self.soft_w * soft_map_penalty(wx_s, wy_s, self.soft_segs, self.HALF_W, self.soft_range)   # soft only: never cuts an arc
            score -= evade_pen
            score += cross_bonus
            if evading and getattr(self, 'evade_side', 0.0) and ye * self.evade_side < -0.05:
                score -= 1.5                      # arc ends on the side the rover did not commit to
            if apf is not None and apf[0].shape[0]:
                d = np.maximum(np.hypot(apf[0][:, 0] - xe, apf[0][:, 1] - ye) - self.HALF_W, 0.05)
                u = float(np.sum(apf[1] * np.where(d < apf[2], (1.0 / d - 1.0 / apf[2]) ** 2, 0.0)))
                score -= apf[3] * math.tanh(u / 5.0)
            if not evading:
                score -= 2.0 * max(0.0, abs(w - self.prev_w) - w_slew)
            if hit.size:
                score -= 0.8                      # truncated arc: obstacle ahead
            elif look_w > 0.0 and v > 0.0 and obs.shape[0]:
                # The arc horizon is v * T (0.6 m at 0.2 m/s): a cone 1.1 m ahead is invisible to it, the straight arc looks free and the
                # rover creeps up to the cone, where a turn no longer clears its corner (slalom e36 0/5). Continue the arc straight for
                # look_m and pay for the obstacle it then meets, so the rover bends away EARLY.
                ks_ = np.arange(1, int(look_m / 0.1) + 1) * 0.1
                cth_, sth_ = math.cos(te), math.sin(te)
                cl_ = self._clearance(xe + ks_ * cth_, ye + ks_ * sth_, np.full(ks_.shape, te), obs)
                eh_ = np.nonzero(cl_ < self.margin)[0]
                if eh_.size:
                    score -= look_w * (1.0 - float(ks_[eh_[0]]) / look_m)
            if v == 0.0 and gdist0 > 1.0 and not evading and not (movers and not self.in_band):    # waiting outside a mover band is the plan, not a stall (the penalty made the rover turn away and leave)
                score -= float(self.get_parameter('stand_still_pen').value)
            ex_ = float(exc[:n_ok].max()) if (exc is not None and soft_cap > 0.0) else 0.0
            if ex_ > 0.0:
                score -= 0.3 + soft_w * ex_       # soft wall: over the tape only as the last forward choice, by the least amount
            if _dbg is not None and (v > 0.0 or (v == 0.0 and abs(w) < 0.2)):
                _dbg.append((round(v, 2), round(w, 2), n_ok, 'S', round(score, 2), round(progress, 2), round(herr, 2), round(min_clr, 2),
                             0.0 if apf is None or not apf[0].shape[0] else round(apf[3] * math.tanh(u / 5.0), 2), bool(hit.size)))
            if v < 0.0:
                # reverse is the LAST resort (user, 2026-12-03): it is kept apart and used only when no forward arc and no turn on the
                # spot is admissible at all, whatever its score
                if score > best_rev_score:
                    best_rev, best_rev_score = (v, w), score
                continue
            if score > best_score:
                best, best_score = (v, w), score
        if _dbg is not None and now - getattr(self, '_dbg_t%d' % soft, -9) > 0.25:
            setattr(self, '_dbg_t%d' % soft, now)
            self.get_logger().info('ARCDBG g0_tape=%.2f g0_edge=%s soft=%.2f best=%s %s' % (tape_gap0, None if lane_edge is None else round(lane_gap0, 2), soft_cap, best, sorted([q for q in _dbg if q[3] == 'S'], key=lambda q: -q[4])[:10]))
        if best_rev is not None and (best is None or (backing and (best[0] <= 0.0 or self.backout_plan is not None)) or contact_ or (self.in_band and best[0] <= 0.0)):
            # ladder 2 (back off): reverse beats standing still / turning on the spot. Standing still, arc (0, 0), is always admissible,
            # so without this the back-off never happened and the rover stood wedged until the mission timed out
            # (2026-12-04 S9 e36 slalom + course sim 'slalom e36': nose 0.17 m behind cone 2, no turn clear of the margin)
            best = best_rev
        if best is not None:
            return best[0], best[1], True
        # nothing forward is admissible. Outside every mover band and no predicted mover reaches this spot: stop and wait
        if pose is not None and (self.movers or self.dyn_tracks) and not self.in_band:
            x, y, th = self._rollout(0.0, 0.0)
            tcs = (self._mover_door(self.movers, x, y, th, pose, now)[1] if self.movers else np.full(x.shape, 9.0))
            if tcs.min() >= self.margin * 0.5:
                return 0.0, 0.0, True
        # otherwise back out slowly
        if self.rev_cycles > 10 or self._rear_unsafe(pose, now):
            return 0.0, 0.0, False                 # reversed for 1 s already, or a mover may be in the blind zone behind
        for w in (0.0, 0.7, -0.7):
            x, y, th = self._rollout(self.rev_v, w)
            if self._clearance(x, y, th, obs).min() >= self.margin * 0.5 and (pose is None or self._recovery_ok(x, y, th, pose)):
                return self.rev_v, w, True
        return 0.0, 0.0, False

    @staticmethod
    def _to_base(gx, gy, rx, ry, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return ((gx - rx) * c + (gy - ry) * s, -(gx - rx) * s + (gy - ry) * c)

    DETOUR_LEAN = 1.3            # rad the goal bearing is rotated while a detour is active
    DETOUR_HOLD_S = 14.0

    def _corridor_clear(self, goal_b, obs):
        """True when the footprint can drive straight at the goal (up to 2.5 m) without coming within the margin of anything."""
        b = math.atan2(goal_b[1], goal_b[0])
        st = np.arange(1, 26) * 0.1
        st = st[st <= max(0.1, math.hypot(goal_b[0], goal_b[1]))]
        clr = self._clearance(st * math.cos(b), st * math.sin(b), np.full(st.shape, b), obs)
        return bool(clr.min() >= self.margin)

    BACKOFF_MIN_M, BACKOFF_MAX_M, BACKOFF_STEP_M, BACKOFF_MAX_CYCLES = 0.2, 1.5, 0.1, 3
    BACKOFF_COMMIT_S = 6.0

    BACKOFF_MIN_PROGRESS_M, BACKOFF_MAX_TURN = 0.5, 1.0

    BACKOFF_EXT_M = 1.2

    def _backoff_arc_goes_on(self, x, y, th, gx, gy, obs):
        """A forward arc counts after a back-off only when it really gets past the obstacle: clear by the margin, then 1.2 m straight on at
        its end heading also clear (a straight arc that merely stops short of the wall is not a way past), closes on the goal by >= 0.5 m
        and does not curl back (end heading within 1 rad; a w = 1.4 circle on the spot is 'clear' but goes nowhere)."""
        if float(self._clearance(x, y, th, obs).min()) < self.margin:
            return False
        if not (abs(float(th[-1])) <= self.BACKOFF_MAX_TURN
                and math.hypot(gx, gy) - math.hypot(gx - float(x[-1]), gy - float(y[-1])) >= self.BACKOFF_MIN_PROGRESS_M):
            return False
        k = np.arange(1, int(self.BACKOFF_EXT_M / 0.1) + 1) * 0.1
        te = float(th[-1])
        xe, ye = float(x[-1]) + k * math.cos(te), float(y[-1]) + k * math.sin(te)
        return float(self._clearance(xe, ye, np.full(k.shape, te), obs).min()) >= self.margin

    def _backoff_plan(self, goal_b, obs, pose=None, now=0.0):
        """Geometric back-off (user 2026-12-05: "if we know we need x distance to steer around it, back track by x"). Smallest straight
        reverse distance x (0.2 .. 1.5 m, 0.1 m steps) after which some forward arc (v = 0.3 m/s, the planner's own rollout and
        clearance, full 3 s horizon) is clear of the obstacle memory by the safety margin AND closes on the goal. The reverse path
        itself must be clear (rear footprint vs obstacles, tape map, taped path, boundary): x is cut to what is safe behind.
        -> (x, side, safe_cut) with side +1 left / -1 right / 0 straight; None when nothing works or reversing is unsafe."""
        if pose is None or self._rear_unsafe(pose, now):
            return None
        d_safe = 0.0
        for k in range(1, int(round(self.BACKOFF_MAX_M / 0.05)) + 1):
            d = 0.05 * k
            x = np.array([-d])
            z = np.zeros(1)
            if (self._clearance(x, z, z, obs).min() < self.margin * 0.5 or not self._recovery_ok(x, z, z, pose)):
                break
            d_safe = d
        if d_safe < self.BACKOFF_MIN_M - 1e-6:
            return None
        v = float(self.v_samples[min(3, len(self.v_samples) - 1)])
        arcs = [self._rollout(v, float(w)) + (float(w),) for w in self.w_samples]
        gd0 = math.hypot(goal_b[0], goal_b[1])
        best = None
        for d in np.arange(self.BACKOFF_MIN_M, self.BACKOFF_MAX_M + 1e-6, self.BACKOFF_STEP_M):
            if d > d_safe + 1e-6:
                break
            ob = obs.copy()
            ob[:, 0] += d                                   # the rover stands d further back: obstacles move d forward in its frame
            gx_, gy_ = goal_b[0] + d, goal_b[1]
            cb, sb = math.cos(pose[2]), math.sin(pose[2])
            pose_b = (pose[0] - d * cb, pose[1] - d * sb, pose[2])
            for x, y, th, w in arcs:
                if not self._backoff_arc_goes_on(x, y, th, gx_, gy_, ob):
                    continue
                if not bool(np.all(self._lane_ok(*self._arc_world(x, y, th, pose_b), pose_b))):
                    continue
                if self.boundary is not None and float(self._boundary_gap(x, y, th, pose_b).min()) < self.boundary_margin:
                    continue
                end = math.hypot(gx_ - x[-1], gy_ - y[-1])
                if best is None or end < best[0]:
                    best = (end, w)
            if best is not None:
                side = 0.0 if abs(best[1]) < 0.05 else (1.0 if best[1] > 0.0 else -1.0)
                return float(d), side, False
        return float(d_safe), 0.0, True                    # no arc clears even at the safe limit: reverse that far (best effort)

    def _start_backoff(self, now, default_s, ctx):
        """Start a back-off of computed length, or the old timed one when no plan exists / 3 cycles at this obstacle were not enough."""
        self.backout_until = now + default_s
        if ctx is None:
            return
        goal_b, obs, pose = ctx
        ahead = obs[(obs[:, 0] > 0.0) & (np.abs(obs[:, 1]) < self.HALF_W + 0.3)] if obs.shape[0] else obs
        key = None
        if ahead.shape[0]:
            o = ahead[np.argmin(ahead[:, 0])]
            c, s_ = math.cos(pose[2]), math.sin(pose[2])
            key = (round((pose[0] + c * o[0] - s_ * o[1]) / 0.5), round((pose[1] + s_ * o[0] + c * o[1]) / 0.5))
        self.bo_counts = {k: q for k, q in self.bo_counts.items() if now - q[1] < 90.0}
        n = self.bo_counts.get(key, (0, now))[0]
        if n >= self.BACKOFF_MAX_CYCLES:
            return                                          # three computed back-offs here did not free the rover: the existing escape logic takes over
        plan = self._backoff_plan(goal_b, obs, pose, now)
        if plan is None:
            return
        dist, side, cut = plan
        self.bo_counts[key] = (n + 1, now)
        self.backout_plan = dict(x0=pose[0], y0=pose[1], dist=dist, side=side, start=now)
        self.backout_until = now + dist / abs(self.rev_v) + 1.0
        what = {1.0: 'left', -1.0: 'right', 0.0: 'forward'}[side]
        self.get_logger().info(f'stuck: backing off {dist:.2f} m to clear {what} arc' + (' (no forward arc clears even there: reverse as far as is safe)' if cut else '')
                               + f' [cycle {n + 1}/{self.BACKOFF_MAX_CYCLES}]')

    def _backoff_tick(self, rx, ry, now):
        """End of a computed back-off: distance driven (or time cap / another mode reset backout_until). Then commit to the found side for a
        short time, so the rover does not flip-flop between the two sides."""
        bp = self.backout_plan
        if bp is None:
            return
        got = math.hypot(rx - bp['x0'], ry - bp['y0'])
        done = got >= bp['dist'] - 0.03
        if done or now >= self.backout_until:
            self.backout_plan = None
            self.backout_until = 0.0
            if not done:
                self.get_logger().info(f'stuck: back-off ended after {got:.2f} of {bp["dist"]:.2f} m (reverse blocked or timed out)')
            if bp['side'] != 0.0 and self.detour is None and self.escape_goal is None:
                self.detour = (bp['side'], now + self.BACKOFF_COMMIT_S)
                self.get_logger().info(f'stuck: back-off done ({got:.2f} m), committed to the {"left" if bp["side"] > 0 else "right"} for {self.BACKOFF_COMMIT_S:.0f} s')
            elif done:
                self.get_logger().info(f'stuck: back-off done ({got:.2f} m), forward again')

    def _rear_free_m(self, pose, obs, now, limit=1.5):
        """Free straight room behind the rover (m, 0.05 m steps up to `limit`): footprint clear of the obstacle memory, tape map, taped path, boundary."""
        if pose is None or self._rear_unsafe(pose, now):
            return 0.0
        d_safe = 0.0
        for k in range(1, int(round(limit / 0.05)) + 1):
            d = 0.05 * k
            x, z = np.array([-d]), np.zeros(1)
            if self._clearance(x, z, z, obs).min() < self.margin * 0.5 or not self._recovery_ok(x, z, z, pose):
                break
            d_safe = d
        return d_safe

    def _rev_commit_step(self, rx, ry, yaw, obs, dist_goal, now, mover_near, in_cor):
        """Blocked nose: reverse straight far enough to turn, then pass on ONE side (side_lock). Returns (v, w, True) while the reverse runs, else None.
        Start: nose gap < rev_commit_trigger_m, the rover has stood still rev_commit_still_s, no mover near, goal > 0.8 m, outside narrow / corridor,
        at most rev_commit_max_tries per obstacle. The reverse is driven to its distance by the direct command, not by arc scores."""
        gp_ = self.get_parameter
        if abs(self.meas_speed) < 0.05:
            self.still_since = now if self.still_since is None else self.still_since
        else:
            self.still_since = None
        pose = (rx, ry, yaw)
        rc = self.rev_commit
        if rc is not None:
            moved = math.hypot(rx - rc['x0'], ry - rc['y0'])
            left_ = max(0.05, min(0.3, rc['dist'] - moved))     # only the stretch still to drive has to be free
            xr = -np.arange(1, int(round(left_ / 0.05)) + 1) * 0.05
            zr = np.zeros(xr.shape)
            rear_ok = (not self._rear_unsafe(pose, now) and float(self._clearance(xr, zr, zr, obs).min()) >= self.margin * 0.5
                       and self._recovery_ok(xr, zr, zr, pose))
            st = rev_commit_tick(moved, rc['dist'], now - rc['t0'], rc['tmax'], rear_ok)
            if st == 'go':
                return self.rev_v, 0.0, True
            self.rev_commit = None
            self.still_since = None                           # the next start needs a fresh stand-still: no retry storm
            self.side_lock.refresh(now, float(gp_('side_hold_s').value))
            self.detour = (0.4 * rc['side'], now + float(gp_('side_hold_s').value))
            gap_ = nose_gap_ahead(obs, self.HALF_L, self.HALF_W)
            self.get_logger().info(f'reverse-commit: {st}, moved {moved:.2f} of {rc["dist"]:.2f} m, nose gap {gap_:.2f} m, passing on the '
                                   f'{"left" if rc["side"] > 0 else "right"} (side held {float(gp_("side_hold_s").value):.0f} s)')
            return None
        if (not gp_('rev_commit_enabled').value or self.narrow_on or in_cor or mover_near or dist_goal <= 0.8 or not obs.shape[0]
                or self.still_since is None or now - self.still_since < float(gp_('rev_commit_still_s').value)):
            return None
        gap = nose_gap_ahead(obs, self.HALF_L, self.HALF_W)
        if gap >= float(gp_('rev_commit_trigger_m').value):
            return None
        ahead = obs[(obs[:, 0] > 0.0) & (np.abs(obs[:, 1]) < self.HALF_W + 0.1)]
        o = ahead[int(np.argmin(ahead[:, 0]))]
        c_, s_ = math.cos(yaw), math.sin(yaw)
        key = (round((rx + c_ * o[0] - s_ * o[1]) / 0.5), round((ry + s_ * o[0] + c_ * o[1]) / 0.5))
        self.rc_counts = {k: q for k, q in self.rc_counts.items() if now - q[1] < 90.0}
        n = self.rc_counts.get(key, (0, now))[0]
        if n >= int(gp_('rev_commit_max_tries').value):
            return None                                           # bounded: the escape waypoint / computed back-off take over
        rear = self._rear_free_m(pose, obs, now, float(gp_('rev_commit_max_m').value))
        dist, st = reverse_needed(gap, float(gp_('rev_commit_turn_clear_m').value), rear, float(gp_('rev_commit_max_m').value),
                                  float(gp_('rev_commit_min_m').value))
        if st != 'ok':
            return None
        blk_ = obs[(obs[:, 0] > 0.0) & (obs[:, 0] < self.HALF_L + 3.0) & (np.abs(obs[:, 1]) < self.HALF_W + 0.6)]
        side = self.side_lock.get(now)
        why = 'held'
        if side == 0.0:
            fs = self._free_sides(blk_, obs, rx, ry, yaw)
            side = (choose_side(fs[0], fs[1], tie=-1.0 if float(np.mean(blk_[:, 1])) > 0.0 else 1.0, pref=self.side_pref,
                                min_gap=2.0 * self.HALF_W + 2.0 * self.margin) if fs is not None else (self.side_pref or 1.0))
            if self.side_commit is not None and now <= self.side_commit['until']:
                side, why = self.side_commit['side'], 'obstacle side commitment'
            else:
                why = f'gap left {fs[0]:.2f} m / right {fs[1]:.2f} m' if fs is not None else 'no gap data'
            side = self.side_lock.set(side, now, float(gp_('side_hold_s').value))
        self.rc_counts[key] = (n + 1, now)
        self.detour = None
        self.escape_goal = None
        self.backout_plan = None
        self.backout_until = 0.0
        self.rev_commit = dict(x0=rx, y0=ry, dist=dist, side=side, t0=now, tmax=dist / abs(self.rev_v) + 3.0)
        self.get_logger().info(f'reverse-commit: nose gap {gap:.2f} m < {float(gp_("rev_commit_trigger_m").value):.2f} m, reversing {dist:.2f} m straight '
                               f'(room behind {rear:.2f} m) to get turning room, then the {"left" if side > 0 else "right"} ({why}) [try {n + 1}/{int(gp_("rev_commit_max_tries").value)}]')
        return self.rev_v, 0.0, True

    BOXED_IN_GAP = 0.30      # m: an obstacle this close to the nose (inside the footprint width) leaves no forward arc

    def _boxed_in(self, obs):
        """True when something touches or nearly touches the front of the footprint. A detour only leans the goal bearing and every
        forward arc is rejected there, so the rover has to back out first (escape waypoint + reverse). S3 head-on: a mover parked
        against the nose left the rover stuck in detour cycles for 140 s (2026-12-02)."""
        if not obs.shape[0]:
            return False
        return bool(np.any((obs[:, 0] > 0.0) & (obs[:, 0] < self.HALF_L + self.BOXED_IN_GAP) & (np.abs(obs[:, 1]) < self.HALF_W + 0.1)))

    DETOUR_MIN_FREE_M = 0.6

    def _detour_side(self, goal_b, obs, pose=None):
        """Side (+1 left, -1 right) to pass the obstacle that blocks the goal line: the side with more free sweep (clear of obstacles
        AND inside the taped path), ties to the left. None when neither side has DETOUR_MIN_FREE_M of free sweep (a corridor, a
        tunnel, a narrow lane): a detour there only drives into the wall or out of the path."""
        best, best_n = None, int(round(self.DETOUR_MIN_FREE_M / 0.1)) - 1
        min_n = best_n
        n_by = {}
        b0 = math.atan2(goal_b[1], goal_b[0])
        for side in (1.0, -1.0):
            ang = b0 + side * self.DETOUR_LEAN
            st = np.arange(1, 13) * 0.1
            bx, by, bth = st * math.cos(ang), st * math.sin(ang), np.full(st.shape, ang)
            ok = self._clearance(bx, by, bth, obs) >= self.margin
            if pose is not None:
                c, s_ = math.cos(pose[2]), math.sin(pose[2])
                ok &= self._lane_ok(pose[0] + c * bx - s_ * by, pose[1] + s_ * bx + c * by, pose[2] + bth, pose)
            n_ok = int(np.sum(np.cumprod(ok)))
            n_by[side] = n_ok
            if n_ok > best_n:
                best, best_n = side, n_ok
        if self.side_pref != 0.0 and n_by.get(self.side_pref, 0) > min_n:
            return self.side_pref                   # owner 2026-12-19: the preferred side whenever it is passable
        return best

    APPROACH_CAP_V = 0.3     # m/s: early-avoid speed (old rpi code: 70 % at 1.0 m) from APPROACH_CAP_M in front of the nose
    APPROACH_CAP_M = 1.5

    def _side_decision(self, blk, obs, rx, ry, yaw, now):
        """Ordered side for a static obstacle on the path (+-0.4 detour lean, None = no lane: caller uses _free_sides). Inside the lane
        first (side with more room beside the obstacle between it and the tape), outside the tape second (smaller crossing, through the
        soft pass). Held (side_commit) until the obstacle is passed. One log line per decision."""
        if self.lane_line is None or not blk.shape[0]:
            return None
        c, s_ = math.cos(yaw), math.sin(yaw)
        prev_out_ = None
        if self.side_commit is not None and now > self.side_commit['until']:
            # the 14 s timer ran out while the same obstacle still blocks. An INSIDE-lane side is kept (map 2 barrel: right, then left
            # after 14 s). An OUTSIDE side (tape crossing) is not kept: a legal inside gap that shows up later wins (user rule: tape only
            # when no legal gap exists); only a second outside decision keeps the old side.
            bn_ = blk[int(np.argmin(blk[:, 0]))]
            ext_ = side_commit_extend(self.side_commit, (rx + c * bn_[0] - s_ * bn_[1], ry + s_ * bn_[0] + c * bn_[1]), now,
                                      self.DETOUR_HOLD_S, self.side_commit.get('born', now), float(self.get_parameter('side_commit_max_s').value))
            if ext_ is not None and ext_['kind'] == 'inside':
                self.side_commit = ext_
                self.get_logger().info(f'obstacle ahead: side commitment renewed ({"left" if ext_["side"] > 0 else "right"}, inside the lane)')
            elif ext_ is not None:
                prev_out_ = ext_
        if side_commit_valid(self.side_commit, rx, ry, yaw, now, self.HALF_L):
            return 0.4 * self.side_commit['side']
        line = self.lane_line[:4]
        hl = float(self.get_parameter('lane_half_width').value)
        ahead = obs[(obs[:, 0] > -0.2) & (obs[:, 0] < float(self.get_parameter('lane_soft_ahead_m').value) + 0.5)]
        wx, wy = rx + c * ahead[:, 0] - s_ * ahead[:, 1], ry + s_ * ahead[:, 0] + c * ahead[:, 1]
        lat, alg = lane_lat_along(wx, wy, line)
        bwx_all = rx + c * blk[:, 0] - s_ * blk[:, 1]
        bwy_all = ry + s_ * blk[:, 0] + c * blk[:, 1]
        blat_all, _ = lane_lat_along(bwx_all, bwy_all, line)
        in_lane_idx = np.flatnonzero(np.abs(blat_all) < hl + blk[:, 2])
        b = blk[in_lane_idx[int(np.argmin(blk[in_lane_idx, 0]))]] if in_lane_idx.size else blk[int(np.argmin(blk[:, 0]))]
        bwx, bwy = rx + c * b[0] - s_ * b[1], ry + s_ * b[0] + c * b[1]
        blat, balg = (float(q[0]) for q in lane_lat_along([bwx], [bwy], line))
        grp = (np.abs(alg - balg) < 2.0 * self.HALF_L + ahead[:, 2] + float(b[2])) & (np.abs(lat) < hl + ahead[:, 2])
        side, kind, room, cross = side_choice(lat[grp], ahead[grp, 2], blat, hl, self.HALF_W, self.margin,
                                              float(self.get_parameter('lane_edge_margin_m').value),
                                              tie=-1.0 if float(np.mean(blk[:, 1])) > 0.0 else 1.0, pref=self.side_pref)
        born_ = now
        if prev_out_ is not None:
            born_ = prev_out_.get('born', now)
            if kind == 'outside' and side != prev_out_['side']:
                self.get_logger().info(f'obstacle ahead: outside-lane side kept ({"left" if prev_out_["side"] > 0 else "right"}), no flip')
                side = prev_out_['side']
        self.side_commit = dict(side=side, kind=kind, wx=bwx, wy=bwy, until=now + self.DETOUR_HOLD_S, born=born_)
        nm = 'left' if side > 0 else 'right'
        self.get_logger().info(f'obstacle ahead: side={nm} inside-lane room={room:.2f} m' if kind == 'inside'
                               else f'obstacle ahead: side={nm} outside-lane (no room inside) tape crossing={cross:.2f} m, soft pass')
        return 0.4 * side

    def _pref_from_gaps(self, fs):
        """Preferred side (+1 / -1) when both gaps beside the blocker fit the body (2 * HALF_W + 2 * margin), else None."""
        if self.side_pref == 0.0 or fs is None:
            return None
        return pref_side(self.side_pref, fs[0], fs[1], 2.0 * self.HALF_W + 2.0 * self.margin)

    def _free_sides(self, blk, obs, rx, ry, yaw):
        """(free_left, free_right) m: lateral gap beside the nearest blocking obstacle up to the next wall (remembered tape or
        another obstacle) at the same distance ahead, base_link. 2026-12-04 S11 'two cones': the side from the mean of the blocking
        points chose the side pressed against the tape."""
        if not blk.shape[0]:
            return None
        x0 = float(blk[np.argmin(blk[:, 0]), 0])
        near = blk[np.abs(blk[:, 0] - x0) < 0.4]
        ylo, yhi = float(near[:, 1].min()), float(near[:, 1].max())
        walls = [obs[:, :2]]
        tp = self._tape_pts(rx, ry, yaw)
        if tp.shape[0]:
            walls.append(tp[:, :2])
        wl = np.vstack(walls)
        wl = wl[np.abs(wl[:, 0] - x0) < 0.6]
        left = wl[wl[:, 1] > yhi + 0.05, 1]
        right = wl[wl[:, 1] < ylo - 0.05, 1]
        fl = (float(left.min()) if left.size else 3.0) - yhi
        fr = ylo - (float(right.max()) if right.size else -3.0)
        return fl, fr

    CREEP_V = 0.06

    def _final_creep(self, goal_b, obs, pose=None):
        """Final approach: the rollout planner may pick v = 0 a few decimetres short of the goal. Offer a slow arc
        straight at the goal, checked against the same LiDAR memory (clearance and stop distance). -> (v, w)"""
        b = math.atan2(goal_b[1], goal_b[0])
        if abs(b) > 0.6:
            return 0.0, 0.0                        # facing away: the normal rotation handles it
        v = self.CREEP_V
        for w in (max(-0.5, min(0.5, 1.5 * b)), 0.0):
            x, y, th = self._rollout(v, w)
            clr = self._clearance(x, y, th, obs)
            hit = np.nonzero(clr < self.margin)[0]
            if hit.size and v * self.dt * int(hit[0]) < v * v / (2.0 * self.a_dec) + 0.05:
                continue
            if pose is not None and not self._recovery_ok(x, y, th, pose):
                continue                           # the creep starts exactly when the lane / boundary cut stopped the rollouts
            return v, w
        return 0.0, 0.0

    def _corridor_cmd(self, goal_real_b):
        """Corridor (tunnel) driving from the CURRENT scan (base_link). Two walls: >= 8 returns on each side, |y| < 1.0 m, 0.6 < x < 2.5 m
        ahead; straight-line fits that are parallel (slopes within 0.15) and a gap 0.9-1.8 m wide; the real goal lies ahead along the walls.
        -> (v, w, centre offset, wall angle, width) or None. Steering: w = 1.5 * offset + 1.2 * wall angle (both + = left). Something in
        front of the nose inside the footprint width -> v = 0 (wait, never squeeze)."""
        P = self.scan_pts
        if self.scan_t is None or P.shape[0] < 16 or goal_real_b[0] < 0.3:
            return None
        gb = math.atan2(goal_real_b[1], goal_real_b[0])
        if abs(gb) > 1.2:
            return None                            # goal not ahead (up to ~70 deg: a rover turned at the tunnel mouth must still line up)
        cg, sg = math.cos(gb), math.sin(gb)
        u = P[:, 0] * cg + P[:, 1] * sg            # along the goal bearing (the corridor axis when the goal lies along it)
        q = -P[:, 0] * sg + P[:, 1] * cg           # left of that axis
        sel = (u > 0.6) & (u < 2.5) & (np.abs(q) < 1.0)
        L, R = sel & (q > 0.3), sel & (q < -0.3)   # wall returns lie beside the body: something in front of the nose is not a wall
        if L.sum() < 8 or R.sum() < 8 or np.ptp(u[L]) < 0.6 or np.ptp(u[R]) < 0.6:
            return None                            # each side must be a wall along the travel direction, not a post
        bL, aL = np.polyfit(u[L], q[L], 1)
        bR, aR = np.polyfit(u[R], q[R], 1)
        # S9 run 11: the walls' front end faces (0.15 m thick) lie in the window while the mouth is 0.6-2.5 m ahead and are up to
        # 0.15 m off the wall line, so the fit failed and the normal planner stalled at the mouth for 60 s. One trimmed refit: the
        # wall line must still carry >= 75 % of each side's returns (cones and curves keep failing the residual check below).
        for _ in range(2):
            iL = np.abs(q[L] - (aL + bL * u[L])) < 0.06
            iR = np.abs(q[R] - (aR + bR * u[R])) < 0.06
            if iL.mean() < 0.75 or iR.mean() < 0.75 or iL.sum() < 8 or iR.sum() < 8:
                return None
            Li, Ri = np.flatnonzero(L)[iL], np.flatnonzero(R)[iR]
            L, R = np.zeros_like(L), np.zeros_like(R)
            L[Li], R[Ri] = True, True
            bL, aL = np.polyfit(u[L], q[L], 1)
            bR, aR = np.polyfit(u[R], q[R], 1)
        if np.ptp(u[L]) < 0.6 or np.ptp(u[R]) < 0.6 or abs(bL - bR) > 0.15:
            return None
        if np.abs(q[L] - (aL + bL * u[L])).max() > 0.08 or np.abs(q[R] - (aR + bR * u[R])).max() > 0.08:
            return None                            # not straight walls (cones, a crate, a curve)
        a_rel = math.atan(0.5 * (bL + bR))         # walls relative to the goal bearing
        if abs(a_rel) > 0.6:
            return None                            # the goal is not along the corridor
        ang = gb + a_rel                           # wall direction relative to the rover heading (+ = walls turn left)
        width = (aL - aR) * math.cos(a_rel)
        if not 0.9 <= width <= 1.8:
            return None
        # corridor centre line q = 0.5 (aL + aR) + b u: its signed distance from base_link (origin), + = centre to the left
        off = 0.5 * (aL + aR) * math.cos(a_rel)
        w_cap = 0.50 if width < 1.35 else 0.60
        w = max(-w_cap, min(w_cap, 1.5 * off + 2.0 * ang))
        if getattr(self, 'us_enabled', False) and getattr(self, 'us_latest', None):
            now_us = self.get_clock().now().nanoseconds * 1e-9
            def _us_r(nm):
                val = self.us_latest.get(nm)
                if val is None or (now_us - val[1]) > 0.6 or not math.isfinite(val[0]) or val[0] < self.us_min_range:
                    return 9.0
                return val[0]
            # Rotating left (w > 0) swings FL left and RR right; rotating right (w < 0) swings FR right and RL left.
            d_left_swing = min(_us_r('fl'), _us_r('rr'))
            d_right_swing = min(_us_r('fr'), _us_r('rl'))
            if d_left_swing < 0.19 and d_right_swing >= 0.19:
                w = min(w, -0.15 if d_left_swing < 0.15 else 0.0)
            elif d_right_swing < 0.19 and d_left_swing >= 0.19:
                w = max(w, 0.15 if d_right_swing < 0.15 else 0.0)
        v = min(0.3, self.max_v)
        if self.speed_limit > 0.0:
            v = min(v, self.speed_limit)
        if abs(ang) > 0.5:
            v = 0.0                                # turned well off the walls: line up on the spot first
        elif abs(ang) > 0.35:
            # moderately off the walls: keep creeping while centred (a 0.95 m body turned on the spot in a 1.22 m tunnel sweeps
            # into the walls; S9 run 6 contacts); off the centre line it still waits
            v = 0.08 if abs(off) < 0.15 else 0.0
        front = P[(P[:, 0] > self.HALF_L) & (P[:, 0] < self.HALF_L + 0.6) & (np.abs(P[:, 1]) < self.HALF_W + 0.03)]
        if front.shape[0]:
            # A point of the FITTED WALL seen at a slant (rover pointing into the wall by a few degrees) is not an obstacle ahead: the
            # corrective turn moves the nose away from it. Creep at 0.05 m/s while turning away; anything else in front stops.
            uf = front[:, 0] * cg + front[:, 1] * sg
            qf = -front[:, 0] * sg + front[:, 1] * cg
            wall_ = (np.abs(qf - (aL + bL * uf)) < 0.07) | (np.abs(qf - (aR + bR * uf)) < 0.07)
            side_ = float(np.mean(np.sign(qf)))
            if bool(np.all(wall_)) and w * side_ < 0.0 and abs(off) < 0.2:
                v = min(v, 0.05)
            else:
                v = 0.0
        return v, w, off, ang, width

    def _corridor_hold(self, cor, obs, now):
        """Hysteresis for corridor mode. A cycle in which both walls fit is remembered; one whose fit fails (smeared points, a wall end
        in the view) must not hand the rover to the normal planner, which turned it into the wall while the corridor command turned
        the other way (S9 run 6). The last corridor command is held, slower (v <= 0.1, half the turn), for corridor_hold_s; a point
        right in front of the nose still stops it. Returns the command to use (None = not in corridor mode)."""
        if cor is not None:
            self.cor_last = (cor, now)
            return cor
        if self.cor_last is not None and now - self.cor_last[1] <= float(self.get_parameter('corridor_hold_s').value):
            c0 = self.cor_last[0]
            ahead = bool(obs.shape[0]) and bool(np.any((obs[:, 0] > self.HALF_L) & (obs[:, 0] < self.HALF_L + 0.6) & (np.abs(obs[:, 1]) < self.HALF_W + 0.03)))
            return (0.0 if ahead else min(c0[0], 0.1), 0.5 * c0[1], c0[2], c0[3], c0[4])
        return None

    REAR_BLIND_S = 5.0       # s: no reversing this long after a moving obstacle was within REAR_BLIND_R
    REAR_BLIND_R = 2.5

    def _rear_unsafe(self, pose, now):
        """True while a mover seen near the rover may have moved into the blind zone beside / behind the body (the LiDAR sees
        230 deg forward only, owner 2026-12-23). 2026-12-03, S3 'head-on': the mover passed on the right, parked behind-right, its track expired
        out of view, and a back-out reversed into it (clearance 0.02 m). Side / rear ToF sensors would replace this rule."""
        if pose is not None:
            c_, s_ = math.cos(pose[2]), math.sin(pose[2])

            def behind(px, py, vx, vy):
                # A mover that cannot get behind the rover while it reverses is no rear threat: it is level with the nose or ahead of it
                # (lx > -0.2) and crosses the rover's path (its axis is not along the heading), or it is clear of the nose and seen
                # now. Reversing then only takes the body away from it (S9 Gazebo: the rover stood in a crossing patrol's band and
                # could not back out, because the patrol 'was within 2.5 m').
                dx, dy = px - pose[0], py - pose[1]
                lx = dx * c_ + dy * s_
                sp = math.hypot(vx, vy)
                if lx > -0.2 and sp > 1e-6 and abs((vx * c_ + vy * s_) / sp) < CROSS_COS_MAX:
                    return False
                return True
            near = [math.hypot(t['x'] - pose[0], t['y'] - pose[1]) for t in self.dyn_tracks
                    if t['vok'] and math.hypot(t['vx'], t['vy']) >= 0.10 and behind(t['x'], t['y'], t['vx'], t['vy'])]
            near += [math.hypot(m.x - pose[0], m.y - pose[1]) for m in self.movers if behind(m.x, m.y, m.vx, m.vy)]
            if near and min(near) < self.REAR_BLIND_R:
                self.rear_mover_t = now
        return now - getattr(self, 'rear_mover_t', -1e9) < self.REAR_BLIND_S

    def _recovery_ok(self, x, y, th, pose):
        """A creep / back-out arc (base_link x, y, th) keeps inside the taped path and the boundary, like the rollouts."""
        if not bool(np.all(self._lane_ok(*self._arc_world(x, y, th, pose), pose))):
            return False
        # the tape map too (user 2026-12-03: "map to be used when reverse"): backing out must not cross tape remembered behind the rover
        tape = self._tape_pts(pose[0], pose[1], pose[2])
        if tape.shape[0]:
            g = self._clearance(x, y, th, tape)
            g0 = float(self._clearance(np.zeros(1), np.zeros(1), np.zeros(1), tape)[0])
            if bool(np.any((g < float(self.get_parameter('lane_edge_margin_m').value)) & (g < g0 - 0.01))):
                return False
        if self.boundary is not None and float(self._boundary_gap(x, y, th, pose).min()) < self.boundary_margin:
            return False
        return True

    def _creep_progress(self, dist_goal, now):
        """True while the final creep is active and closes the distance by > 1 cm per second."""
        if self.creep_ref is None or self.creep_t < now - 0.5:
            return False
        dt = now - self.creep_ref[1]
        ok = dt > 0.5 and (self.creep_ref[0] - dist_goal) > 0.01 * dt
        if dt >= 2.0:
            self.creep_ref = (dist_goal, now)      # sliding window: old progress must not excuse a new stall
        return ok

    def _nearest(self, obs):
        if obs.shape[0] == 0:
            return 9.0
        return float(self._clearance(np.zeros(1), np.zeros(1), np.zeros(1), obs).min())

    def _lane_consistent(self):
        """The camera lane estimate is a soft cue. Accept it only when the last few samples agree with each other
        (a detector that flickers between frames reports confidence but carries no information)."""
        if len(self.lane_hist) < 5:
            return False
        a = np.array(self.lane_hist)
        return bool(a[:, 0].std() < 0.08 and a[:, 1].std() < 0.12)

    # ----------------------------------------------------------------- control
    def _note_mode(self, now, mode, reason):
        msg = self.arbiter.note(now, mode, reason)[1]
        if msg:
            self.get_logger().info(msg)

    def _narrow_blocked(self, v, w, obs):
        """True when the footprint swept along the arc (v, w) touches (within narrow_stop_margin) a LiDAR disc closer than the stopping
        distance + 0.15 m. Same swept-footprint test as the rollouts: a wall parallel to the path and clear of the body does not count."""
        if v <= 0.0 or not obs.shape[0]:
            return False
        x_, y_, th_ = self._rollout(v, w)
        clr = self._clearance(x_, y_, th_, obs)
        hit = np.nonzero(clr < float(self.get_parameter('narrow_stop_margin').value))[0]
        return bool(hit.size and v * self.dt * int(hit[0]) < v * v / (2.0 * self.a_dec) + 0.15)

    def _narrow_guard_reset(self):
        self.nguard.reset()
        self.stall_t = None
        self.stall_latch = False
        self.ok_t = None

    def _narrow_guard(self, now, v, w):
        """Narrow / corridor guard. A LiDAR or front-ultrasonic point inside the footprint corridor (+ margin) within narrow_guard_stop_m
        of the nose, or a commanded forward motion (>= 0.1 m/s) that produces no measured speed for narrow_stall_s (a wheel on a curb
        the scan plane cannot see), stops forward motion, backs off narrow_guard_back_m straight (only with the rear ultrasonic clear),
        waits for the measured centre to settle, and retries (narrow_guard_retries, then a held stop). Returns (v, w)."""
        gp = self.get_parameter
        g = self.nguard
        g.stop_m, g.back_m = float(gp('narrow_guard_stop_m').value), float(gp('narrow_guard_back_m').value)
        g.max_retries = int(gp('narrow_guard_retries').value)
        pts = self.scan_pts if self.scan_t is not None and now - self.scan_t < 0.5 else np.zeros((0, 2))
        extra = []
        for nm in ('fl', 'fr'):
            val = self.us_latest.get(nm) if getattr(self, 'us_enabled', False) else None
            if val is not None and now - val[1] < 0.5:
                pt = range_to_base_point(val[0], self.us_poses[nm], self.us_min_range, 0.6) if hasattr(self, 'us_poses') else None
                if pt is not None:
                    extra.append(pt)
        if extra:
            pts = np.vstack([pts, np.array(extra)])
        hit = guard_hit(pts, self.HALF_W, self.HALF_L, float(gp('narrow_guard_margin_m').value), 0.6)
        if v >= 0.1 and self.meas_speed < float(gp('narrow_stall_v').value):
            self.stall_t = now if self.stall_t is None else self.stall_t
            if now - self.stall_t >= float(gp('narrow_stall_s').value):
                self.stall_latch = True
        elif v < 0.0 or self.meas_speed >= float(gp('narrow_stall_v').value):
            self.stall_t = None
        if getattr(self, 'stall_latch', False):
            hit = 0.0
        if self.meas_speed > 0.1 and hit is None:
            self.ok_t = now if getattr(self, 'ok_t', None) is None else self.ok_t
            if now - self.ok_t > 3.0:
                g.reset()                                    # 3 s of real progress: the retry budget starts again
        else:
            self.ok_t = None
        act, bv = g.step(now, hit)
        if act == 'back' and self.stage.state == 'ready':
            # staging owns the retry: back to the staging point, re-measure, re-align (not a 0.25 m back-off on the same line)
            self._stage_retreat(now, f'guard hit={hit}')
            if self.stage.state in ('retreat', 'hold'):
                g.reset()
                self.stall_t, self.stall_latch = None, False
                return 0.0, 0.0
        if act == 'back':
            rear = self.us_latest.get('rear') if getattr(self, 'us_enabled', False) else None
            if rear is not None and now - rear[1] < 0.6 and math.isfinite(rear[0]) and rear[0] < g.back_m + 0.2:
                act = 'stop'                                 # something sits behind: never back into it
        if act in ('back', 'retry'):
            self.stall_t, self.stall_latch = None, False if act == 'retry' else getattr(self, 'stall_latch', False)
        if act != 'go' and now - self.guard_msg_t > 1.0:
            self.guard_msg_t = now
            self.get_logger().info(f'narrow guard: {act} (hit={hit}, stalled={getattr(self, "stall_latch", False)}, retry {g.retries}/{g.max_retries}'
                                   f'{", exhausted" if g.exhausted else ""})')
        if act == 'back':
            return bv, 0.0
        if act in ('stop', 'retry'):
            return 0.0, 0.0
        return v, w

    def _rear_ok(self, now, dist=0.4):
        rear = self.us_latest.get('rear') if getattr(self, 'us_enabled', False) else None
        return not (rear is not None and now - rear[1] < 0.6 and math.isfinite(rear[0]) and rear[0] < dist)

    def _no_pivot(self, v, w):
        """pivot_enabled False: a turn on the spot (v ~ 0, w != 0) becomes a stop; forward / reverse arcs pass."""
        if not self.get_parameter('pivot_enabled').value and abs(v) < 0.02 and abs(w) > 1e-6:
            return v, 0.0
        return v, w

    def _publish_direct(self, v, w):
        v, w = self._no_pivot(v, w)
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(max(-self.max_w, min(self.max_w, w)))
        self.prev_v, self.prev_w = float(v), cmd.angular.z
        self.prev_v_t = self.get_clock().now().nanoseconds * 1e-9
        self.last_cmd = (cmd.linear.x, cmd.angular.z)
        self.cmd_pub.publish(cmd)

    def _stage_retreat(self, now, why):
        """Guard hit / bad state while crossing: back to the staging point (bounded). False when the retries are used up (hold)."""
        st = self.stage
        if st.geo is None:
            return False
        rx_, ry_ = self.current_pose.pose.position.x, self.current_pose.pose.position.y
        along, _ = st.coords(rx_, ry_)
        if along > float(self.get_parameter('narrow_stage_retreat_max_m').value):
            return False
        st.max_retries = int(self.get_parameter('narrow_stage_retries').value)
        ok = st.retreat(now, why)
        self.get_logger().info(st.last_msg)
        return ok

    def _stage_step(self, rx, ry, yaw, gx, gy, now):
        """Staging before a narrow zone. None = not active (the usual planner); Out with own=True = drive to out.goal or publish (v, w)."""
        gp = self.get_parameter
        self.stage_near = False
        if not self.narrow or not gp('narrow_stage_enabled').value or self.paused:
            return None
        st = self.stage
        ent = float(gp('narrow_entry_m').value)
        trig = float(gp('narrow_stage_trigger_m').value)
        dz = [rect_distance(rx, ry, z) for z in self.narrow]
        dmin = min(dz)
        in_zone = dmin <= 0.2
        a = self.prev_target if self.prev_target is not None else (rx, ry)
        near_goal = any(rect_distance(gx, gy, z) <= ent or segment_hits_rect(a[0], a[1], gx, gy, z, 0.3) for z in self.narrow)
        self.stage_near = near_goal and dmin <= trig
        if st.state == 'idle':
            if in_zone or self.narrow_on or not self.stage_near:
                return None
            zi = int(np.argmin(dz))
            if self.stage_latch == self.narrow[zi]:
                return None
            self.stage_latch = self.narrow[zi]
            st.dist_before = float(gp('narrow_stage_dist_m').value)
            st.begin(self.narrow[zi], rx, ry, now)
            self.get_logger().info(f'narrow staging: begins, zone {self.narrow[zi]}, staging point ({st.geo[4]:.2f},{st.geo[5]:.2f}), '
                                   f'axis yaw {math.degrees(st.axis_yaw()):+.0f} deg, rover ({rx:.2f},{ry:.2f}) yaw {math.degrees(yaw):+.0f} deg')
        if st.state == 'ready':
            if dmin > trig + 1.0:
                st.reset()
                self.stage_latch = None
                return None
            if in_zone:
                cross, herr = self.nar_last
                along, _ = st.coords(rx, ry)
                bad_y, bad_c = math.radians(float(gp('narrow_stage_bad_yaw_deg').value)), float(gp('narrow_stage_bad_cross_m').value)
                if abs(herr) > bad_y or abs(cross) > bad_c:
                    self._stage_retreat(now, f'bad state in the zone: yaw error {math.degrees(herr):+.0f} deg, offset {cross:+.2f} m')
                    if st.state in ('retreat', 'hold'):
                        return st.update(now, rx, ry, yaw, None, in_zone, self._rear_ok(now))
            return None
        # active states
        st.tol_m = float(gp('narrow_stage_tol_m').value)
        st.measure_s, st.measure_timeout_s = float(gp('narrow_stage_measure_s').value), float(gp('narrow_stage_measure_timeout_s').value)
        st.max_tries, st.max_retries = int(gp('narrow_stage_max_tries').value), int(gp('narrow_stage_retries').value)
        st.hold_s = float(gp('narrow_stage_hold_s').value)
        st.goto_tol_m = max(0.15, self.goal_tol + 0.03)      # must be looser than goal_tol: the normal planner stops (zero cmd) inside goal_tol
        moff = None
        if st.state == 'measure':
            pts = self.scan_pts if self.scan_t is not None and now - self.scan_t < 0.5 else np.zeros((0, 2))
            m = measure_offset(pts, st.axis_yaw() - yaw, float(gp('narrow_half_gap_m').value), float(gp('narrow_gap_tol_m').value),
                               u_max=float(gp('narrow_stage_meas_ahead_m').value), q_inner=0.1, q_outer=1.6,
                               min_pts=int(gp('narrow_meas_min_pts').value))
            moff = None if m is None else m[0]
        before = st.state
        out = st.update(now, rx, ry, yaw, moff, in_zone, self._rear_ok(now))
        if st.state != before:
            self.get_logger().info(st.last_msg + f' at ({rx:.2f},{ry:.2f}) yaw {math.degrees(yaw):+.0f} deg'
                                   + ('' if st.shift is None else f' centre {st.shift:+.2f} m from the axis'))
        if out.own and out.goal is None and out.v == 0.0 and out.w != 0.0:
            obs_ = self._update_memory(rx, ry, yaw, now)
            x_, y_, th_ = self._rollout(0.0, out.w)
            if obs_.shape[0] and self._clearance(x_, y_, th_, obs_).min() < self.margin * 0.5:
                out = Out(0.0, 0.0)                 # the swing is blocked: wait (the turn times out and goes on)
        if out.own and out.goal is None:
            self._note_mode(now, 'NARROW', f'staging {st.state}')
        return out

    def _narrow_step(self, rx, ry, yaw, gx, gy, obs, now=0.0, corridor=False):   # corridor=True (tests only): corridor ownership suppresses it
        """Narrow-surface mode. Returns (v, w, released) while the rover is in / about to enter a `narrow_zones` rectangle and the line
        previous goal -> goal runs through it, else None (also while corridor mode has both walls: it wins). Stops (0, 0) when the swept
        footprint meets a LiDAR point ahead; a stop that lasts narrow_stop_release_s on a straight line sets released = True and the
        caller uses the normal planner for that cycle (forward only)."""
        on, info = False, None
        if self.narrow and not corridor:
            ent = float(self.get_parameter('narrow_entry_m').value)
            a = self.prev_target if self.prev_target is not None else (rx, ry)
            if self.narrow_on and self.narrow_line is not None:
                a = self.narrow_line[0]                    # keep the line of the whole crossing even when the goal changes mid-zone
            for z in self.narrow:
                d = rect_distance(rx, ry, z)
                if d <= 0.2 or (d <= ent and (segment_hits_rect(a[0], a[1], gx, gy, z, 0.3))):
                    on = True
                    break
        if not on:
            if self.narrow_on:
                self.narrow_on, self.narrow_line, self.narrow_stop_t = False, None, None
                self.nshift.reset()
                self.get_logger().info(f'narrow surface mode ended at ({rx:.2f},{ry:.2f}), yaw {math.degrees(yaw):+.0f} deg')
            return None
        if not self.narrow_on:
            self.narrow_on = True
            self.get_logger().info(f'narrow surface mode started at ({rx:.2f},{ry:.2f}), yaw {math.degrees(yaw):+.0f} deg: '
                                   f'line ({a[0]:.2f},{a[1]:.2f}) -> ({gx:.2f},{gy:.2f})')
        if self.narrow_line is None or math.hypot(gx - self.narrow_line[1][0], gy - self.narrow_line[1][1]) > 0.2:
            # a new goal inside the zone continues from the old goal when that lies on the way, else from the old line start
            self.narrow_line = (a if self.narrow_line is None else self.narrow_line[1], (gx, gy))
        a, b = self.narrow_line
        v_cap = float(self.get_parameter('narrow_v').value)
        if self.speed_limit > 0.0:
            v_cap = min(v_cap, self.speed_limit)
        gp = self.get_parameter
        look = float(gp('narrow_lookahead_m').value)
        shift, mstate, moff = 0.0, 'off', None
        if gp('narrow_centre_enabled').value:
            # measured centring: the opening centre from the LiDAR returns on both sides, then the map line is shifted onto it
            self.nshift.alpha, self.nshift.hold_s = float(gp('narrow_shift_alpha').value), float(gp('narrow_shift_hold_s').value)
            self.nshift.max_shift = float(gp('narrow_max_shift_m').value)
            _, _, cross0, _ = narrow_line_cmd(rx, ry, yaw, a[0], a[1], b[0], b[1], look, v_cap, 0.6)
            ldir = math.atan2(b[1] - a[1], b[0] - a[0]) - yaw
            moff = measure_offset(self.scan_pts if self.scan_t is not None and now - self.scan_t < 0.5 else np.zeros((0, 2)), ldir,
                                  float(gp('narrow_half_gap_m').value), float(gp('narrow_gap_tol_m').value),
                                  u_max=float(gp('narrow_meas_ahead_m').value), min_pts=int(gp('narrow_meas_min_pts').value))
            shift, mstate = self.nshift.update(now, None if moff is None else shift_from_measure(cross0, moff[0]))
            a, b = shift_line(a, b, shift)
            self.sensor_use.narrow(mstate)
            stg_ = getattr(self, 'stage', None)
            if mstate == 'map' and stg_ is not None and stg_.shift is not None and stg_.state == 'ready' and stg_.measured_ok:
                sh_ = max(-self.nshift.max_shift, min(self.nshift.max_shift, stg_.shift))
                ldir_ = math.atan2(b[1] - a[1], b[0] - a[0])
                if abs(math.atan2(math.sin(ldir_ - stg_.axis_yaw()), math.cos(ldir_ - stg_.axis_yaw()))) < 0.35:
                    shift, mstate = sh_, 'staged'
                    a, b = shift_line(a, b, shift)       # the measured staging centre, until a better measurement comes
        v, w, cross, herr = narrow_line_cmd(rx, ry, yaw, a[0], a[1], b[0], b[1], look, v_cap, 0.6)
        if mstate in ('measured', 'held') and abs(cross) > float(gp('narrow_enter_tol_m').value) and min(rect_distance(rx, ry, z_) for z_ in self.narrow) > 0.2:
            v = min(v, float(gp('narrow_enter_v').value))               # still before the zone and off the measured centre: creep while the turn lines up
        self.nar_last = (cross, herr)
        v = min(v, max(0.08, 0.9 * math.hypot(gx - rx, gy - ry)))        # slow down for the goal
        released = False
        if self._narrow_blocked(v, w, obs):
            v, w = 0.0, 0.0                                              # LiDAR stop rule: never drive into something ahead
            if self.narrow_stop_t is None:
                self.narrow_stop_t = now
            elif now - self.narrow_stop_t > float(self.get_parameter('narrow_stop_release_s').value) and abs(cross) < 0.3 and abs(herr) < 0.2:
                released = True
                self.get_logger().info(f'narrow: stopped {now - self.narrow_stop_t:.1f} s on the line: normal planner (forward only) this cycle',
                                       throttle_duration_sec=2.0)
        else:
            self.narrow_stop_t = None
        self.get_logger().info(f'narrow: cross={cross:+.2f} m yaw_err={math.degrees(herr):+.1f} deg -> v={v:.2f} w={w:+.2f} '
                               f'centre={mstate} shift={shift:+.2f} m' + ('' if moff is None else f' measured_offset={moff[0]:+.2f} m n={moff[1]}/{moff[2]} width={moff[3]:.2f}'),
                               throttle_duration_sec=1.0)
        return v, w, released

    def _log_sensor_use(self):
        self.get_logger().info(self.sensor_use.summary())

    def estop_cb(self, msg):
        new = bool(msg.data)
        if new != self.estop:
            self.get_logger().warn('E-STOP latched: planner holds, /cmd_vel = 0' if new else 'E-stop cleared: planner resumes')
        self.estop = new

    def plan_step(self):
        if self.estop:
            # hold: zero command, no planning, no stall bookkeeping (the rover is not allowed to move, so no progress is not a stall)
            self.cmd_pub.publish(Twist())
            self.prev_w = self.prev_v = 0.0
            self.last_cmd = (0.0, 0.0)
            self.progress_ref = None
            return
        if self.paused:
            return
        if self.current_pose is None or self.target_waypoint is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        rx = self.current_pose.pose.position.x
        ry = self.current_pose.pose.position.y
        q = self.current_pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        # pose jump (test teleport): world-frame state belongs to the old place. The pose is stored on every tick that reads it.
        if self.prev_pose_t is not None and math.hypot(rx - self.prev_pose_t[0], ry - self.prev_pose_t[1]) > self.pose_jump_m:
            self.mem = {}
            self.us_mem.clear()
            self.us_pending.clear()
            self.tape = {}
            self.dyn_tracks = []
            self.movers = []
            self.dyn_pending = None
            self.cl_hist = []
            self.escape_goal = None
            self.detour = None
            self.side_commit = None
            self.rev_commit = None
            self.side_lock.clear()
            self.backout_until = 0.0
            self.progress_ref = None
            self.yield_state = 'GO'
            self.yield_seen_t = 0.0
            self.evade_ghost = None
            self.evade_last_t = -1e9
            self.unmeasured_ok_after = 0.0
            self.meas_speed = 0.0
            self.scan_pts = np.zeros((0, 2))
            self.scan_new = False
            self.pose_hist = []
            self.lane_line = None
            self.lane_line_hist = []
            self.lane_hist = []
            self.lane_int = 0.0
            self.lane_shift = 0.0
            self.gap_shift = 0.0
            self.lane_cost_cue = None
            self.lane_t = -1e9
            self.odo_last = None
            self.pitch_hist = []
            self.tilted = False
            self.tilt_gate.reset()
            self.gate_r = math.inf
            self.yaw_gain = 1.0
            self.last_yaw = None
            self.cor_last = None
            self.stage.reset()
            self.stage_latch = None
            self.get_logger().info(f'Pose jump > {self.pose_jump_m:.2f} m: planner memory and tracks cleared.')
        elif (self.prev_pose_t is not None and now - self.prev_pose_t[2] < 0.5
              and math.hypot(rx - self.prev_pose_t[0], ry - self.prev_pose_t[1]) > max(self.POSE_STEP_M, 1.5 * self.max_v * (now - self.prev_pose_t[2]))):
            dx_, dy_ = rx - self.prev_pose_t[0], ry - self.prev_pose_t[1]
            self._shift_world(dx_, dy_)
            self.get_logger().info(f'Pose step ({dx_:+.2f}, {dy_:+.2f}) m (position fix): world-frame memory and tracks moved with it.')
        elif self.prev_pose_t is not None and 0.02 < now - self.prev_pose_t[2] < 0.5:
            inst = math.hypot(rx - self.prev_pose_t[0], ry - self.prev_pose_t[1]) / (now - self.prev_pose_t[2])
            self.meas_speed += 0.4 * (inst - self.meas_speed)
        self.prev_pose_t = (rx, ry, now)

        gx = self.target_waypoint.pose.position.x
        gy = self.target_waypoint.pose.position.y
        stg = self._stage_step(rx, ry, yaw, gx, gy, now)
        if stg is not None and stg.own:
            if stg.goal is None:
                self._publish_direct(stg.v, stg.w)
                return
            gx, gy = stg.goal                     # drive to the staging point with the normal planner
        dist_goal = math.hypot(gx - rx, gy - ry)
        hd_active = self.heading is not None and math.hypot(gx - self.heading[0], gy - self.heading[1]) < 0.3
        if self.stage.state != 'idle' or getattr(self, 'stage_near', False):
            hd_active = False                     # never a turn on the spot near / inside a narrow zone: the staging turns on flat ground
        self.goal_has_heading = hd_active
        if hd_active and dist_goal < self.goal_tol:
            self.arrived = (gx, gy)
        elif hd_active and dist_goal < 0.30 and self.meas_speed < 0.03 and abs(self.last_cmd[0]) < 0.08:
            # the final creep stalled short of goal_tol (real rover 2026-12-17: stopped 0.17 m short of the L-course corner, end wall
            # 0.17 m ahead, so the turn on the spot never ran and leg 2 started facing the wall). 0.30 m = the state machine's
            # heading-waypoint tolerance: after 1.5 s without progress the waypoint counts as reached and the turn starts here.
            if self.hd_stall_t is None:
                self.hd_stall_t = now
            elif now - self.hd_stall_t > 1.5 and self.arrived != (gx, gy):
                self.arrived = (gx, gy)
                self.get_logger().info(f'heading goal: creep stalled {dist_goal:.2f} m short: turning on the spot here.')
        else:
            self.hd_stall_t = None
        arrived = (hd_active and self.arrived is not None and math.hypot(gx - self.arrived[0], gy - self.arrived[1]) < 0.2
                   and dist_goal < max(self.goal_tol, 0.30) + (0.55 if self.hd_back_from is not None
                                                               and math.hypot(gx - self.hd_back_from[2], gy - self.hd_back_from[3]) < 0.2 else 0.0))
        if hd_active and (dist_goal < self.goal_tol or arrived):
            err = math.atan2(math.sin(self.heading[2] - yaw), math.cos(self.heading[2] - yaw))
            if abs(err) > math.radians(6.0) and self.get_parameter('pivot_enabled').value:   # close to the waypoint: turn on the spot to the requested heading
                w = math.copysign(max(self.heading_min_w, min(0.8, 1.5 * abs(err))), err)
                x, y, th = self._rollout(0.0, w)
                upto = np.abs(th) <= abs(err) + 0.1               # only the turn still needed: the 3 s rollout at 0.4-0.8 rad/s sweeps 70-140 deg
                upto[0] = True                                    # and blocked the last degrees next to a wall (closed-loop corner check 2026-12-17)
                x, y, th = x[upto], y[upto], th[upto]
                if (self._clearance(x, y, th, self._update_memory(rx, ry, yaw, now)).min() >= self.margin * 0.5
                        and bool(np.all(self._lane_ok(*self._arc_world(x, y, th, (rx, ry, yaw)), (rx, ry, yaw))))):   # a turning body swings wider
                    cmd = Twist()
                    self._note_mode(now, 'HEADING', f'turn on the spot, heading error {math.degrees(err):+.0f} deg')
                    cmd.angular.z = float(max(-self.max_w, min(self.max_w, w / self.yaw_gain)))
                    self.cmd_pub.publish(cmd)
                    self.prev_w = 0.0
                    self.prev_v = 0.0
                    self.last_cmd = (0.0, cmd.angular.z)
                    return
                # blocked (a 0.98 x 0.71 m body sweeps a 0.61 m radius: L-course corner 2026-12-17 had the end wall 0.66 m ahead):
                # back up straight at the reverse speed until the turn is free, at most 0.5 m from where the turn was wanted
                if self.hd_back_from is None or math.hypot(gx - self.hd_back_from[2], gy - self.hd_back_from[3]) > 0.2:
                    self.hd_back_from = (rx, ry, gx, gy)
                xb, yb, thb = self._rollout(self.rev_v, 0.0)
                keep = np.abs(xb) <= 0.5
                backed = math.hypot(rx - self.hd_back_from[0], ry - self.hd_back_from[1])
                if (backed < 0.5 and self._clearance(xb[keep], yb[keep], thb[keep], self._update_memory(rx, ry, yaw, now)).min() >= self.margin
                        and not self._rear_unsafe((rx, ry, yaw), now) and self._recovery_ok(xb[keep], yb[keep], thb[keep], (rx, ry, yaw))):
                    # same rear checks as the other reverse moves (the 230 deg LiDAR has no rear view; code audit 2026-12-18)
                    cmd = Twist()
                    cmd.linear.x = float(self.rev_v)
                    self._note_mode(now, 'HEADING', f'turn on the spot blocked: backing up for room ({backed:.2f} m so far)')
                    self.cmd_pub.publish(cmd)
                    self.prev_w = 0.0
                    self.prev_v = cmd.linear.x
                    self.last_cmd = (cmd.linear.x, 0.0)
                    return
                self.get_logger().warn(f'heading goal: turn on the spot blocked (body would come within {0.5 * self.margin:.3f} m of an obstacle '
                                       f'or the lane edge) and no room to back up ({backed:.2f} m backed), heading error {math.degrees(err):+.0f} deg',
                                       throttle_duration_sec=2.0)
        if dist_goal < self.goal_tol:
            self.cmd_pub.publish(Twist())
            self.prev_w = 0.0
            self.prev_v = 0.0
            self.last_cmd = (0.0, 0.0)
            return

        if not scan_alive(now, self.scan_t, self.scan_gated_t, self.get_parameter('scan_timeout_s').value):     # a tilt-gated scan still proves the LiDAR is alive
            # no LiDAR: the memory cannot show anything new in front of the rover (audit B1, 2026-12-03)
            self.get_logger().warn('No /scan for %.1f s: holding still.' % (now - max([t for t in (self.scan_t, self.scan_gated_t) if t is not None], default=now + 1.0)),
                                   throttle_duration_sec=2.0)
            self._note_mode(now, 'SAFETY_STOP', 'no /scan')
            self.cmd_pub.publish(Twist())
            self.prev_w = self.prev_v = 0.0
            self.last_cmd = (0.0, 0.0)
            return
        obs = self._update_memory(rx, ry, yaw, now)
        self._update_dyn(rx, ry, yaw, now)
        self._closing_probe(rx, ry, yaw, now)

        if self.last_yaw is not None and 0.05 < now - self.last_yaw[1] < 0.3:
            w_meas = math.atan2(math.sin(yaw - self.last_yaw[0]), math.cos(yaw - self.last_yaw[0])) / (now - self.last_yaw[1])
            if abs(self.last_cmd[1]) > 0.15 and self.last_cmd[0] > 0.05:
                ratio = max(0.3, min(1.5, w_meas / self.last_cmd[1]))
                self.yaw_gain += 0.05 * (ratio - self.yaw_gain)
        self.last_yaw = (yaw, now)

        mover_near = (self.cw.active or any(math.hypot(m.x - rx, m.y - ry) < 3.0 for m in self.movers)
                      or any(math.hypot(t['x'] - rx, t['y'] - ry) < 3.0 for t in self.dyn_tracks if not t.get('stat')))
        if self.yield_state != 'GO' or mover_near:
            # waiting for a mover (measured or not yet measured) is not a stall: no escape waypoint while one is within 3 m
            # (S9 e00 2026-12-03: four escapes in 35 s while the U-turn mover crossed threw the rover around)
            self.progress_ref = (dist_goal, now, gx, gy)
            if mover_near and self.escape_goal is not None:
                self.escape_goal = None
        in_cor_ = self.cor_last is not None and now - self.cor_last[1] < 3.0      # corridor owned the last 3 s: no recovery state may start (arbiter table)
        # stall detector -> escape waypoint (local minima, report 4.4)
        # Progress is measured against the goal that was current when the reference was taken: a goal that keeps
        # moving (a carrot fed every tick in small steps) is a new goal, not a stall, even though no single step
        # exceeds the 0.20 m jump that wp_cb checks for.
        # futile early detours (fault C): two lean-past starts within 20 s with no 0.3 m of goal progress between them. The detour then no
        # longer resets the stall timer and no new early detour starts, so the 6 s escape / back-out can run.
        self.early_detours = [q for q in self.early_detours if now - q[0] < 20.0]
        futile_ = len(self.early_detours) >= 2 and dist_goal > self.early_detours[0][1] - 0.3
        if (self.progress_ref is None or dist_goal < self.progress_ref[0] - 0.15
                or math.hypot(gx - self.progress_ref[2], gy - self.progress_ref[3]) > 0.20):
            self.progress_ref = (dist_goal, now, gx, gy)
        elif self.rev_commit is not None:
            self.progress_ref = (dist_goal, now, gx, gy)      # the straight reverse is the stall response
        elif self.backout_plan is not None:
            self.progress_ref = (dist_goal, now, gx, gy)      # a computed back-off is the stall response: no escape / detour from the 6 s timer while it runs
        elif self.detour is not None and not futile_:
            self.progress_ref = (dist_goal, now, gx, gy)      # a detour is the stall response: it ends by itself (goal line clear or timeout)
        elif (in_cor_ or self.narrow_on) and now - self.progress_ref[1] > 6.0:
            self.progress_ref = (dist_goal, now, gx, gy)      # no escape / detour from the stall timer inside a corridor or narrow zone
        elif now - self.progress_ref[1] > 6.0 and dist_goal < float(self.get_parameter('no_escape_near_goal_m').value):
            self.progress_ref = (dist_goal, now, gx, gy)      # close to the goal: no escape leg (it drove the rover away from the corner / finish, 2026-12-18)
        elif now - self.progress_ref[1] > 6.0 and self._creep_progress(dist_goal, now):
            self.progress_ref = (dist_goal, now, gx, gy)      # final creep is closing the last centimetres: not a stall
        elif (now - self.progress_ref[1] > 6.0 and dist_goal > 0.8 and not self._boxed_in(obs) and not futile_
              and not self._corridor_clear(self._to_base(gx, gy, rx, ry, yaw), obs)
              and self._detour_side(self._to_base(gx, gy, rx, ry, yaw), obs, (rx, ry, yaw)) is not None):
            gb0 = self._to_base(gx, gy, rx, ry, yaw)
            side = self._detour_side(gb0, obs, (rx, ry, yaw))
            self.detour = (side, now + self.DETOUR_HOLD_S)
            self.progress_ref = (dist_goal, now, gx, gy)
            self.get_logger().info(f'No progress for 6 s with the goal line blocked: detour to the {"left" if side > 0 else "right"}.')
        elif now - self.progress_ref[1] > 6.0:
            if futile_:
                self.detour = None
                self.early_detours = []
            # try the freer side first (fewer remembered obstacles within 2 m on that side), not a coin flip:
            # a random side made runs unrepeatable and sometimes turned the rover into the blockage
            near = obs[(np.abs(obs[:, 0]) < 2.0) & (np.abs(obs[:, 1]) < 2.0)] if obs.shape[0] else obs
            n_left = int(np.sum(near[:, 1] > 0.0)) if near.shape[0] else 0
            sign = -1.0 if n_left > near.shape[0] - n_left else 1.0
            if self.side_pref != 0.0:
                sign = self.side_pref                # owner 2026-12-19: the preferred side first; the loop alternates when its leg is blocked
            base = math.atan2(gy - ry, gx - rx)
            ang = base
            for k in range(6):                      # alternate sides; accept the first candidate whose straight path is clear
                # deterministic 'random' angle from the planner's own state (pose, clock, try number): reproducible runs
                u_ = (math.sin(12.9898 * rx + 78.233 * ry + 37.719 * now + 4.1414 * k) * 43758.5453) % 1.0
                ang = base + sign * math.radians(60.0 + 40.0 * u_)
                rel = ang - yaw
                st = np.arange(1, 16) * 0.1
                clr = self._clearance(st * math.cos(rel), st * math.sin(rel), np.full(st.shape, rel), obs)
                if float(clr.min()) >= self.margin and self._escape_in_bounds(rx, ry, ang, yaw):
                    break
                sign = -sign
            else:
                ang = None                          # no clear leg inside the boundary and the path (corridor, tunnel): back out only
            if ang is not None:
                self.escape_goal = (rx + 1.5 * math.cos(ang), ry + 1.5 * math.sin(ang), now + 3.5)
            self.backout_until = now + 3.0
            if ang is None:
                self._start_backoff(now, 3.0, (self._to_base(gx, gy, rx, ry, yaw), obs, (rx, ry, yaw)))
            self.progress_ref = (dist_goal, now, gx, gy)
            self.get_logger().info(f'No progress for 6 s: escape waypoint at {math.degrees(ang):.0f} deg.' if ang is not None
                                   else 'No progress for 6 s: no clear escape leg inside the boundary and the path, backing out.')
        # grid side lock: the half-plane preference is relative to the rover heading, so turning toward one side made the other
        # look blocked and the side flipped every cycle ("dancing" in front of a box, field PoC 2026-12-19). A chosen side is kept
        # for grid_side_hold_s (refreshed while the grid path runs) for the same goal.
        # GRID PATH (2026-12-18): when the straight footprint corridor to the goal is blocked, search the free space of the
        # LiDAR memory (A*, body width + margin) and steer to a point on the route found. Replaces the side guesses (lean,
        # re-pick, escape) while a route exists; with no route the old recoveries run as before. Switch: grid_path_enabled.
        self.grid_wp = None
        if (self.get_parameter('grid_path_enabled').value and self.escape_goal is None and dist_goal > 0.8
                and obs.shape[0] and not self._corridor_clear(self._to_base(gx, gy, rx, ry, yaw), obs)):
            gp_res_ = grid_path.plan(obs, self._to_base(gx, gy, rx, ry, yaw), self.HALF_W, self.margin,
                                     res=float(self.get_parameter('grid_path_res_m').value),
                                     lookahead=float(self.get_parameter('grid_path_lookahead_m').value),
                                     prefer=self._grid_pref(now, gx, gy))
            if gp_res_ is not None:
                self.grid_wp = gp_res_[0]
                side_ = 'left' if gp_res_[2].startswith('left') else 'right' if gp_res_[2].startswith('right') else None
                if side_ is not None:          # field 2026-12-19: keep the side once chosen (it flipped left/right every 2 s at a box)
                    self.grid_side_lock = (side_, now + float(self.get_parameter('grid_side_hold_s').value), gx, gy)
                if self.detour is not None:
                    self.detour = None
                    self.get_logger().info('Grid path found: detour lean cancelled.')
                if gp_res_[2] != 'none':
                    self.get_logger().info(f'grid path: {gp_res_[2]}', throttle_duration_sec=2.0)
                self.get_logger().info(f'grid path: waypoint ({self.grid_wp[0]:.2f}, {self.grid_wp[1]:.2f}) route {gp_res_[1]:.1f} m',
                                       throttle_duration_sec=2.0)
        # EARLY detour (research 2026-12-03 + user): do not wait 6 s for the stall detector.
        #  overtake: a measured mover ahead in our corridor, going our way, >= 0.1 m/s slower than we can drive -> pass it now
        #  parked lean: a static obstacle within 2 m ahead blocks the straight corridor and no mover is near -> lean now
        if (self.get_parameter('early_detour').value and self.grid_wp is None and self.detour is None and self.escape_goal is None and dist_goal > 0.8 and not in_cor_ and not self.narrow_on
                and not futile_ and now >= self.early_block_until):
            gb0 = self._to_base(gx, gy, rx, ry, yaw)
            why = None
            for tr in self.dyn_tracks:
                if not tr['vok'] or tr.get('stat'):
                    continue
                bx, by, vbx, vby = self._track_base(tr, rx, ry, yaw)
                if (self.HALF_L < bx < self.HALF_L + 3.0 and abs(by) < self.HALF_W + tr['r'] + 0.3
                        and 0.05 < vbx < self.max_v - 0.1 and abs(vby) < 0.2):
                    why = f'overtake a slow mover ahead ({vbx:.2f} m/s)'
                    break
            if (why is None and not mover_near and obs.shape[0]
                    and bool(np.any((obs[:, 0] > self.HALF_L) & (obs[:, 0] < self.HALF_L + 2.0) & (np.abs(obs[:, 1]) < self.HALF_W + 0.1)))
                    and not self._corridor_clear(gb0, obs)):
                why = 'static obstacle ahead: lean past it'
            if why is not None:
                # side AWAY from what blocks (mean lateral offset of the blocking points / the mover), gentle lean (0.4 x DETOUR_LEAN
                # = 0.52 rad). _detour_side tests a 74 deg leg for 0.6 m inside the lane: in a 1.76 m lane it never finds one.
                blk = obs[(obs[:, 0] > 0.0) & (obs[:, 0] < self.HALF_L + 3.0) & (np.abs(obs[:, 1]) < self.HALF_W + 0.6)] if obs.shape[0] else obs
                my = float(np.mean(blk[:, 1])) if blk.shape[0] else 0.0
                side = (-0.4 if my > 0.0 else 0.4)
                fs = self._free_sides(blk, obs, rx, ry, yaw)
                if fs is not None and abs(fs[0] - fs[1]) > 0.1:
                    side = 0.4 if fs[0] > fs[1] else -0.4      # the side with the wider gap (tape and other obstacles counted)
                if self.side_pref != 0.0 and (fs is None or abs(fs[0] - fs[1]) <= 0.1):
                    side = 0.4 * self.side_pref                # no gap data or equal gaps: the owner's preferred side (2026-12-19)
                elif self._pref_from_gaps(fs) is not None:
                    side = 0.4 * self._pref_from_gaps(fs)      # both sides passable -> the preferred side
                if why.startswith('static'):
                    sd_ = self._side_decision(blk, obs, rx, ry, yaw, now)      # ordered: inside the lane first, then outside
                    if sd_ is not None:
                        side = sd_
                if self.side_lock.active(now):
                    side = 0.4 * self.side_lock.get(now)      # the side chosen at the reverse stays (no left / right flip-flop)
                elif why.startswith('static'):
                    # lock the first side picked for a static obstacle: the detour re-pick flipped it onto the blocked side and pinned the
                    # rover 7 cm from the wall with a wide gap on the other side (real rover L course, 2026-12-18)
                    self.side_lock.set(1.0 if side > 0 else -1.0, now, float(self.get_parameter('side_hold_s').value))
                if True:
                    self.detour = (side, now + self.DETOUR_HOLD_S)
                    self.progress_ref = (dist_goal, now, gx, gy)
                    self.early_start_t = now
                    if not self.early_detours or now - self.early_detours[-1][0] > 3.0:      # one entry per distinct start
                        self.early_detours.append((now, dist_goal))
                    self.get_logger().info(f'{why}: detour to the {"left" if side > 0 else "right"} now.')
        in_traversable_zone = any(z[0] <= rx <= z[2] and z[1] <= ry <= z[3] for z in self.zones)
        if in_traversable_zone or self.tilted:
            self.lane_line = None
            self.lane_line_hist = []
            self.lane_shift = 0.0
            self.gap_shift = 0.0
            self.lane_int = 0.0
        tx, ty = gx, gy
        L_ = float(self.get_parameter('lane_carrot_m').value)
        if L_ > 0.0 and self.lane_line is not None and dist_goal > 1.5 and not in_traversable_zone and not self.tilted:
            px_, py_, a_, k_ = self.lane_line[:4]
            gb_ = math.atan2(gy - ry, gx - rx)
            dev_ = math.atan2(math.sin(gb_ - a_), math.cos(gb_ - a_))
            # goal ahead along the lane; or a goal up to 3 rad off while the lane curves TOWARDS it (U-turn: the exit lies behind the
            # nose, the lane centre is the way there; without the carrot the goal-behind score made the rover crawl at 0.1 m/s)
            # widened cases only for a goal MORE than 100 deg off the lane direction: a goal 55 deg off at the apex (dist 2.1 m) must keep
            # steering at the goal, a straight carrot ran on past the apex and over the tape (S9 run 7)
            # the two widened cases need a lane line SEEN in the last 0.5 s: a held line (camera lost in a tight bend) is the straight
            # before the bend, and its carrot drove the rover 2.5 m straight off a R 1.5 U-turn apex (S1c uturns 2026-12-05)
            fresh_ = now - self.lane_line[4] < 0.5
            if ((dist_goal > L_ + 1.0 and abs(dev_) < 1.75)
                    or (fresh_ and dist_goal > 1.5 and 1.75 <= abs(dev_) < 2.4 and abs(k_) < 0.15)
                    or (fresh_ and abs(k_) > 0.15 and dev_ * k_ > 0.0 and abs(dev_) < 3.0)):
                sc_ = (rx - px_) * math.cos(a_) + (ry - py_) * math.sin(a_) + L_
                if abs(k_) < 1e-3:
                    tx, ty = px_ + sc_ * math.cos(a_), py_ + sc_ * math.sin(a_)
                else:
                    tx = px_ + (math.sin(a_ + k_ * sc_) - math.sin(a_)) / k_
                    ty = py_ - (math.cos(a_ + k_ * sc_) - math.cos(a_)) / k_
        if self.escape_goal is not None:
            if now < self.escape_goal[2]:
                tx, ty = self.escape_goal[0], self.escape_goal[1]
            else:
                self.escape_goal = None

        # LINE FOLLOWING (owner 2026-12-19): steer at a point on the line previous waypoint -> goal, so a heading error at the start of a
        # leg does not turn into a lateral drift (IMU yaw only, no encoders). Recoveries own the goal while they are active.
        if (self.get_parameter('line_follow_enabled').value and (tx, ty) == (gx, gy) and self.escape_goal is None and self.detour is None
                and self.grid_wp is None and not self.narrow_on and not in_cor_ and not hd_active and dist_goal >= 0.8
                and self.stage.state == 'idle' and not getattr(self, 'stage_near', False) and not (stg is not None and stg.own)):
            if self.line_start is None:
                self.line_start = (rx, ry)
            a_ = self.prev_target if self.prev_target is not None else self.line_start
            if a_ is not None:
                lpx_, lpy_, le_, ls_, lleg_ = line_follow.line_pursuit_point(
                    a_[0], a_[1], self.target_waypoint.pose.position.x, self.target_waypoint.pose.position.y, rx, ry,
                    float(self.get_parameter('line_lookahead_m').value))
                if lleg_ > float(self.get_parameter('line_follow_min_leg_m').value):
                    tx, ty = lpx_, lpy_
                    if now - self.line_log_t > 5.0:
                        self.line_log_t = now
                        la_ = math.atan2(self.target_waypoint.pose.position.y - a_[1], self.target_waypoint.pose.position.x - a_[0])
                        herr_ = math.degrees(math.atan2(math.sin(yaw - la_), math.cos(yaw - la_)))
                        self.get_logger().info(f'line follow: leg ({a_[0]:.2f},{a_[1]:.2f})->({self.target_waypoint.pose.position.x:.2f},'
                                               f'{self.target_waypoint.pose.position.y:.2f}), cross-track e {le_:+.2f} m, heading err {herr_:+.1f} deg')

        c, s = math.cos(yaw), math.sin(yaw)
        goal_b = (( tx - rx) * c + (ty - ry) * s, -(tx - rx) * s + (ty - ry) * c)
        if self.grid_wp is not None:
            goal_b = (float(self.grid_wp[0]), float(self.grid_wp[1]))
            err = math.atan2(goal_b[1], goal_b[0])
            if abs(err) > float(self.get_parameter('grid_path_pivot_rad').value) and self.get_parameter('pivot_enabled').value:
                # the route bends sharply (box ahead, wall beside): the arcs do not turn that hard at creep speed, so turn on the
                # spot to the route first, with the same swept-body check as the corner turn (closed-loop sim 2026-12-18)
                w = math.copysign(max(self.heading_min_w, min(0.8, 1.5 * abs(err))), err)
                x_, y_, th_ = self._rollout(0.0, w)
                upto = np.abs(th_) <= abs(err) + 0.1
                upto[0] = True
                x_, y_, th_ = x_[upto], y_[upto], th_[upto]
                if self._clearance(x_, y_, th_, obs).min() >= self.margin * 0.5:
                    cmd = Twist()
                    self._note_mode(now, 'GRID_TURN', f'turn on the spot to the grid route, {math.degrees(err):+.0f} deg')
                    cmd.angular.z = float(max(-self.max_w, min(self.max_w, w / self.yaw_gain)))
                    self.cmd_pub.publish(cmd)
                    self.progress_ref = (dist_goal, now, gx, gy)      # turning to the route is not a stall
                    self.prev_w = self.prev_v = 0.0
                    self.last_cmd = (0.0, cmd.angular.z)
                    return
        if (self.escape_goal is None and not getattr(self, 'goal_has_heading', False) and 0.0 < goal_b[0] < 0.8
                and abs(goal_b[1]) < float(self.get_parameter('final_hold_lat_m').value)):
            # final approach: keep the heading, do not steer onto the exact point. Within this sideways offset the rover is on target
            # (the state machine accepts a stop point by the along-heading distance); steering to it turned the rover 10-40 deg in the
            # last half metre (real rover 2026-12-18). Obstacles still veto the arcs.
            goal_b = (goal_b[0], 0.0)

        # camera lane-keeping: shift the goal towards the lane centre (soft; obstacles still veto arcs)
        shift = 0.0
        dt = 0.1 if self.last_plan_t is None else max(0.0, min(0.5, now - self.last_plan_t))
        self.last_plan_t = now
        use = False
        fresh = (not in_traversable_zone and not self.tilted
                 and now - self.lane_t < self.get_parameter('lane_cue_timeout_s').value)
        # the HARD lane edge is refreshed whenever the cue is good, also in a sharp turn, an escape or a detour (the soft goal shift below
        # is not): S9 e00 2026-12-03 dropped the edge in the right U-turn (goal off the lane axis) and the escape leg crossed the tape
        edge_ok = (self.get_parameter('lane_enabled').value and fresh and self.lane_conf >= 0.5 and self._lane_consistent()
                   and abs(self.lane_lat_err) <= self.get_parameter('lane_max_abs_lat').value)
        if (self.get_parameter('lane_enabled').value and fresh and self.lane_conf >= 0.5 and self.escape_goal is None and self._lane_consistent()
                and abs(self.lane_lat_err) <= self.get_parameter('lane_max_abs_lat').value):
            h = self.lane_hdg_err
            gbear = math.atan2(goal_b[1], goal_b[0])
            use = abs(math.atan2(math.sin(gbear + h), math.cos(gbear + h))) < self.get_parameter('lane_goal_cone').value
            # Same rule as the arc lane cost: no lane pull while dodging (2026-12-03, S3 'head-on in lane': the shift sat at -0.80 m
            # towards the mover's side through the whole encounter and helped pin the rover against it). The hard lane edge stays on.
            dodging = (self.evading or mover_near
                       or (obs.shape[0] and bool(np.any((obs[:, 0] > self.HALF_L) & (obs[:, 0] < self.HALF_L + 1.5)
                                                        & (np.abs(obs[:, 1]) < self.HALF_W + 0.3)))))
            use = use and not dodging
        self.lane_cost_cue = (self.lane_lat_err, self.lane_hdg_err) if use else None
        if use:
            self.sensor_use.add('lane_cue')
        if self.odo_last is not None:
            self.odo_s += min(0.3, math.hypot(rx - self.odo_last[0], ry - self.odo_last[1]))
        self.odo_last = (rx, ry)
        if use or edge_ok:
            h, lat = self.lane_hdg_err, self.lane_lat_err
            bx_, by_ = -lat * math.sin(h), -lat * math.cos(h)          # lane centre under the rover (base_link)
            a = yaw - h
            self.lane_line_hist = [q for q in self.lane_line_hist + [(self.odo_s, a)] if self.odo_s - q[0] <= 1.5]
            k = 0.0
            q0 = self.lane_line_hist[0]
            if self.odo_s - q0[0] >= 0.5:                            # curvature from the lane direction change over the last metres
                k = math.atan2(math.sin(a - q0[1]), math.cos(a - q0[1])) / (self.odo_s - q0[0])
                k = max(-0.8, min(0.8, k))
            lx_, ly_ = rx + c * bx_ - s * by_, ry + s * bx_ + c * by_
            kt_ = self._tape_curvature(lx_, ly_, a, rx, ry) if self.get_parameter('tape_curvature').value else None
            if kt_ is not None:
                k = kt_
            elif (abs(k) < 0.15 and self.get_parameter('goal_chord_curvature').value and obs.shape[0]
                  and bool(np.any((obs[:, 0] > 0.0) & (obs[:, 0] < 3.0) & (np.abs(obs[:, 1]) < float(self.get_parameter('lane_half_width').value) + 0.3)))):
                # no tape fit and no measured bend: a goal well to one side of the lane direction and within 5.5 m is a bend ahead (a
                # biased goal on a straight stays within ~0.6 m of the line). Circle tangent to the lane at the lane point through the goal.
                ga_ = (gx - lx_) * math.cos(a) + (gy - ly_) * math.sin(a)
                gl_ = -(gx - lx_) * math.sin(a) + (gy - ly_) * math.cos(a)
                if abs(gl_) > 1.0 and ga_ > 0.3 and math.hypot(ga_, gl_) < 5.5:
                    k = max(-0.8, min(0.8, 2.0 * gl_ / (ga_ * ga_ + gl_ * gl_)))
            self.lane_line = (lx_, ly_, a, k, now, self.odo_s)
        elif self.lane_line is not None and (now - self.lane_line[4] > self.get_parameter('lane_edge_hold_s').value
                                             or self.odo_s - self.lane_line[5] > self.get_parameter('lane_edge_hold_m').value):
            self.lane_line, self.lane_line_hist = None, []
        lim = self.get_parameter('lane_max_shift').value
        ki = self.get_parameter('lane_ki').value
        if use:
            wgt = max(0.0, min(1.0, (self.lane_conf - 0.45) / 0.15))
            self.lane_int += wgt * self.lane_lat_err * dt
            if ki > 0.0:
                self.lane_int = max(-lim / ki, min(lim / ki, self.lane_int))      # anti-windup
            shift = wgt * max(-lim, min(lim, -self.get_parameter('lane_gain').value * self.lane_lat_err - ki * self.lane_int))
        else:
            # no usable lane cue (lost, escape leg, sharp turn): no sideways shift. The old code kept steering by the
            # integral for ~15 s with no lane data, which pulled escape legs and turns off course.
            self.lane_int *= math.exp(-dt / 2.0)
            shift = 0.0
        # a sideways correction only makes sense for a goal well AHEAD: next to a near goal it would just turn the rover on the spot
        shift *= max(0.0, min(1.0, (goal_b[0] - 0.5) / 1.0))
        self.lane_shift += 0.3 * (shift - self.lane_shift)
        if abs(self.lane_shift) > 1e-3:
            h = self.lane_hdg_err
            goal_b = (goal_b[0] + self.lane_shift * math.sin(h), goal_b[1] + self.lane_shift * math.cos(h))   # lane left normal in base_link

        if self.escape_goal is None and not (self.evading or self.movers or any(t['vok'] and not t.get('stat') for t in self.dyn_tracks)):
            ga_ = self._gap_aim(obs, rx, ry, yaw)
            self.gap_shift += 0.4 * (ga_ - self.gap_shift)
        else:
            self.gap_shift = 0.0
        if abs(self.gap_shift) > 1e-3 and self.lane_line is not None:
            ha_ = yaw - self.lane_line[2]
            gsc_ = max(0.0, min(1.0, (goal_b[0] - 0.5) / 1.0))
            goal_b = (goal_b[0] + gsc_ * self.gap_shift * math.sin(ha_), goal_b[1] + gsc_ * self.gap_shift * math.cos(ha_))

        self._update_evade(rx, ry, yaw, now)
        if self.cw_dec.stop and self.cw_dec.dash is None and not self.evading:
            # crossing_wait WATCH / WAIT: stand before the mover's band (observe, learn the period, wait for the dash)
            self.progress_ref = (dist_goal, now, gx, gy)      # waiting is not a stall
            self.rev_cycles = 0
            self.prev_w = self.prev_v = 0.0
            self.last_cmd = (0.0, 0.0)
            self.cmd_pub.publish(Twist())
            return
        if self.get_parameter('yield_fsm').value and self.detour is None and self._yield_hold(rx, ry, yaw, now):
            self._hold_account(0.0, 0.0, dist_goal, now, 'yield to a measured mover ahead', gx, gy)
            self.rev_cycles = 0
            self.prev_w = 0.0
            self.prev_v = 0.0
            self.last_cmd = (0.0, 0.0)
            self.cmd_pub.publish(Twist())
            return
        bias = 0.0
        if self.detour is not None:
            if now > self.detour[1] or self._corridor_clear(goal_b, obs):
                self.get_logger().info('Detour ended.')
                if now - self.early_start_t < 1.0:
                    self.early_block_until = now + 8.0    # the lean ended in the cycle it started: do not restart it every cycle
                self.detour = None
            elif obs.shape[0] and np.any((obs[:, 0] > 0.2) & (obs[:, 0] < self.HALF_L + 1.2) & (np.abs(obs[:, 1]) < self.HALF_W + 0.15)):
                # The side was chosen for the obstacle that started the detour. A NEXT obstacle (slalom: cone 1 left -> lean right, cone 2
                # right of the centre) may lie on the leaning side: the stale lean then drove the rover into its side of cone 2 and pinned
                # it between cone and tape (course sim 'slalom e36' 0/5, 2026-12-04). Re-pick the side when the blockers ahead lie on it.
                blk_ = obs[(obs[:, 0] > 0.2) & (obs[:, 0] < self.HALF_L + 1.2) & (np.abs(obs[:, 1]) < self.HALF_W + 0.15)]
                my_ = float(np.mean(blk_[:, 1]))
                held_ = side_commit_valid(self.side_commit, rx, ry, yaw, now, self.HALF_L) and math.hypot(
                    rx + math.cos(yaw) * float(np.mean(blk_[:, 0])) - math.sin(yaw) * my_ - self.side_commit['wx'],
                    ry + math.sin(yaw) * float(np.mean(blk_[:, 0])) + math.cos(yaw) * my_ - self.side_commit['wy']) < 0.8
                if self.detour[0] * my_ > 0.08 and not held_ and not self.side_lock.active(now):      # the committed obstacle itself never flips the side
                    fs_ = self._free_sides(blk_, obs, rx, ry, yaw)
                    new_ = (0.4 if fs_[0] > fs_[1] else -0.4) if fs_ is not None and abs(fs_[0] - fs_[1]) > 0.1 else (-0.4 if my_ > 0.0 else 0.4)
                    if self.side_pref != 0.0 and (fs_ is None or abs(fs_[0] - fs_[1]) <= 0.1 or self._pref_from_gaps(fs_) is not None):
                        new_ = 0.4 * self.side_pref
                    if new_ != self.detour[0]:
                        self.detour = (new_, self.detour[1])
                        self.get_logger().info(f'Detour side changed to the {"left" if new_ > 0 else "right"}: the next obstacle lies on the old side.')
                bias = self.detour[0] * self.DETOUR_LEAN      # something still sits in front of the nose: keep leaning past it
        if bias == 0.0 and self.side_lock.active(now) and obs.shape[0] and np.any(
                (obs[:, 0] > 0.2) & (obs[:, 0] < self.HALF_L + 1.2) & (np.abs(obs[:, 1]) < self.HALF_W + 0.15)):
            bias = self.side_lock.get(now) * self.DETOUR_LEAN      # still in front of the nose after the reverse: lean to the locked side
        # early avoid (old rpi code): a STATIC obstacle in the footprint corridor within APPROACH_CAP_M of the nose -> slow to APPROACH_CAP_V
        self.approach_cap = 0.0
        if (obs.shape[0] and not mover_near and not self.movers and not any(t['vok'] and not t.get('stat') for t in self.dyn_tracks)
                and bool(np.any((obs[:, 0] > self.HALF_L) & (obs[:, 0] < self.HALF_L + self.APPROACH_CAP_M) & (np.abs(obs[:, 1]) < self.HALF_W + 0.1)))):
            self.approach_cap = self.APPROACH_CAP_V
        self._bo_ctx = (goal_b, obs, (rx, ry, yaw))
        self._backoff_tick(rx, ry, now)
        rc_cmd = self._rev_commit_step(rx, ry, yaw, obs, dist_goal, now, mover_near, in_cor_)
        self._cut = set()
        v, w, ok = self._best_arc(goal_b, obs, bias, (rx, ry, yaw), now)
        changed_ = False
        if 'us' in self._cut and 0 < self.n_us_obs <= obs.shape[0]:
            # an ultrasonic point cut an arc the LiDAR left open: re-plan once without the ultrasonic points and compare
            keep_ = (self._soft_pass, self._contact, self.in_band, self.dyn_rejects, self._cut)
            self._shadow = True
            try:
                v2_, w2_, _ = self._best_arc(goal_b, obs[:obs.shape[0] - self.n_us_obs], bias, (rx, ry, yaw), now)
            finally:
                self._shadow = False
                self._soft_pass, self._contact, self.in_band, self.dyn_rejects, self._cut = keep_
            changed_ = abs(v - v2_) > 1e-6 or abs(w - w2_) > 1e-6
        self.sensor_use.commit_cycle(self._cut, changed_)
        v0, w0, ok0 = v, w, ok                         # the normal planner's answer (kept for a released corridor / narrow stop)
        cor = self._corridor_cmd(self._to_base(gx, gy, rx, ry, yaw)) if self.get_parameter('corridor_mode').value else None
        cor = self._corridor_hold(cor, obs, now) if self.get_parameter('corridor_mode').value else cor
        nar = self._narrow_step(rx, ry, yaw, gx, gy, obs, now)
        recovery = ('escape waypoint' if self.escape_goal is not None else 'detour' if self.detour is not None
                    else 'reverse-commit' if self.rev_commit is not None else 'back-out' if now < self.backout_until else None)
        mode, msg = self.arbiter.select(now, {'NARROW': nar is not None and 'inside a narrow zone',
                                              'CORRIDOR': cor is not None and 'both walls fitted',
                                              'RECOVERY': recovery})
        if msg:
            self.get_logger().info(msg)
        if mode != 'NARROW':
            nar = None
        if mode == 'CORRIDOR':
            # tunnel / corridor: two parallel walls and the goal along them -> stay centred and drive straight (user, 2026-12-03:
            # "a tunnel means just go straight without hitting anything"). No rollouts, lane cue, escape or detour in here.
            v, w, ok = cor[0], cor[1], True
            self.progress_ref = (dist_goal, now, gx, gy)
            self.escape_goal = None
            self.detour = None
            self.backout_until = 0.0
            if self.arbiter.stalled(now, v) and abs(cor[2]) < 0.15 and abs(cor[3]) < 0.35:
                # stood still on the centre line for corridor_release_s (a point in the straight swept path): the normal planner may
                # move forward this cycle; never a reverse or a spin in here
                v = min(max(v0, 0.0), 0.1)
                w = w0 if v >= 0.02 else 0.0
                self.get_logger().info('corridor: stopped too long on the centre line: normal planner (forward only) this cycle', throttle_duration_sec=2.0)
            self.get_logger().info(f'corridor: centre offset {cor[2]:+.2f} m, wall angle {math.degrees(cor[3]):+.1f} deg, '
                                   f'width {cor[4]:.2f} m -> v={v:.2f} w={w:+.2f}', throttle_duration_sec=1.0)
        if nar is not None:
            # bridge / ramp: follow the line, no rollouts, escape, detour or reverse (leaving the deck sideways = falling off)
            if nar[2]:
                # released stop: the normal planner's answer, forward arcs only (no reverse, no spin), at the narrow speed
                v = min(max(v0, 0.0), float(self.get_parameter('narrow_v').value))
                w = w0 if v >= 0.02 else 0.0
                ok = True
            else:
                v, w, ok = nar[0], nar[1], True
                if self.pitch_hist and abs(self.pitch_hist[-1]) > float(self.get_parameter('narrow_ramp_pitch_rad').value):
                    wm_ = float(self.get_parameter('narrow_ramp_w_max').value)
                    w = max(-wm_, min(wm_, w))        # on the ramp: keep straight, a lateral error can only be fixed before it
            self.progress_ref = (dist_goal, now, gx, gy)
            self.escape_goal = None
            self.detour = None
            self.backout_until = 0.0
            self.closing_until = -1.0
        if nar is not None or mode == 'CORRIDOR':
            v, w = self._narrow_guard(now, v, w)
        else:
            self._narrow_guard_reset()
        if nar is None and v < 0.02 and self.goal_tol < dist_goal < 0.6 and self.escape_goal is None:
            cv, cw = self._final_creep(goal_b, obs, (rx, ry, yaw))
            if cv > 0.0:
                v, w, ok = cv, cw, True
                self.creep_t = now
                if self.creep_ref is None:
                    self.creep_ref = (dist_goal, now)
        if self.creep_t < now - 0.5:
            self.creep_ref = None
        self.rev_cycles = self.rev_cycles + 1 if v < 0.0 else 0
        self._hold_account(v, w, dist_goal, now, ('mover band door shut or a detection reaches every forward arc' if self.dyn_rejects
                                                  else 'no forward arc is clear of the obstacles'), gx, gy)
        # Closing reflex (2026-12-04, S3 patrol 0.4 m/s: rover stood 0.6 m from a patrol it never measured and was hit 2600 times):
        # the rover is still and the nearest obstacle comes >= 0.15 m closer within 1 s while within 0.7 m -> back off 1.2 s, if
        # the rear is clear. Generic: it needs no track, velocity or mover model.
        # field 2026-12-19: an obstacle first SEEN (nothing -> 0.01 m, 'approached 8.99 m') is not one closing in: start must be < 1.5 m
        near_ = self._nearest(obs) if obs.shape[0] else 9.0
        hist_ = [q for q in getattr(self, 'near_hist', []) if now - q[0] <= 1.0] + [(now, near_, abs(self.meas_speed) < 0.05)]
        self.near_hist = hist_
        if (nar is None and hist_[0][2] and all(q[2] for q in hist_) and now - hist_[0][0] >= 0.6 and hist_[0][1] - near_ >= 0.15
                and hist_[0][1] < 1.5 and near_ < 0.7 and not self._rear_unsafe((rx, ry, yaw), now)):
            self.closing_until = now + 1.2
            self.get_logger().info(f'closing: obstacle approached {hist_[0][1] - near_:.2f} m in {now - hist_[0][0]:.1f} s while still: backing off')
        if nar is None and now < getattr(self, 'closing_until', -1.0):
            xr, yr, thr = self._rollout(self.rev_v, 0.0)
            if self._clearance(xr, yr, thr, obs).min() >= self.margin * 0.5 and self._recovery_ok(xr, yr, thr, (rx, ry, yaw)):
                v, w, ok = self.rev_v, 0.0, True
            else:
                self.closing_until = -1.0
        if rc_cmd is not None and nar is None and mode in ('NORMAL', 'RECOVERY'):
            v, w, ok = rc_cmd                                   # straight reverse first (bypasses the arc scoring on purpose)
        blk = ''
        if v < 0.02 and obs.shape[0]:
            front = obs[(obs[:, 0] > 0.0) & (obs[:, 0] < self.HALF_L + 2.0) & (np.abs(obs[:, 1]) < self.HALF_W + 0.15)]
            if front.shape[0]:
                p = front[np.argmin(front[:, 0])]
                blk = f' block=({p[0]:.2f},{p[1]:.2f}) n_front={front.shape[0]}'      # nearest point in the straight-ahead strip (base frame)
        self.get_logger().info(
            f'plan: goal_b=({goal_b[0]:.2f},{goal_b[1]:.2f}) n_obs={len(obs)} dyn={len(self.dyn_tracks)} nearest={self._nearest(obs):.2f} -> v={v:.2f} w={w:.2f} ok={ok} yaw_gain={self.yaw_gain:.2f} lane_shift={self.lane_shift:.2f}{blk}',
            throttle_duration_sec=3.0)
        if self.dyn_tracks:
            self.get_logger().info('DYN ' + ' | '.join(f"({t['x']:.2f},{t['y']:.2f}) v=({t['vx']:.2f},{t['vy']:.2f}) n={t['n']} vok={t['vok']} age={now - t['t']:.1f}" for t in self.dyn_tracks)
                                   + f' rover=({rx:.2f},{ry:.2f}) cmd=({v:.2f},{w:.2f})', throttle_duration_sec=0.5)
        cmd = Twist()
        t_now = self.get_clock().now().nanoseconds * 1e-9
        if v > self.prev_v and v > 0.0 and self.prev_v_t is not None:   # safety net for paths that bypass _best_arc; keep the arc curvature
            v_r = min(v, max(self.prev_v, 0.0) + self.a_acc * max(0.1, min(0.3, t_now - self.prev_v_t)))
            w = w * v_r / v
            v = v_r
        ra_ = float(self.get_parameter('rev_accel').value)
        if ra_ > 0.0 and self.prev_v_t is not None and (v < 0.0 or self.prev_v < 0.0):
            # gentle back-out (S9 run 7: the reverse jerks threw the payload off the deck): reverse speed ramps in and out
            st_ = ra_ * max(0.05, min(0.3, t_now - self.prev_v_t))
            v = max(self.prev_v - st_, min(self.prev_v + st_, v)) if v < 0.0 or self.prev_v < 0.0 else v
        mdv = float(self.get_parameter('min_drive_v').value)
        if 0.0 < v < mdv and dist_goal < 0.6:
            # final approach only: the motors do not move the rover below this (real rover 2026-12-18: 0.03 m/s stalled 12 cm short).
            # Never elsewhere (a slow-down for an obstacle or a tape wall stays), and only if the faster arc is clear.
            xm, ym, thm = self._rollout(mdv, w)
            if (self._clearance(xm, ym, thm, obs).min() >= self.margin
                    and bool(np.all(self._lane_ok(*self._arc_world(xm, ym, thm, (rx, ry, yaw)), (rx, ry, yaw))))):
                v = mdv
        self.prev_v, self.prev_v_t = float(v), t_now
        v, w = self._no_pivot(v, w)
        cmd.linear.x = float(v)
        w_out = w / self.yaw_gain if v >= 0.0 else w
        cmd.angular.z = float(max(-self.max_w, min(self.max_w, w_out)))
        self.prev_w = float(max(-self.max_w, min(self.max_w, w)))
        self.last_cmd = (cmd.linear.x, cmd.angular.z)
        self.cmd_pub.publish(cmd)


# kept so older imports keep working
LocalPlannerAPFNode = LocalPlannerNode


def main(args=None):
    rclpy.init(args=args)
    node = LocalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._log_sensor_use()
        node.save_map()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
