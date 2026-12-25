"""Traffic signs and traffic signals: class registry, behaviour table and confirmation (pure, no rclpy). Block 1, 2026-12-23.

Two families, never mixed:
  SIGN    a planar board, identified in the camera by SHAPE (octagon, ring, blue board) plus symbol / text.
  SIGNAL  a lamp housing with a vertical stack of 3 lamps, exactly one lit, identified by the POSITION of the lit lamp
          (top = RED, middle = AMBER, bottom = GREEN) plus brightness; hue is only a veto (sign_detect.detect_lights).
The published /qr_detection tags are unchanged (frozen contract): STOP_SIGN, SPEED_LIMIT[_20|_30|_50], ARROW_LEFT / ARROW_RIGHT,
SIGN_PARKING / PARKING_BAY, TRAFFIC_LIGHT_RED / _AMBER / _GREEN. The family is read from the tag here (classify), so the state
machine never matches loose tokens ('RED' in a STOP tag cannot happen: STOP_SIGN has no RED token, and a SIGNAL tag always starts
with TRAFFIC_LIGHT_). An optional prefix 'SIGN:' / 'SIGNAL:' is accepted for later blocks.

Trigger rule (owner 2026-12-23, every class): a confident camera classification (class only, no size) AND a LiDAR pole on the
camera bearing, at a range inside the class window. The camera gives the BEARING only. The distance is the LiDAR range to the pole.
No pole = no action. Image-size range (pinhole from pixel height) is not used for any decision.
"""
import math
import re
from dataclasses import dataclass, field

SIGN, SIGNAL = 'SIGN', 'SIGNAL'

# class key -> (family, action). The action names are the handlers of task_state_machine_node (_act_<action>).
CLASSES = {
    'stop': (SIGN, 'halt_hold'),          # halt stop_hold_s, then stop_cooldown_s in which STOP reads are ignored
    'speed': (SIGN, 'speed_cap'),         # /speed_limit cap until the next checkpoint
    'turn_left': (SIGN, 'route_hint'),    # stored as a route hint for the decision zone (later block); no waypoint by default
    'turn_right': (SIGN, 'route_hint'),
    'parking': (SIGN, 'route_hint'),      # stored as a hint for the parking block (later)
    'red': (SIGNAL, 'hold_until_green'),  # hold until a confirmed GREEN or red_hold_max_s, then red_cooldown_s
    'amber': (SIGNAL, 'slow_then_hold'),  # slow; hold only if still confirmed after the slow phase; own timeout; resumes
    'green': (SIGNAL, 'resume'),          # ends a RED / AMBER hold or slow phase (never a STOP sign hold)
}

# parameter defaults per class (node parameters <key>_confirm_count, <key>_confirm_window_s, <key>_pole_min_m, <key>_pole_max_m,
# <key>_pole_bearing_tol_rad, <key>_cooldown_s). Pole ranges are from base_link. The two turn classes share the 'turn' parameters.
RULE_DEFAULTS = {
    #          confirm window  pole_min pole_max  bearing_tol cooldown
    'stop':   (1,      0.8,    1.2,     1.8,      0.35,       10.0),   # field 2026-12-19 pole fusion window; the read goes to the pole closest in bearing (sim 2026-12-23: a far STOP read was given to a near speed-sign pole)
    'red':    (2,      0.8,    1.0,     2.5,      0.35,       20.0),   # cooldown applies after a hold that ended by its time limit
    'amber':  (4,      1.0,    1.0,     2.5,      0.35,       15.0),   # 4 reads: a single false amber blob no longer halts (field 2026-12-19)
    'green':  (2,      5.0,    0.5,     4.0,      0.35,       0.0),    # GREEN is read sparsely (small lamp): long window
    'speed':  (2,      0.8,    0.5,     2.5,      0.35,       0.0),
    'turn':   (3,      1.0,    0.5,     2.0,      0.35,       8.0),
    'parking': (3,     1.0,    0.5,     4.0,      0.35,       10.0),   # Block 4: the slot is planned from the P pole, so read it early
}


def param_key(cls_key):
    return 'turn' if cls_key in ('turn_left', 'turn_right') else cls_key


@dataclass
class Rule:
    key: str
    family: str
    action: str
    confirm: int = 2
    window_s: float = 0.8
    pole_min_m: float = 0.5
    pole_max_m: float = 2.5
    bearing_tol_rad: float = 0.35
    cooldown_s: float = 0.0


def default_rules():
    out = {}
    for k, (fam, act) in CLASSES.items():
        c, w, lo, hi, tol, cd = RULE_DEFAULTS[param_key(k)]
        out[k] = Rule(k, fam, act, c, w, lo, hi, tol, cd)
    return out


@dataclass
class Read:
    key: str              # class key of CLASSES
    family: str
    value: int = 0        # speed limit number (cm/s) or 0
    tag: str = ''


def classify(tag):
    """Read (class key, family, value) of a /qr_detection tag, or None for anything that is not a traffic sign / signal (QR routes,
    zebra, cones, payload). Whole-token match: 'SHARED' is not RED; a STOP_SIGN never carries a signal token."""
    t = str(tag).strip().upper()
    prefix = None
    m = re.match(r'^(SIGN|SIGNAL)\s*[:/]\s*(.*)$', t)
    if m:
        prefix, t = m.group(1), m.group(2)
    tok = [x for x in re.split(r'[^A-Z0-9]+', t) if x]
    s = set(tok)
    if ('TRAFFIC' in s and 'LIGHT' in s) or prefix == SIGNAL or tok[:1] == ['SIGNAL']:
        for colour, key in (('RED', 'red'), ('AMBER', 'amber'), ('YELLOW', 'amber'), ('GREEN', 'green')):
            if colour in s:
                return Read(key, SIGNAL, 0, t)
        return None
    if 'STOP' in s:
        return Read('stop', SIGN, 0, t)
    if 'SPEED' in s and 'LIMIT' in s:
        digits = [int(x) for x in tok if x.isdigit()]
        return Read('speed', SIGN, digits[0] if digits else 0, t)
    if 'ARROW' in s and 'LEFT' in s:
        return Read('turn_left', SIGN, 0, t)
    if 'ARROW' in s and 'RIGHT' in s:
        return Read('turn_right', SIGN, 0, t)
    if 'PARKING' in s or (prefix == SIGN and tok == ['P']):
        return Read('parking', SIGN, 0, t)
    return None


def read_bearing(x, y):
    """Bearing (rad, + = left) of a camera read. camera_node publishes (x, y) on one ray through the image column (y / x = -norm_x *
    W / (2 fx)), so atan2(y, x) depends on the image column only, never on the pixel size. x <= 0 (direct injection) = straight ahead
    unless y says otherwise."""
    x, y = float(x), float(y)
    if x <= 0.0:
        return math.atan2(y, 1.0) if y else 0.0
    return math.atan2(y, x)


def pole_candidates(obstacles, lidar_x=0.0, camera_x=0.0, max_width_m=0.25, max_range_m=8.0, with_xy=False, camera_y=0.0, fov_deg=360.0):
    """[(range from base_link, bearing seen from the CAMERA)] of every pole-sized LiDAR cluster up to max_range_m. The bearing is taken
    from the camera position (parallax between camera_x and lidar_x is removed), so it compares directly with the read bearing.
    with_xy: (range, bearing, (x, y) in base_link). camera_y = camera left of base_link (robot_geometry camera_y). fov_deg = LiDAR field of
    view (scan_fov_deg, 230 on the real rover): a cluster outside +-fov/2 (LiDAR bearing) is not used."""
    out = []
    half = math.radians(float(fov_deg)) / 2.0
    for x, y, r in obstacles:
        if 2.0 * float(r) > max_width_m:
            continue
        if abs(math.atan2(float(y), float(x))) > half + 1e-9:
            continue
        px = float(x) + lidar_x
        rng = math.hypot(px, float(y))
        if rng <= max_range_m:
            b = math.atan2(float(y) - camera_y, px - camera_x)
            out.append((rng, b, (px, float(y))) if with_xy else (rng, b))
    return out


def match_pole_why(obstacles, bearing_rad, lidar_x=0.0, camera_x=0.0, max_width_m=0.25, min_m=1.2, max_m=1.8, bearing_tol_rad=0.35,
                   ambiguity_rad=0.06, max_range_m=8.0, base_tol_rad=0.10, lat_unc_m=0.15, camera_y=0.0, fov_deg=360.0):
    """(range m or None, reason). The read belongs to the pole CLOSEST in bearing among ALL poles up to max_range_m (not only those in the
    window): a STOP sign 7 m ahead is not given to a speed-sign pole 2.4 m ahead. Action only if that pole is inside [min_m, max_m].
    Two poles within the tolerance whose bearing errors differ by less than ambiguity_rad = ambiguous = no action."""
    r, why, _ = match_pole_detail(obstacles, bearing_rad, lidar_x, camera_x, max_width_m, min_m, max_m, bearing_tol_rad, ambiguity_rad,
                                  max_range_m, base_tol_rad, lat_unc_m, camera_y, fov_deg)
    return r, why


def match_pole_detail(obstacles, bearing_rad, lidar_x=0.0, camera_x=0.0, max_width_m=0.25, min_m=1.2, max_m=1.8, bearing_tol_rad=0.35,
                      ambiguity_rad=0.06, max_range_m=8.0, base_tol_rad=0.10, lat_unc_m=0.15, camera_y=0.0, fov_deg=360.0):
    """match_pole_why plus the base_link (x, y) of the pole the read belongs to (also when it is outside the window), or None."""
    cands = []
    for rng, b, xy in pole_candidates(obstacles, lidar_x, camera_x, max_width_m, max(max_range_m, max_m), True, camera_y, fov_deg):
        diff = abs(math.atan2(math.sin(b - bearing_rad), math.cos(b - bearing_rad)))
        # tolerance shrinks with range: base_tol (camera calibration) + the angle of lat_unc_m (sign face vs pole, mount offsets) at that
        # range, capped at bearing_tol_rad. Sim 2026-12-23: a RED lamp 12 m away (-3 deg, its mast beyond the LiDAR obstacle range) was
        # given to the STOP pole at 2.2 m (-17 deg) with a flat 0.35 rad tolerance.
        tol = min(bearing_tol_rad, base_tol_rad + math.atan2(lat_unc_m, max(rng, 0.1)))
        if diff <= tol:
            cands.append((diff, rng, xy))
    if not cands:
        return None, 'no pole on the bearing', None
    cands.sort(key=lambda c: c[0])
    if len(cands) > 1 and cands[1][0] - cands[0][0] < ambiguity_rad:
        return None, f'ambiguous: poles at {cands[0][1]:.1f} m and {cands[1][1]:.1f} m on nearly the same bearing', None
    rng, xy = cands[0][1], cands[0][2]
    if not (min_m <= rng <= max_m):
        return None, f'its pole is at {rng:.2f} m, outside {min_m:.1f}-{max_m:.1f} m', xy
    return rng, 'ok', xy


def match_pole(obstacles, bearing_rad, lidar_x=0.0, camera_x=0.0, max_width_m=0.25, min_m=1.2, max_m=1.8, bearing_tol_rad=0.35,
               ambiguity_rad=0.06, max_range_m=8.0, base_tol_rad=0.10, lat_unc_m=0.15, camera_y=0.0, fov_deg=360.0):
    """Range (m, from base_link) of the LiDAR pole that carries the sign / signal seen on `bearing_rad`, or None (see match_pole_why).
    obstacles = /obstacle_list (x, y, radius) in the LiDAR frame (x forward, y left); lidar_x / camera_x = forward offsets from base_link."""
    return match_pole_why(obstacles, bearing_rad, lidar_x, camera_x, max_width_m, min_m, max_m, bearing_tol_rad, ambiguity_rad, max_range_m, base_tol_rad, lat_unc_m, camera_y, fov_deg)[0]


def to_world(rover_xyyaw, xy):
    x, y, yaw = rover_xyyaw
    c, s_ = math.cos(yaw), math.sin(yaw)
    return x + c * xy[0] - s_ * xy[1], y + s_ * xy[0] + c * xy[1]


def tracked_pole_range(rover_xyyaw, pole_world, obstacles, lidar_x=0.0, max_width_m=0.25, match_m=0.3):
    """Range (m, base_link) of a pole remembered in odom when the LiDAR STILL sees a pole-sized cluster within match_m of it, else None.
    Used when a confirmed sign has left the camera view before its pole entered the window: the distance is still LiDAR only."""
    for x, y, r in obstacles:
        if 2.0 * float(r) > max_width_m:
            continue
        wx, wy = to_world(rover_xyyaw, (float(x) + lidar_x, float(y)))
        if math.hypot(wx - pole_world[0], wy - pole_world[1]) <= match_m:
            return math.hypot(float(x) + lidar_x, float(y))
    return None


def parking_slot(pole_xy, axis_xy, standoff_m, nose_m, approach_m):
    """Slot in front of a P sign pole (Block 4, owner 2026-12-23): the slot centre lies on the sign's facing axis (unit vector from the pole
    toward the side the sign faces), standoff_m from the pole to the rover nose, nose_m from base_link to the nose. The rover faces the
    sign. Returns ((slot x, y), final yaw, (approach x, y) approach_m further out on the same axis)."""
    ax, ay = axis_xy
    n = math.hypot(ax, ay) or 1.0
    ax, ay = ax / n, ay / n
    d = standoff_m + nose_m
    slot = (pole_xy[0] + ax * d, pole_xy[1] + ay * d)
    app = (slot[0] + ax * approach_m, slot[1] + ay * approach_m)
    return slot, math.atan2(-ay, -ax), app


@dataclass
class Confirmer:
    """Per-class consecutive-read counter: `confirm` reads of one class, each within `window_s` of the previous one. Classes are
    independent, so a STOP sign and a lamp in the same frame (interleaved reads) both confirm."""
    state: dict = field(default_factory=dict)     # key -> (count, last time)

    def hit(self, key, now_s, need, window_s):
        n, last = self.state.get(key, (0, -1e18))
        n = n + 1 if (now_s - last) <= window_s else 1
        self.state[key] = (n, now_s)
        return n >= max(1, int(need))

    def reset(self, key=None):
        if key is None:
            self.state.clear()
        else:
            self.state.pop(key, None)


def speed_cap_mps(value):
    """SPEED_LIMIT_<n>: n cm/s (50 -> 0.50 m/s), capped at 0.60; unknown number = 0.30 m/s."""
    if 5 <= int(value) <= 100:
        return min(0.60, int(value) / 100.0)
    return 0.30
