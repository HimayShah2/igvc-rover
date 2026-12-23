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
    'stop':   (1,      0.8,    1.2,     1.8,      0.5,        10.0),   # = the field-proven pole fusion (2026-12-19): 1 confident read + pole
    'red':    (2,      0.8,    1.0,     2.5,      0.35,       20.0),   # cooldown applies after a hold that ended by its time limit
    'amber':  (4,      1.0,    1.0,     2.5,      0.35,       15.0),   # 4 reads: a single false amber blob no longer halts (field 2026-12-19)
    'green':  (2,      5.0,    0.5,     4.0,      0.35,       0.0),    # GREEN is read sparsely (small lamp): long window
    'speed':  (2,      0.8,    0.5,     2.5,      0.35,       0.0),
    'turn':   (3,      1.0,    0.5,     2.0,      0.35,       8.0),
    'parking': (3,     1.0,    0.5,     3.0,      0.35,       10.0),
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


def match_pole(obstacles, bearing_rad, lidar_x=0.0, camera_x=0.0, max_width_m=0.25, min_m=1.2, max_m=1.8, bearing_tol_rad=0.5):
    """Range (m, from base_link) of the LiDAR pole that carries the sign / signal seen on `bearing_rad`, or None.
    obstacles = /obstacle_list (x, y, radius) in the LiDAR frame (x forward, y left); lidar_x / camera_x = forward offsets from base_link.
    A pole is a small cluster (2 * radius <= max_width_m), its base_link range in [min_m, max_m], and its bearing SEEN FROM THE CAMERA
    within bearing_tol_rad of the read. Of several, the one closest in bearing wins."""
    best, best_diff = None, None
    for x, y, r in obstacles:
        if 2.0 * float(r) > max_width_m:
            continue
        px = float(x) + lidar_x
        rng = math.hypot(px, float(y))
        if not (min_m <= rng <= max_m):
            continue
        b = math.atan2(float(y), px - camera_x)
        diff = abs(math.atan2(math.sin(b - bearing_rad), math.cos(b - bearing_rad)))
        if diff <= bearing_tol_rad and (best_diff is None or diff < best_diff):
            best, best_diff = rng, diff
    return best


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
