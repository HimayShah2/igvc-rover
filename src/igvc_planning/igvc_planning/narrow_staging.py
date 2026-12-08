"""Staging before a narrow surface (bridge + ramp): turn and centre on FLAT ground, never on the ramp.

Pure Python, no ROS. Frames: odom (world), REP 103: x forward, y left, yaw + = left.

Why (poc-final bench r3, maps 1 and 4): the rover reached the bridge with a 120 deg heading error, turned on the spot at the ramp foot and
climbed 0.3-0.5 m off the bridge line (pose error 0.4-0.6 m, no LiDAR landmark fix on the real rover). On the ramp it cannot turn, so it hit
the curb end. Here the rover first drives to a staging point on the bridge axis, turns to the axis there, stands still and measures the
opening (LiDAR curb ends / ramp edges, `narrow_centre.measure_offset`), re-aligns sideways with a small S-move while still on flat ground,
and only then hands over to the narrow line tracker. A guard hit or a bad state inside the zone sends it back to the staging point.

stage_geometry : zone rectangle + rover position -> axis, entry point, staging point
NarrowStaging  : the state machine. update() returns Out(v, w, goal): goal is set while the normal planner should drive to a point.

States: idle -> goto -> turn -> measure -> (align_turn -> align_drive -> align_back -> measure)* -> ready
        ready -> retreat (guard hit / bad state in the zone) -> turn -> measure -> ...   after max_retries: hold
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stage_geometry(zone, rx, ry, dist_before=1.2):
    """zone = (x0, y0, x1, y1). Axis = the long axis through the centre line; the entry edge is the one on the rover's side.
    Returns (ux, uy, entry_x, entry_y, stage_x, stage_y): u points from the entry into the zone."""
    x0, y0, x1, y1 = zone
    cx, cy = 0.5 * (x0 + x1), 0.5 * (y0 + y1)
    if (x1 - x0) >= (y1 - y0):
        sgn = 1.0 if rx <= cx else -1.0
        ux, uy = sgn, 0.0
        ex, ey = (x0 if sgn > 0 else x1), cy
    else:
        sgn = 1.0 if ry <= cy else -1.0
        ux, uy = 0.0, sgn
        ex, ey = cx, (y0 if sgn > 0 else y1)
    return ux, uy, ex, ey, ex - dist_before * ux, ey - dist_before * uy


@dataclass
class Out:
    v: float = 0.0
    w: float = 0.0
    goal: Optional[Tuple[float, float]] = None     # drive here with the normal planner (v, w are then ignored)
    own: bool = True                               # False: the staging does not own the command (idle / ready)


class NarrowStaging:
    def __init__(self, dist_before=1.2, tol_m=0.06, measure_s=1.0, measure_timeout_s=4.0, max_tries=3, max_retries=2,
                 goto_tol_m=0.2, turn_tol_deg=4.0, align_v=0.1, align_max_fwd_m=0.6, retreat_max_m=3.0, hold_s=15.0,
                 bad_yaw_deg=25.0, bad_cross_m=0.22, retreat_v=0.12, turn_timeout_s=15.0, goto_timeout_s=90.0):
        self.dist_before, self.tol_m, self.measure_s, self.measure_timeout_s = dist_before, tol_m, measure_s, measure_timeout_s
        self.max_tries, self.max_retries, self.goto_tol_m, self.turn_tol = max_tries, max_retries, goto_tol_m, math.radians(turn_tol_deg)
        self.align_v, self.align_max_fwd_m, self.retreat_max_m, self.hold_s = align_v, align_max_fwd_m, retreat_max_m, hold_s
        self.bad_yaw, self.bad_cross, self.retreat_v, self.turn_timeout_s = math.radians(bad_yaw_deg), bad_cross_m, retreat_v, turn_timeout_s
        self.goto_timeout_s = goto_timeout_s
        self.reset()

    def reset(self):
        self.state = 'idle'
        self.zone = None
        self.geo = None
        self.t_state = 0.0
        self.samples = []
        self.tries = 0
        self.retries = 0
        self.shift = None            # measured lateral shift of the map line (m, + = left of the axis direction); None = not measured
        self.fwd_start = None
        self.lat_target = 0.0
        self.align_dir = 0.0
        self.last_msg = ''
        self.measured_ok = False

    # ---- helpers
    def _set(self, st, now, msg=''):
        self.state, self.t_state = st, now
        self.last_msg = f'narrow staging: {st}' + (f' ({msg})' if msg else '')

    def coords(self, rx, ry):
        """(along, lat): along = metres past the staging point toward the bridge, lat = + left of the axis through the zone centre."""
        ux, uy, ex, ey, sx, sy = self.geo
        return (rx - sx) * ux + (ry - sy) * uy, -(rx - ex) * uy + (ry - ey) * ux

    def begin(self, zone, rx, ry, now):
        """Start a staging for `zone` (rover outside, before it)."""
        self.reset()
        self.zone = zone
        self.geo = stage_geometry(zone, rx, ry, self.dist_before)
        self._set('goto', now)

    def retreat(self, now, why):
        """Guard hit / bad state: go back to the staging point. Returns False when the retries are used up (then 'hold')."""
        if self.state in ('retreat', 'hold'):
            return self.state == 'retreat'
        self.retries += 1
        self.fwd_start = None
        if self.retries > self.max_retries:
            self._set('hold', now, f'{why}: {self.max_retries} retries used up')
            return False
        self.tries = 0
        self.samples = []
        self.shift = None
        self._set('retreat', now, f'{why}, retry {self.retries}/{self.max_retries}')
        return True

    def bad_state(self, yaw_err, lat_meas_err):
        """True inside the zone when the heading or the lateral error is too big to cross (the ramp cannot correct it)."""
        return abs(yaw_err) > self.bad_yaw or abs(lat_meas_err) > self.bad_cross

    def axis_yaw(self):
        return math.atan2(self.geo[1], self.geo[0])

    # ---- main step
    def update(self, now, rx, ry, yaw, moff, in_zone, rear_ok=True):
        """moff = measured centre offset left of the rover (m) or None. in_zone = rover within 0.2 m of the zone.
        Returns Out. own=False in 'idle' and 'ready' (the narrow line tracker drives)."""
        st = self.state
        if st in ('idle', 'ready'):
            return Out(own=False)
        along, lat = self.coords(rx, ry)
        yerr = wrap(yaw - self.axis_yaw())
        if st == 'hold':
            if now - self.t_state > self.hold_s:
                self.retries = 0
                self.tries = 0
                self.samples = []
                self._set('turn', now, 'hold over: one more round')
            return Out(0.0, 0.0)
        if st == 'goto':
            if in_zone:
                return self._to_retreat(now, 'inside the zone before staging')
            if math.hypot(rx - self.geo[4], ry - self.geo[5]) < self.goto_tol_m or now - self.t_state > self.goto_timeout_s:
                self._set('turn', now, 'at the staging point' if now - self.t_state <= self.goto_timeout_s else 'goto timed out: turning here')
                return Out(0.0, 0.0)
            elif along > 0.3 and abs(yerr) < math.radians(40.0):
                self._set('retreat', now, 'past the staging point, facing the bridge: reverse straight')
                return Out(0.0, 0.0)
            return Out(goal=(self.geo[4], self.geo[5]))
        if st == 'retreat':
            if along <= 0.1 or not rear_ok or now - self.t_state > self.retreat_max_m / self.retreat_v + 3.0:
                self._set('turn', now, 'at the staging point' if along <= 0.1 else 'retreat ended early')
                return Out(0.0, 0.0)
            return Out(-self.retreat_v, 0.0)
        if st == 'turn':
            if abs(yerr) < self.turn_tol or now - self.t_state > self.turn_timeout_s:
                self.samples = []
                self._set('measure', now, f'yaw error {math.degrees(yerr):+.1f} deg')
                return Out(0.0, 0.0)
            return Out(0.0, -math.copysign(max(0.25, min(0.8, 1.5 * abs(yerr))), yerr))
        if st == 'measure':
            if moff is not None:
                self.samples.append(moff)
            waited = now - self.t_state
            if waited < self.measure_s:
                return Out(0.0, 0.0)
            if len(self.samples) >= 3:
                s = sorted(self.samples)
                m = s[len(s) // 2]
                self.measured_ok = True
                self.shift = lat + m        # lateral position of the measured centre relative to the axis (+ = left)
                if abs(m) <= self.tol_m:
                    self._set('ready', now, f'measured offset {m:+.2f} m within {self.tol_m:.2f}')
                    return Out(0.0, 0.0, own=False)
                if self.tries >= self.max_tries:
                    self._set('ready', now, f'offset {m:+.2f} m after {self.tries} re-aligns: going on')
                    return Out(0.0, 0.0, own=False)
                self.tries += 1
                self.lat_target = lat + m
                self.align_dir = math.copysign(1.0, m)
                self.fwd_start = (rx, ry)
                self._set('align_turn', now, f'offset {m:+.2f} m, try {self.tries}/{self.max_tries}')
                return Out(0.0, 0.0)
            if waited > self.measure_timeout_s:
                # nothing measured (the real scan may not see the edges): drive on the map line, bounded, never hold forever
                self.measured_ok = False
                self.shift = None
                self._set('ready', now, 'no measurement: map line')
                return Out(0.0, 0.0, own=False)
            return Out(0.0, 0.0)
        # S-move: turn toward the measured centre, drive until the lateral position matches, turn back, measure again
        beta = math.radians(30.0)
        if st == 'align_turn':
            want = self.align_dir * beta
            e = wrap(want - yerr)
            if abs(e) < math.radians(4.0) or now - self.t_state > self.turn_timeout_s:
                self._set('align_drive', now)
                return Out(0.0, 0.0)
            return Out(0.0, math.copysign(max(0.25, min(0.8, 1.5 * abs(e))), e))
        if st == 'align_drive':
            fx = math.hypot(rx - self.fwd_start[0], ry - self.fwd_start[1])
            if abs(lat - self.lat_target) < 0.03 or fx >= self.align_max_fwd_m or along > 0.5 or now - self.t_state > 12.0:
                self._set('align_back', now, f'lateral {lat:+.2f} target {self.lat_target:+.2f}')
                return Out(0.0, 0.0)
            return Out(self.align_v, 0.0)
        if st == 'align_back':
            if abs(yerr) < self.turn_tol or now - self.t_state > self.turn_timeout_s:
                self.samples = []
                self._set('measure', now)
                return Out(0.0, 0.0)
            return Out(0.0, -math.copysign(max(0.25, min(0.8, 1.5 * abs(yerr))), yerr))
        return Out(own=False)

    def _to_retreat(self, now, why):
        self.retreat(now, why)
        return Out(0.0, 0.0)
