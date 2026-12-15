"""Single-axis position fixes from known floor features (pure logic, no ROS).

The start pose is not known exactly, so the rover corrects ONE coordinate at a time when it crosses a feature whose place in the venue map is known:
  * zone-mat edge (tape line across the floor, seen by the bottom camera as `/zone_edge`): corrects the coordinate ACROSS the edge only;
  * ramp foot (IMU pitch rises as the front wheels climb): corrects the along-ramp coordinate.
The heading is never touched (the IMU is the only heading source). A fix is accepted only inside a gate around the current estimate.

checkpoint_id values on /checkpoint_correction (NEW, needs owner OK, CLAUDE.md section 3): 210 = zone edge, x only; 211 = zone edge, y only;
212 = ramp foot, x only; 213 = ramp foot, y only. For these ids `x` (or `y`) carries the corrected value of that axis; the other field is ignored.
"""
import math

import yaml

ID_EDGE_X, ID_EDGE_Y, ID_RAMP_X, ID_RAMP_Y = 210, 211, 212, 213
AXIS_OF_ID = {ID_EDGE_X: 'x', ID_EDGE_Y: 'y', ID_RAMP_X: 'x', ID_RAMP_Y: 'y'}


def load_fix_map(path):
    """Edges and ramp feet of the venue map, converted to the route frame (drawing coordinates minus `origin`).
    Returns dict(edges=[dict(name, axis, pos, lo, hi, max_off_deg)], ramps=[dict(name, axis, pos, lo, hi, travel)])."""
    with open(path) as f:
        d = yaml.safe_load(f) or {}
    ox, oy = (float(v) for v in d.get('origin', [0.0, 0.0]))
    off = {'x': ox, 'y': oy}
    other = {'x': oy, 'y': ox}
    edges, ramps = [], []
    for e in d.get('fix_edges', []) or []:
        a = str(e['axis'])
        edges.append(dict(name=str(e['name']), axis=a, pos=float(e['pos']) - off[a], lo=float(e['span'][0]) - other[a],
                          hi=float(e['span'][1]) - other[a], max_off_deg=float(e.get('max_off_deg', 25.0))))
    for r in d.get('ramp_feet', []) or []:
        a = str(r['axis'])
        ramps.append(dict(name=str(r['name']), axis=a, pos=float(r['pos']) - off[a], lo=float(r['span'][0]) - other[a],
                          hi=float(r['span'][1]) - other[a], travel=float(r['travel'])))
    return dict(edges=edges, ramps=ramps)


def edge_fix(pose, d_meas, edges, tape_w=0.05, gate_m=0.8, span_margin=0.4, ambiguity_m=0.3):
    """pose = (x, y, yaw) of the estimate at the image time; d_meas = ground distance ahead of base_link of the FAR side of the tape band (m).
    Returns None or dict(name, axis, value, delta, d_pred, d_meas) with value = the corrected coordinate of `axis`."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    d_c = d_meas - 0.5 * tape_w                      # tape centre line
    found = []
    for e in edges:
        comp, ortho = (c, s) if e['axis'] == 'x' else (s, c)
        if abs(comp) < math.cos(math.radians(e['max_off_deg'])):
            continue                                  # the edge is too oblique to the heading
        cur = x if e['axis'] == 'x' else y
        d_pred = (e['pos'] - cur) / comp
        if d_pred < -0.3:
            continue                                  # behind the rover
        lat = (y + d_pred * s) if e['axis'] == 'x' else (x + d_pred * c)
        if not (e['lo'] - span_margin <= lat <= e['hi'] + span_margin):
            continue                                  # the heading line does not hit this edge's tape
        found.append((abs(d_c - d_pred), e, d_pred, comp))
    found.sort(key=lambda t: t[0])
    if not found or found[0][0] > gate_m:
        return None
    if len(found) > 1 and found[1][0] - found[0][0] < ambiguity_m and found[1][0] <= gate_m:
        return None                                   # two edges explain the measurement: do not guess
    _, e, d_pred, comp = found[0]
    value = e['pos'] - d_c * comp
    cur = x if e['axis'] == 'x' else y
    return dict(name=e['name'], axis=e['axis'], value=value, delta=value - cur, d_pred=d_pred, d_meas=d_c)


def ramp_fix(pose, ramps, lead_m, gate_m=0.8, span_margin=0.5, max_off_deg=40.0):
    """Called once at the rising nose-up pitch edge. pose = (x, y, yaw). base_link sits `lead_m` behind the foot along the travel direction
    (front axle reaches the foot, then the pitch builds). Returns None or dict(name, axis, value, delta)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    best = None
    for r in ramps:
        comp, lat = (c, y) if r['axis'] == 'x' else (s, x)
        if comp * r['travel'] < math.cos(math.radians(max_off_deg)):
            continue                                  # not driving along the ramp in the foot's travel direction
        if not (r['lo'] - span_margin <= lat <= r['hi'] + span_margin):
            continue
        cur = x if r['axis'] == 'x' else y
        value = r['pos'] - r['travel'] * lead_m
        if abs(value - cur) > gate_m:
            continue
        if best is None or abs(value - cur) < abs(best['delta']):
            best = dict(name=r['name'], axis=r['axis'], value=value, delta=value - cur)
    return best


class PitchRise:
    """Rising edge of a sustained nose-up pitch after a flat stretch. update(t, nose_up_rad) -> True once per rise.
    Needs `flat_s` seconds below `off_rad`, then `hold_s` seconds above `on_rad` (a 30 mm block gives a short, small pitch: it does not pass)."""

    def __init__(self, on_deg=3.5, off_deg=1.5, flat_s=0.5, hold_s=0.15, rearm_s=4.0):
        self.on, self.off = math.radians(on_deg), math.radians(off_deg)
        self.flat_s, self.hold_s, self.rearm_s = flat_s, hold_s, rearm_s
        self.flat_since = None
        self.above_since = None
        self.armed = False
        self.last_fire = -1e9

    def update(self, t, nose_up):
        if nose_up < self.off:
            if self.flat_since is None:
                self.flat_since = t
            if t - self.flat_since >= self.flat_s:
                self.armed = True
            self.above_since = None
            return False
        self.flat_since = None
        if nose_up > self.on and self.armed:
            if self.above_since is None:
                self.above_since = t
            if t - self.above_since >= self.hold_s and t - self.last_fire >= self.rearm_s:
                self.armed = False
                self.last_fire = t
                return True
        elif nose_up <= self.on:
            self.above_since = None
        return False


def apply_axis_fix(x, y, checkpoint_id, msg_x, msg_y, gate_m=0.8):
    """Estimator side: returns (new_x, new_y, delta) or None when the id is not an axis fix. Raises ValueError when the delta passes the gate."""
    axis = AXIS_OF_ID.get(int(checkpoint_id))
    if axis is None:
        return None
    if axis == 'x':
        delta = float(msg_x) - x
        new = (float(msg_x), y)
    else:
        delta = float(msg_y) - y
        new = (x, float(msg_y))
    if abs(delta) > gate_m:
        raise ValueError(f'axis fix {checkpoint_id} of {delta:+.2f} m is outside the {gate_m} m gate')
    return new[0], new[1], delta
