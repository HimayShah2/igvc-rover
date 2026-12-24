"""One-shot payload pick-and-place planning (pure functions and small classes, no ROS).

Used by task_state_machine_node (PAYLOAD_GRASP). Parts:
  * payload track: the payload position kept in the odom frame from /payload_target samples, each weighted by its range accuracy,
    so a later occlusion by the arm (or the payload leaving the image) does not lose it;
  * approach controller: one continuous move that puts the payload at the wanted distance ahead of the arm base;
  * IK mirror and gravity torque of the 4-joint arm (the closed form of arm_ik_solver_node; the sim URDF is 4-DOF, the real arm 3-DOF, used for planning checks and tests);
  * the HOLDING AREA on the deck and the pose list pre-grasp -> grasp -> lift -> hold -> release -> reset;
  * ReachRunner: steps through the pose list on /arm_feedback and reports a real failure (grip current, stalled arm).

ASSUMED (no holding area exists in rover.urdf.xacro): HOLDING_AREA below. Every number marked ASSUMED must be confirmed on the
real rover. The arm waist is limited to +-1.57 rad, so the arm can only reach points with x >= 0 in arm_base_link: a place
literally BEHIND the arm base is not reachable. The holding area is therefore beside the arm base, on the left deck edge.
"""
import collections
import math

try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default

# Geometry numbers come from src/igvc_description/config/robot_geometry.yaml (the default is used only without that file).
ARM_BASE_X = geo('arm_base_x', 0.275)     # arm_base_link in base_link
ARM_BASE_Z = geo('arm_base_z', 0.35)      # = deck top
LINKS = (geo('arm_upper_arm_length', 0.15), geo('arm_forearm_length', 0.14), geo('arm_wrist_to_grasp', 0.08))   # upper arm, forearm, wrist to grasp centre
H0 = round(geo('arm_waist_z', 0.04) + geo('arm_shoulder_z', 0.08), 9)   # shoulder above arm_base_link (0.12)
JOINT_MIN = (geo('arm_waist_min', -1.57), geo('arm_shoulder_min', -0.78), geo('arm_elbow_min', -2.09), geo('arm_wrist_min', -1.57))
JOINT_MAX = (geo('arm_waist_max', 1.57), geo('arm_shoulder_max', 1.57), geo('arm_elbow_max', 0.52), geo('arm_wrist_max', 1.57))
SERVO_LIMIT_NM = geo('servo_effort_nm', 1.52)   # RKI-1248 at 6 V, same number as the URDF joint effort
G = 9.81
DECK_HALF_WIDTH = geo('chassis_width', 0.45) / 2      # 0.225
DECK_FRONT_X = geo('chassis_length', 0.75) / 2        # 0.375
ARM_DOF = int(geo('arm_dof', 3))                  # 3 = real arm: waist, shoulder, elbow (+ gripper servo); 4 = old model with a wrist
WRIST_FIXED = geo('arm_wrist_fixed', -1.0472)        # rad: fixed gripper angle on the forearm end (3-DOF), ASSUMED
STOW = tuple(math.radians(a) for a in geo('arm_stow_deg', [0.0, 75.0, -110.0, 35.0]))   # arm_manipulator_node POSTURE_HOME
if ARM_DOF == 3:
    STOW = STOW[:3] + (WRIST_FIXED,)             # no wrist servo: the wrist slot always carries the fixed mount angle

# ASSUMED holding area, arm_base_link frame (x forward, y left, z up; z = 0 is the deck top). The payload centre goes here.
# x >= 0 is forced by the waist limit. y = 0.16 is the largest r the elbow limit allows at this pitch, with a few cm to the deck edge
# (the closing fingers push the payload about 3 cm outward along the arm, measured in simulation).
HOLDING_AREA = {'x': geo('holding_x', 0.02), 'y': geo('holding_y', 0.19), 'phi': geo('holding_phi', -1.4),
                'clear_m': geo('holding_clear_m', 0.008), 'radius_m': geo('payload_radius', 0.035), 'height_m': geo('payload_height', 0.12)}


# ------------------------------------------------------------------------------------------------- frames
def rover_to_world(rover, p):
    """rover = (x, y, yaw) of base_link in odom; p = (x, y) in base_link."""
    c, s = math.cos(rover[2]), math.sin(rover[2])
    return rover[0] + c * p[0] - s * p[1], rover[1] + s * p[0] + c * p[1]


def world_to_rover(rover, w):
    c, s = math.cos(rover[2]), math.sin(rover[2])
    dx, dy = w[0] - rover[0], w[1] - rover[1]
    return c * dx + s * dy, -s * dx + c * dy


def arm_to_world(rover, p, arm_base_x=ARM_BASE_X):
    return rover_to_world(rover, (p[0] + arm_base_x, p[1]))


def world_to_arm(rover, w, arm_base_x=ARM_BASE_X):
    x, y = world_to_rover(rover, w)
    return x - arm_base_x, y


# ------------------------------------------------------------------------------------------------- payload track
def range_sigma_m(depth_m, fx, dz_m, px=1.0):
    """1-sigma range error of the camera's ground-plane ranging: one image row of the payload's bottom edge. dz_m = camera height
    above the surface the payload stands on (sim: 0.07 m, so the error grows as depth^2: 0.25 m at 2.5 m, 0.02 m at 0.7 m)."""
    return min(1.0, max(0.01, px * depth_m * depth_m / max(dz_m * fx, 1e-6)))


class PayloadTrack:
    """Payload position in the odom frame. Each sample is an information matrix aligned with its line of sight (large error along
    the line of sight, small across it), so far samples fix the bearing and close samples fix the range. Samples further than
    `gate` sigmas from the running estimate are ignored; `reset_after` such samples in a row start a new estimate (payload moved)."""

    def __init__(self, window=60, gate=4.0, reset_after=6):
        self.samples = collections.deque(maxlen=window)
        self.gate, self.reset_after, self.outliers = float(gate), int(reset_after), 0
        self.last_t = None

    def clear(self):
        self.samples.clear()
        self.outliers, self.last_t = 0, None

    @staticmethod
    def _info(los, s_r, s_l):
        ux, uy = los
        ir, il = 1.0 / (s_r * s_r), 1.0 / (s_l * s_l)
        # u u^T / s_r^2 + v v^T / s_l^2 with v = (-uy, ux)
        return (ux * ux * ir + uy * uy * il, ux * uy * (ir - il), uy * uy * ir + ux * ux * il)

    def add(self, t, world_xy, cam_world_xy, s_r, s_l):
        """Returns True when the sample was used."""
        dx, dy = world_xy[0] - cam_world_xy[0], world_xy[1] - cam_world_xy[1]
        n = math.hypot(dx, dy)
        los = (dx / n, dy / n) if n > 1e-6 else (1.0, 0.0)
        est = self.estimate()
        if est is not None and len(self.samples) >= 3:
            ex, ey = world_xy[0] - est[0], world_xy[1] - est[1]
            along = ex * los[0] + ey * los[1]
            across = -ex * los[1] + ey * los[0]
            if abs(along) > self.gate * math.hypot(s_r, self.sigma()) or abs(across) > self.gate * math.hypot(s_l, self.sigma()) + 0.03:
                self.outliers += 1
                if self.outliers >= self.reset_after:
                    self.clear()
                else:
                    return False
        self.outliers = 0
        self.samples.append((self._info(los, s_r, s_l), (float(world_xy[0]), float(world_xy[1]))))
        self.last_t = t
        return True

    def _solve(self):
        a = b = c = bx = by = 0.0
        for (ia, ib, ic), (px, py) in self.samples:
            a, b, c = a + ia, b + ib, c + ic
            bx += ia * px + ib * py
            by += ib * px + ic * py
        det = a * c - b * b
        return a, b, c, bx, by, det

    def estimate(self):
        if not self.samples:
            return None
        a, b, c, bx, by, det = self._solve()
        if det < 1e-12:
            return None
        return (c * bx - b * by) / det, (a * by - b * bx) / det

    def sigma(self):
        """Rough 1-sigma of the estimate (m): the larger axis of the covariance."""
        if not self.samples:
            return 9.9
        a, b, c, _, _, det = self._solve()
        if det < 1e-12:
            return 9.9
        tr = (a + c) / det                      # trace of the inverse = sum of the variances
        d2 = math.sqrt(max(0.0, (a - c) ** 2 + 4 * b * b)) / det
        return math.sqrt(max(0.0, 0.5 * (tr + d2)))

    @property
    def count(self):
        return len(self.samples)


# ------------------------------------------------------------------------------------------------- approach
def approach_command(target_arm_xy, want_x, v_max=0.12, v_min=0.03, w_max=0.25, k_w=1.5, turn_gate=0.20,
                     x_lo=-0.012, x_hi=0.012, y_tol=0.03, arm_base_x=ARM_BASE_X):
    """One continuous move toward the payload. target_arm_xy: payload (x, y) in arm_base_link. want_x: wanted payload distance ahead of
    the arm base. Returns (v, w, done). Turns on the spot while the bearing from the rover centre is > turn_gate, then drives with
    heading correction and slows down for the last centimetres. done when the distance error (x - want_x) is within [x_lo, x_hi]
    and |y| <= y_tol. Too close (error below x_lo - 0.02) backs up slowly."""
    tx, ty = target_arm_xy
    ex = tx - want_x
    bearing = math.atan2(ty, tx + arm_base_x)
    if x_lo <= ex <= x_hi and abs(ty) <= y_tol:
        return 0.0, 0.0, True
    w = max(-w_max, min(w_max, k_w * bearing))
    if abs(bearing) > turn_gate:
        if abs(w) < 0.08:
            w = math.copysign(0.08, bearing)
        return 0.0, w, False
    if ex < x_lo:
        return (-0.04 if ex < x_lo - 0.02 else 0.0), w, False
    if ex <= x_hi:                                   # in the distance window, still off sideways: turn only
        return 0.0, w, False
    v = max(v_min, min(v_max, 0.8 * ex)) * (1.0 - min(1.0, abs(bearing) / turn_gate) * 0.7)
    return v, w, False


# ------------------------------------------------------------------------------------------------- arm model
def ik_solve(x, y, z, phi, links=LINKS, h0=H0, jmin=JOINT_MIN, jmax=JOINT_MAX, dof=None, wrist_fixed=None):
    """Closed form of arm_ik_solver_node (same equations). Returns [q1..q4] or None (unreachable / outside the joint limits).

    dof 4: the old wrist model, the grasp centre reaches (x, y, z) at pitch phi.
    dof 3 (the real arm): no wrist servo, the gripper is fixed at wrist_fixed on the forearm, so the forearm + gripper is ONE rigid
    link from the elbow to the grasp centre. Only the position (x, y, z) is solved; of the two elbow solutions inside the joint
    limits the one whose resulting pitch (q2 + q3 + wrist_fixed) is closest to `phi` is returned (phi is a preference). q4 =
    wrist_fixed."""
    dof = ARM_DOF if dof is None else dof
    l1, l2, l3 = links
    q1 = math.atan2(y, x)
    if dof == 3:
        w0 = WRIST_FIXED if wrist_fixed is None else wrist_fixed
        ex, ey = l2 + l3 * math.cos(w0), l3 * math.sin(w0)         # elbow -> grasp centre in the forearm frame
        le, de = math.hypot(ex, ey), math.atan2(ey, ex)
        r, zz = math.hypot(x, y), z - h0
        d = (r * r + zz * zz - l1 * l1 - le * le) / (2.0 * l1 * le)
        if abs(d) > 1.0:
            return None
        best = None
        for sgn in (-1.0, 1.0):                                    # elbow down first (the old convention), then elbow up
            s3 = sgn * math.sqrt(max(0.0, 1.0 - d * d))
            q3v = math.atan2(s3, d)                                # angle of the virtual elbow -> grasp link
            q2 = math.atan2(zz, r) - math.atan2(le * s3, l1 + le * d)
            q3 = q3v - de
            q = [math.atan2(math.sin(v), math.cos(v)) for v in (q1, q2, q3)] + [w0]
            if any(not (jmin[i] - 1e-3 <= q[i] <= jmax[i] + 1e-3) for i in range(3)):
                continue
            err = abs(math.atan2(math.sin(q[1] + q[2] + w0 - phi), math.cos(q[1] + q[2] + w0 - phi)))
            if best is None or err < best[0]:
                best = (err, q)
        return None if best is None else best[1]
    rw = math.hypot(x, y) - l3 * math.cos(phi)
    zw = (z - h0) - l3 * math.sin(phi)
    d = (rw * rw + zw * zw - l1 * l1 - l2 * l2) / (2.0 * l1 * l2)
    if abs(d) > 1.0:
        return None
    s3 = -math.sqrt(max(0.0, 1.0 - d * d))
    q3 = math.atan2(s3, d)
    q2 = math.atan2(zw, rw) - math.atan2(l2 * s3, l1 + l2 * d)
    q4 = phi - q2 - q3
    q = [math.atan2(math.sin(v), math.cos(v)) for v in (q1, q2, q3, q4)]
    if any(not (jmin[i] - 1e-3 <= q[i] <= jmax[i] + 1e-3) for i in range(4)):
        return None
    return q


def grasp_pitch(q):
    """Gripper pitch (rad, + = up) of joint vector q: shoulder + elbow + wrist slot (the fixed mount angle on the 3-DOF arm)."""
    return q[1] + q[2] + q[3]


def arm_planar(q, links=LINKS, h0=H0):
    """Joint positions in the arm plane as (radius, height above arm_base_link): shoulder, elbow, wrist, grasp centre."""
    _, q2, q3, q4 = q
    pts = [(0.0, h0)]
    for length, ang in zip(links, (q2, q2 + q3, q2 + q3 + q4)):
        pts.append((pts[-1][0] + length * math.cos(ang), pts[-1][1] + length * math.sin(ang)))
    return pts


def gravity_torques(q, payload_kg=0.0, links=LINKS, h0=H0):
    """Static gravity torque (N m) at the shoulder, elbow and wrist joints. Link masses and centres from rover.urdf.xacro:
    upper arm 0.12 kg at 0.075 m, forearm 0.10 kg at 0.07 m, gripper body 0.12 kg at 0.025 m, 3 fingers 0.045 kg at 0.08 m
    (all measured along the link from its joint), payload at the grasp centre."""
    sh, el, wr, tip = arm_planar(q, links, h0)
    _, q2, q3, q4 = q
    e1, e2, e3 = q2, q2 + q3, q2 + q3 + q4
    com_up = (sh[0] + 0.075 * math.cos(e1), 0.0)
    com_fo = (el[0] + 0.07 * math.cos(e2), 0.0)
    com_gr = (wr[0] + 0.025 * math.cos(e3), 0.0)
    com_fi = (wr[0] + 0.08 * math.cos(e3), 0.0)
    pay = (tip[0], 0.0)
    # (mass, horizontal position) of everything beyond each joint
    beyond_sh = [(0.12, com_up[0]), (0.10, com_fo[0]), (0.12, com_gr[0]), (0.045, com_fi[0]), (payload_kg, pay[0])]
    beyond_el = beyond_sh[1:]
    beyond_wr = beyond_sh[2:]
    return tuple(abs(G * sum(m * (x - j[0]) for m, x in b))
                 for b, j in ((beyond_sh, sh), (beyond_el, el), (beyond_wr, wr)))


# ------------------------------------------------------------------------------------------------- holding area
def holding_pose(grasp_dz, holding=None):
    """Gripper target (x, y, z, phi) in arm_base_link that puts the held payload on the holding area. The payload hangs grasp_dz
    below the grasp centre (it was gripped grasp_dz above its centre), so the gripper goes grasp_dz above the payload centre."""
    a = dict(HOLDING_AREA if holding is None else holding)
    cz = a['clear_m'] + 0.5 * a['height_m']
    return a['x'], a['y'], cz + grasp_dz, a['phi']


def holding_on_deck(x, y, radius=HOLDING_AREA['radius_m'], arm_base_x=ARM_BASE_X):
    """True when a payload of this radius centred at (x, y) in arm_base_link lies wholly on the deck (chassis top)."""
    return (x + arm_base_x + radius <= DECK_FRONT_X and abs(y) + radius <= DECK_HALF_WIDTH
            and math.hypot(x, y) - radius >= 0.06)         # clear of the arm base cylinder (0.05 m)


def reach_poses(target, grasp_dz=0.04, pre_dz=0.14, pre_dx=0.0, lift_dz=0.15, phi=-1.1, hold_up_dz=0.06, retreat_dz=0.08, holding=None):
    """Gripper poses (x, y, z, phi) in arm_base_link for the whole pick, carry and place, from the payload target (x, y, z)."""
    tx, ty, tz = target
    hx, hy, hz, hphi = holding_pose(grasp_dz, holding)
    return collections.OrderedDict([
        ('pre_back', (tx - 0.04, ty, tz + 0.18, phi)),     # above and behind: the wrist swings down here, clear of the payload
        ('pre', (tx + pre_dx, ty, tz + pre_dz, phi)),
        ('grasp', (tx, ty, tz + grasp_dz, phi)),
        ('lift', (tx, ty, tz + lift_dz, phi)),
        ('hold_pre', (hx, hy, hz + hold_up_dz, hphi)),
        ('place', (hx, hy, hz, hphi)),
        ('retreat', (hx, hy, hz + retreat_dz, hphi)),
    ])


class Stage:
    def __init__(self, name, q, close, dwell=5, timeout=150, check=None):
        self.name, self.q, self.close, self.dwell, self.timeout, self.check = name, list(q), bool(close), int(dwell), int(timeout), check


def build_stages(q):
    """q: dict name -> [q1..q4] for 'pre_back', 'pre', 'grasp', 'lift', 'hold_pre', 'place', 'retreat'. Order: above-and-behind, pre-grasp, reach, close, lift, carry to the holding
    area (waist first, at lift height), lower, release, straight up (open gripper, clear of the payload), swing the waist back to 0
    with the arm still up (it moves away from the payload, never over it), then fold to the reset (stow) pose in front."""
    h1 = q['hold_pre'][0]
    transit = [h1] + list(q['lift'][1:])
    swing = [0.0] + list(q['retreat'][1:])
    return [
        Stage('APPROACH', q['pre_back'], False), Stage('PRE', q['pre'], False), Stage('REACH', q['grasp'], False, dwell=10),
        Stage('CLOSE', q['grasp'], True, dwell=25, check='grip'), Stage('LIFT', q['lift'], True, dwell=8),
        Stage('TRANSIT', transit, True, dwell=5), Stage('HOLD_PRE', q['hold_pre'], True, dwell=5),
        Stage('PLACE', q['place'], True, dwell=10), Stage('RELEASE', q['place'], False, dwell=15),
        Stage('RETREAT', q['retreat'], False, dwell=5), Stage('SWING', swing, False, dwell=5),
        Stage('STOW', STOW, True, dwell=10),
    ]


class ReachRunner:
    """Steps the stage list at the node tick (10 Hz). step(fb_q, grip_closed, grip_a) returns (cmd_q, cmd_close, status, stage_name).
    A stage ends when every joint is within tol_rad of its target for `dwell` ticks. status: 'RUNNING', 'DONE', or
    'FAILED: <reason>' (stalled arm = a stage not converged within its timeout; grip = no grip current after the close dwell).
    A real failure is the only reason to stop the sequence."""

    def __init__(self, stages, grip_min_a=0.3, tol_rad=0.06):
        self.stages, self.grip_min_a, self.tol = list(stages), float(grip_min_a), float(tol_rad)
        self.i, self.ticks, self.ok_ticks, self.status = 0, 0, 0, 'RUNNING'

    @property
    def stage(self):
        return self.stages[min(self.i, len(self.stages) - 1)]

    def step(self, fb_q, grip_closed, grip_a):
        st = self.stage
        if self.status != 'RUNNING':
            return st.q, st.close, self.status, st.name
        self.ticks += 1
        err = max(abs(float(a) - float(b)) for a, b in zip(fb_q, st.q))
        self.ok_ticks = self.ok_ticks + 1 if err <= self.tol else 0
        if self.ok_ticks >= st.dwell:
            if st.check == 'grip' and not (grip_closed and grip_a >= self.grip_min_a):
                self.status = f'FAILED: grip current {grip_a:.2f} A below {self.grip_min_a:.2f} A after closing'
            else:
                self.i += 1
                self.ticks = self.ok_ticks = 0
                if self.i >= len(self.stages):
                    self.i = len(self.stages) - 1
                    self.status = 'DONE'
        elif self.ticks >= st.timeout:
            self.status = f'FAILED: arm stalled in {st.name} (joint error {err:.2f} rad)'
        return self.stage.q, self.stage.close, self.status, self.stage.name


def payload_gone(vis_state, t_since_seen_s, limit_s):
    """Occluded versus gone. With the payload unseen for limit_s: 'occluded' and 'out_of_view' (predicted from the arm mask and the
    image bounds) keep the world-fixed target; only a predicted-visible payload that is not detected means it is gone."""
    return vis_state == 'visible' and t_since_seen_s > limit_s


# ------------------------------------------------------------------------------------------------- collision check on the slewed path
def gripper_segments(q, links=LINKS, h0=H0):
    """Arm in arm_base_link as (p0, p1, radius) capsules: upper arm, forearm, gripper (wrist to 0.115 m = fingertips, ring radius 0.045)."""
    pts = arm_planar(q, links, h0)
    ang = q[1] + q[2] + q[3]
    tip_r = pts[2][0] + 0.115 * math.cos(ang)
    tip_z = pts[2][1] + 0.115 * math.sin(ang)
    c, s = math.cos(q[0]), math.sin(q[0])

    def w(rz):
        return (rz[0] * c, rz[0] * s, rz[1])
    return [(w(pts[0]), w(pts[1]), 0.02), (w(pts[1]), w(pts[2]), 0.02), (w(pts[2]), w((tip_r, tip_z)), 0.045)]


def clearance_to_cylinder(q, axis_xy, z_lo, z_hi, radius, steps=12):
    """Smallest gap (m) between the arm capsules and a vertical cylinder (a payload standing on a surface). Negative = overlap."""
    best = 9.0
    for p0, p1, rad in gripper_segments(q):
        for k in range(steps + 1):
            t = k / steps
            x, y, z = (p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1]), p0[2] + t * (p1[2] - p0[2]))
            radial = math.hypot(x - axis_xy[0], y - axis_xy[1]) - radius
            dz = max(z_lo - z, z - z_hi, 0.0)
            d = math.hypot(max(radial, 0.0), dz) if radial > 0.0 or dz > 0.0 else max(radial, -min(z - z_lo, z_hi - z))
            best = min(best, d - rad)
    return best


ARM_RAMP_RAD_S = tuple(geo('arm_ramp_rad_s', [1.2, 1.0, 1.0, 1.0]))   # the Mega ramp (and the sim mirror): rad/s per joint


def slew_path(q_from, q_to, step=None):
    """Joint angles every 0.1 s when each joint moves at its Mega ramp rate (ARM_RAMP_RAD_S x 0.1 s per tick, or `step` rad for every
    joint) toward its target."""
    steps = [0.1 * r for r in ARM_RAMP_RAD_S] if step is None else [float(step)] * 4
    q = list(q_from)
    out = [list(q)]
    for _ in range(400):
        if max(abs(a - b) for a, b in zip(q, q_to)) < 1e-6:
            break
        q = [b if abs(b - a) <= st else a + math.copysign(st, b - a) for a, b, st in zip(q, q_to, steps)]
        out.append(list(q))
    return out


# ------------------------------------------------------------------------------------------------- several payloads (pick all)
def on_rover_deck(arm_xy, margin_m=0.03, arm_base_x=ARM_BASE_X):
    """True when a /payload_target position (x, y in arm_base_link) lies on the rover's own deck or holding area footprint (chassis
    top, grown by margin_m). Such a target is an object already placed, not a payload on a pedestal."""
    bx = arm_xy[0] + arm_base_x
    return abs(bx) <= DECK_FRONT_X + margin_m and abs(arm_xy[1]) <= DECK_HALF_WIDTH + margin_m


class PickLedger:
    """Objects the pick-all loop has already tried, in the odom frame (one entry per attempt, secured or not). A new target is
    refused when it lies within reject_radius_m of an entry: a failed object is never tried twice at the same position, and a
    stale detection of a picked object is ignored. No slots: every object goes to the same holding-area place pose."""

    def __init__(self, reject_radius_m=0.10, max_count=4):
        self.reject_radius_m, self.max_count = float(reject_radius_m), int(max_count)
        self.entries = []          # (index, (x, y), ok, why)

    @property
    def count(self):
        return len(self.entries)

    @property
    def secured(self):
        return sum(1 for e in self.entries if e[2])

    def near(self, world_xy):
        return any(math.hypot(world_xy[0] - e[1][0], world_xy[1] - e[1][1]) <= self.reject_radius_m for e in self.entries)

    def gate(self, world_xy, arm_xy):
        """(ok, why) for a new /payload_target once at least one object has been tried."""
        if self.entries and on_rover_deck(arm_xy):
            return False, 'on the rover deck (an object already placed)'
        if self.near(world_xy):
            return False, 'at the position of an object already tried'
        return True, ''

    def add(self, world_xy, ok, why=''):
        """Records an attempt, returns its log line."""
        i = len(self.entries) + 1
        self.entries.append((i, (float(world_xy[0]), float(world_xy[1])), bool(ok), str(why)))
        res = 'secured' if ok else f'NOT secured ({why})'
        return f'Payload object {i}: odom ({world_xy[0]:.2f}, {world_xy[1]:.2f}) {res}'

    def may_try_more(self):
        return self.count < self.max_count

    def summary(self):
        return f'Payload objects: secured {self.secured} of {self.count} tried'


def wait_for_more(waited_s, wait_s):
    """After an object: 'WAIT' while looking for the next one, 'LEAVE' once no new payload was confirmed for wait_s seconds."""
    return 'LEAVE' if waited_s >= wait_s else 'WAIT'


def more_search_command(fwd_m, back_m, v=0.08):
    """Search for the next object after a pick: (Twist, backed_up). Reverse at v m/s until the rover is back_m behind where the
    search started (fwd_m = signed distance along the heading, negative = backed up), then stand."""
    from geometry_msgs.msg import Twist
    cmd = Twist()
    if fwd_m > -float(back_m):
        cmd.linear.x = -abs(float(v))
        return cmd, False
    return cmd, True


# ------------------------------------------------------------------------------------------------- approach side
# S4b 2026-12-02 (2 and 3 objects, measured with Gazebo truth): after pick 1 the EMPTY pedestal of that object stands 0.25..0.40 m beside the
# next object. The rover footprint (0.98 x 0.71 m, wheels at +-0.29..0.37 m) touches such a pedestal when it drives straight at the
# object, stops 0.07-0.2 m short, the wheel odometry keeps counting, /pose runs ahead, the state machine reads 'aligned' and the arm closes on
# air. The pedestals the rover has already picked from are known (PickLedger), so the side of the final approach is chosen so that the footprint
# stays clear of them.
FOOT_HALF_L = geo('footprint_length', 0.98) / 2.0
FOOT_HALF_W = geo('footprint_width', 0.71) / 2.0
PEDESTAL_R = 0.05                       # ASSUMED (sim payload pedestal radius); the real station is not known


def footprint_hits(rover, circle, margin=0.0):
    """True when the circle (x, y, r) in odom comes within `margin` of the rover footprint rectangle (rover = x, y, yaw of base_link)."""
    px, py = world_to_rover(rover, (circle[0], circle[1]))
    qx, qy = max(abs(px) - FOOT_HALF_L, 0.0), max(abs(py) - FOOT_HALF_W, 0.0)
    return math.hypot(qx, qy) < circle[2] + margin


def approach_pose(target_xy, theta, standoff, extra=0.0):
    """Rover pose (x, y, yaw) that has the target `standoff` m ahead of base_link on a straight line at heading theta (extra = further back)."""
    d = standoff + extra
    return target_xy[0] - d * math.cos(theta), target_xy[1] - d * math.sin(theta), theta


def approach_clear(target_xy, theta, keepouts, standoff, run_m=0.5, margin=0.03, own_m=0.12, step_m=0.05):
    """True when the straight final run (the last run_m m up to the standoff pose) at heading theta keeps the footprint away from every
    keep-out circle (x, y, r). A circle within own_m of the target is the target's own pedestal and is ignored (the payload sits on it)."""
    others = [c for c in keepouts if math.hypot(c[0] - target_xy[0], c[1] - target_xy[1]) > own_m]
    if not others:
        return True
    n = int(round(run_m / step_m))
    for k in range(n + 1):
        pose = approach_pose(target_xy, theta, standoff, extra=k * step_m)
        if any(footprint_hits(pose, c, margin) for c in others):
            return False
    return True


def lidar_to_world(rover, obstacles, lidar_x, ped_r=PEDESTAL_R, self_margin=0.0, max_r=0.11):
    """/obstacle_list clusters (x, y, radius in the lidar_link frame, radius incl. the node's 0.05 m pad) -> keep-out circles (x, y, r) in odom.
    A cluster whose centre lies inside the rover footprint (grown by self_margin) is the rover's own body and is dropped. The radius is
    the cluster radius without the pad, at least ped_r (a pedestal seen from one side has a centroid up to its radius off). A cluster wider
    than max_r is several objects merged and is dropped."""
    out = []
    for ox, oy, orad in obstacles:
        wx, wy = rover_to_world(rover, (ox + lidar_x, oy))
        px, py = world_to_rover(rover, (wx, wy))
        if abs(px) < FOOT_HALF_L + self_margin and abs(py) < FOOT_HALF_W + self_margin:
            continue
        if orad - 0.05 > max_r:
            continue                    # neighbouring pedestals merged into one blob (S4b: r 0.18-0.22 between two pedestals): its centre is nowhere
        out.append((wx, wy, max(ped_r, orad - 0.05)))
    return out


class ObstacleMemory:
    """Short memory of keep-out circles (odom) seen by the LiDAR, merged by position. The LiDAR has a partial field of view: a neighbour of
    the next object may be out of view the moment the approach side is chosen."""

    def __init__(self, hold_s=8.0, merge_m=0.10):
        self.hold_s, self.merge_m = float(hold_s), float(merge_m)
        self.items = []        # [t, x, y, r]

    def add(self, t, circles):
        self.items = [i for i in self.items if t - i[0] <= self.hold_s]
        for x, y, r in circles:
            for i in self.items:
                if math.hypot(i[1] - x, i[2] - y) <= self.merge_m:
                    i[0], i[1], i[2], i[3] = t, x, y, r
                    break
            else:
                self.items.append([t, x, y, r])

    def circles(self, t):
        return [(i[1], i[2], i[3]) for i in self.items if t - i[0] <= self.hold_s]

    def clear(self):
        self.items = []


def choose_approach(rover_xy, target_xy, keepouts, standoff, stage_m=0.55, step_rad=0.1, max_rad=math.pi, **kw):
    """Side of the final approach. Returns (theta, stage_xy): theta = heading of the final straight run, stage_xy = None when the straight
    line from where the rover stands is clear (the single-object case: nothing changes), else the staging point (stage_m behind the
    standoff pose, on the clear line) to drive to first. The clear heading closest to the direct bearing is taken. (theta, None) with
    stage_xy None and theta = the direct bearing also when no heading is clear (nothing better exists: the old behaviour)."""
    theta0 = math.atan2(target_xy[1] - rover_xy[1], target_xy[0] - rover_xy[0])
    if approach_clear(target_xy, theta0, keepouts, standoff, **kw):
        return theta0, None
    k = 1
    while k * step_rad <= max_rad + 1e-9:
        for sign in (1.0, -1.0):
            th = math.atan2(math.sin(theta0 + sign * k * step_rad), math.cos(theta0 + sign * k * step_rad))
            if approach_clear(target_xy, th, keepouts, standoff, **kw):
                sx, sy, _ = approach_pose(target_xy, th, standoff, extra=stage_m)
                return th, (sx, sy)
        k += 1
    return theta0, None


STAGE_TOL_M, STAGE_TOL_RAD = 0.25, 0.2     # arrival tolerance at the staging point
STAGE_RECHECK_MARGIN_M = 0.02              # margin of the check after the move: the larger planning margin is there for the arrival error


def at_stage_goal(rover, goal, tol_m=STAGE_TOL_M, tol_rad=STAGE_TOL_RAD):
    """rover = (x, y, yaw), goal = (x, y, theta)."""
    return (math.hypot(rover[0] - goal[0], rover[1] - goal[1]) < tol_m
            and abs(math.atan2(math.sin(goal[2] - rover[2]), math.cos(goal[2] - rover[2]))) < tol_rad)


def approach_plan(rover, target_xy, keepouts, standoff, stage_m=0.55, margin=0.06, staged=False, stage_left=True):
    """What to do before the final run at target_xy: ('go', None) drive straight at it, ('stage', (x, y, theta)) drive to the staging point
    first, ('blocked', None) the footprint would hit a keep-out circle and there is no staging move left (never drive then).
    staged: the rover has already moved to a staging point for this target."""
    use = min(margin, STAGE_RECHECK_MARGIN_M) if staged else margin
    theta, st = choose_approach((rover[0], rover[1]), target_xy, keepouts, standoff, stage_m=stage_m, margin=use)
    if st is not None and stage_left and not at_stage_goal(rover, (st[0], st[1], theta)):
        return 'stage', (st[0], st[1], theta)
    theta0 = math.atan2(target_xy[1] - rover[1], target_xy[0] - rover[0])
    return ('go' if approach_clear(target_xy, theta0, keepouts, standoff, margin=STAGE_RECHECK_MARGIN_M) else 'blocked'), None


class StageTarget:
    """The object a staging move was planned for (odom). Afterwards only payload samples near it may feed the payload track; samples of any
    other object are collected apart (.other), so that a different one is only taken deliberately, with its own approach planning."""

    def __init__(self, xy, gate_m=0.18):
        self.xy, self.gate_m = (float(xy[0]), float(xy[1])), float(gate_m)
        self.other = PayloadTrack()
        self.other_z = None

    def accepts(self, world_xy):
        return math.hypot(world_xy[0] - self.xy[0], world_xy[1] - self.xy[1]) <= self.gate_m

    def should_switch(self, planned_count, waited_s, wait_s, min_samples):
        """The planned object stayed unseen for wait_s while another one gave min_samples samples."""
        return planned_count == 0 and waited_s >= wait_s and self.other.count >= min_samples


class PoseHistory:
    """Short history of (t, x, y, yaw) from /pose. A camera sample is placed with the pose interpolated at the stamp of its image, not with the
    newest pose: the frame arrives about 0.3 s late (+0.035 m forward error at 0.12 m/s, up to 0.10 m sideways while turning)."""

    def __init__(self, span_s=2.0):
        self.span_s = float(span_s)
        self.items = collections.deque()

    def add(self, t, x, y, yaw):
        if self.items and t <= self.items[-1][0]:
            return
        self.items.append((float(t), float(x), float(y), float(yaw)))
        while len(self.items) > 1 and t - self.items[0][0] > self.span_s:
            self.items.popleft()

    def at(self, t):
        """(x, y, yaw) at time t. Nearest entry when t is after the newest one; None when empty or t is older than the history."""
        if not self.items:
            return None
        first, last = self.items[0], self.items[-1]
        if t < first[0] - 0.02:
            return None
        if t <= first[0]:
            return first[1:]
        if t >= last[0]:
            return last[1:]
        prev = first
        for cur in self.items:
            if cur[0] >= t:
                span = cur[0] - prev[0]
                f = 0.0 if span <= 1e-9 else (t - prev[0]) / span
                dyaw = math.atan2(math.sin(cur[3] - prev[3]), math.cos(cur[3] - prev[3]))
                return (prev[1] + f * (cur[1] - prev[1]), prev[2] + f * (cur[2] - prev[2]), prev[3] + f * dyaw)
            prev = cur
        return last[1:]


class YawRate:
    """Yaw rate (rad/s) of the rover from successive pose yaws, lightly smoothed. A camera sample taken while the rover turns is placed with the
    pose of the moment it ARRIVES, not of its frame: 0.25 s of delay at 0.25 rad/s and 0.8 m range is 0.05 m sideways, and the near samples carry
    the most weight (S4b 2 objects: the second pick missed by this much, the first never turns)."""

    def __init__(self, alpha=0.5):
        self.alpha, self.rate, self._last = float(alpha), 0.0, None

    def update(self, t, yaw):
        if self._last is not None and t > self._last[0]:
            d = math.atan2(math.sin(yaw - self._last[1]), math.cos(yaw - self._last[1])) / (t - self._last[0])
            self.rate = self.alpha * d + (1.0 - self.alpha) * self.rate
        self._last = (float(t), float(yaw))
        return self.rate

    def turning(self, limit_rps):
        return abs(self.rate) > float(limit_rps)
