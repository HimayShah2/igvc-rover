"""Fixed-pose grab driven by arm-pose waypoints (owner decisions 2026-12-23). Pure Python, no ROS.

The vision drive (FIND / APPROACH / SETTLE in task_state_machine_node) puts the object at the NOMINAL spot in front of the arm
(grasp_arm_x_m). Then the arm runs FIXED joint poses: computed ONCE from that nominal spot and the payload-area slot, no per-pick IK, no
camera while the arm moves (the arm often blocks the view). Each pose is a waypoint for the Mega; the Mega ramps between waypoints and
reports where the arm is (its estimate, /arm_feedback), so a stage ends when the estimate is at the pose and no longer moving.

Sequence per object: APPROACH (above and behind) -> PRE -> REACH -> CLOSE (grip check) -> LIFT -> TRANSIT -> HOLD_PRE -> PLACE ->
RELEASE -> RETREAT -> SWING -> STOW. Each object goes to its own slot of the payload area on the deck and is carried there to the end.
Grip check: grip current where a sensor is fitted (current >= grip_min_a or a Mega current-stall contact), else time (the close
dwell). Slip: while carrying (LIFT, TRANSIT, HOLD_PRE, PLACE) the current drops below slip_a for slip_ticks (sensor only).
A failed grip re-grips from PRE, at most regrip_max times (default 1); after that the pick FAILS.
A slip never opens the gripper in the air. In LIFT the arm goes back to the grasp pose closed (SET_BACK), opens there (SET_OPEN, so a
payload still held is set back on its pedestal) and re-grips from PRE (counts as a re-grip; none left = FAILED, gripper stays closed).
In TRANSIT, HOLD_PRE or PLACE the gripper stays closed and the sequence goes on to the place pose; if the current is still low when
PLACE ends, the run ends 'FAILED: payload lost' after STOW instead of 'DONE'.
"""
import math

from igvc_planning.grasp_plan import (ARM_BASE_X, ARM_RAMP_RAD_S, HOLDING_AREA, STOW, Stage, geo, gripper_segments, holding_on_deck, ik_solve,
                                      reach_poses, slew_path)

# Default payload-area slots, (x, y) of the payload centre in arm_base_link. With the ASSUMED link lengths (0.15 / 0.14 / 0.08 m) and
# the -60 deg gripper mount only two deck spots far enough apart for a 7 cm payload are reachable: left (the old holding area) and the
# mirror spot on the right (tests/test_arm_waypoint_grasp.py checks the reach). Re-check with the real rod lengths.
# 2026-12-23 (owner: rim): the rim's outer wall stands on the deck edge (|y| 0.2175..0.2225 m), so the old (0.02, 0.19) slot put the 7 cm
# payload edge (0.225) into the wall; (0.04, 0.17) keeps 1.5 cm to the wall, is reachable and clears the rim by about 2 cm.
DEFAULT_SLOTS = ((0.04, 0.17), (0.04, -0.17))
# Payload-area rim (robot_geometry.yaml deck_rim_*, ASSUMED owner-planned rim), boxes (x0, x1, y0, y1, z0, z1) in arm_base_link.
RIM_ON = bool(geo('deck_rim_enabled', True))
RIM_H, RIM_T, RIM_HF = geo('deck_rim_height', 0.03), geo('deck_rim_thickness', 0.005), geo('deck_rim_front_height', 0.015)
RIM_X0, RIM_X1, RIM_YI = geo('deck_rim_x_min', 0.255), geo('deck_rim_x_max', 0.375), geo('deck_rim_y_inner', 0.11)
DECK_HALF_W = geo('chassis_width', 0.45) / 2.0


def rim_boxes():
    if not RIM_ON:
        return []
    out = []
    x0, x1 = RIM_X0 - ARM_BASE_X, RIM_X1 - ARM_BASE_X
    for s in (1.0, -1.0):
        ys = sorted((s * (DECK_HALF_W - RIM_T), s * DECK_HALF_W))
        out.append((x0, x1, ys[0], ys[1], 0.0, RIM_H))
        yc = sorted((s * RIM_YI, s * DECK_HALF_W))
        out.append((x0, x0 + RIM_T, yc[0], yc[1], 0.0, RIM_H))
        out.append((x1 - RIM_T, x1, yc[0], yc[1], 0.0, RIM_HF))       # front lip: lower, keeps the camera's sight line
    return out


def _point_box(p, b):
    dx = max(b[0] - p[0], 0.0, p[0] - b[1])
    dy = max(b[2] - p[1], 0.0, p[1] - b[3])
    dz = max(b[4] - p[2], 0.0, p[2] - b[5])
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def rim_clearance(q, boxes=None, steps=20):
    """Smallest gap (m) between the arm / gripper capsules (grasp_plan.gripper_segments) and the rim boxes. 9.9 = no rim."""
    boxes = rim_boxes() if boxes is None else boxes
    best = 9.9
    for p0, p1, r in gripper_segments(q):
        for k in range(steps + 1):
            t = k / steps
            p = [p0[i] + t * (p1[i] - p0[i]) for i in range(3)]
            for b in boxes:
                best = min(best, _point_box(p, b) - r)
    return best


def path_rim_clearance(qs):
    """Smallest rim gap along the slewed carry and place path (lift -> transit -> hold_pre -> place -> retreat -> swing)."""
    transit = [qs['hold_pre'][0]] + list(qs['lift'][1:])
    swing = [0.0] + list(qs['retreat'][1:])
    seq = [qs['lift'], transit, qs['hold_pre'], qs['place'], qs['retreat'], swing]
    best = 9.9
    for a, b in zip(seq, seq[1:]):
        for q in slew_path(a, b):
            best = min(best, rim_clearance(q))
    return best
CARRY_STAGES = ('LIFT', 'TRANSIT', 'HOLD_PRE', 'PLACE')


def slots_from_flat(flat):
    """[x0, y0, x1, y1, ...] -> ((x0, y0), (x1, y1), ...); an empty or odd list gives DEFAULT_SLOTS."""
    vals = [float(v) for v in (flat or [])]
    if len(vals) < 2 or len(vals) % 2:
        return DEFAULT_SLOTS
    return tuple((vals[i], vals[i + 1]) for i in range(0, len(vals), 2))


def nominal_target(grasp_arm_x_m, payload_base_z_m, object_height_m, arm_base_z):
    """Payload centre (x, y, z) in arm_base_link where the vision drive leaves the object: straight ahead at grasp_arm_x_m."""
    return float(grasp_arm_x_m), 0.0, float(payload_base_z_m) + 0.5 * float(object_height_m) - float(arm_base_z)


def fixed_poses(target, slot_xy, grasp_dz=0.04, pre_dz=0.10, lift_dz=0.15, phi=-1.1, holding=None):
    """Joint poses (dict name -> [q1..q4]) for one object and one slot, or (None, name) when a pose is out of reach."""
    hold = dict(HOLDING_AREA if holding is None else holding)
    hold['x'], hold['y'] = float(slot_xy[0]), float(slot_xy[1])
    qs = {}
    for name, (x, y, z, ph) in reach_poses(target, grasp_dz=grasp_dz, pre_dz=pre_dz, lift_dz=lift_dz, phi=phi, holding=hold).items():
        q = ik_solve(x, y, z, ph)
        if q is None:
            return None, name
        qs[name] = [float(v) for v in q]
    if RIM_ON and path_rim_clearance(qs) < 0.005:
        return None, 'rim'
    return qs, ''


def usable_slots(target, slots, **kw):
    """Slots whose whole place sequence is reachable and lies on the deck, in order."""
    out = []
    for s in slots:
        qs, _ = fixed_poses(target, s, **kw)
        fits = not RIM_ON or abs(s[1]) + HOLDING_AREA['radius_m'] <= DECK_HALF_W - RIM_T - 0.005   # payload clear of the rim's outer wall
        if qs is not None and holding_on_deck(s[0], s[1]) and fits:
            out.append(tuple(s))
    return out


def ramp_ticks(q_from, q_to, tick_s=0.1):
    """Ticks the Mega ramp needs between two poses (ARM_RAMP_RAD_S per joint)."""
    t = max(abs(b - a) / r for a, b, r in zip(q_from, q_to, ARM_RAMP_RAD_S))
    return int(math.ceil(t / tick_s))


def waypoint_stages(q, close_dwell=8, margin_ticks=40):
    """Stage list over the fixed poses. Timeouts = the ramp time from the previous pose plus a margin (a frozen or lost Mega link)."""
    h1 = q['hold_pre'][0]
    transit = [h1] + list(q['lift'][1:])
    swing = [0.0] + list(q['retreat'][1:])
    plan = [('APPROACH', q['pre_back'], False, 3), ('PRE', q['pre'], False, 3), ('REACH', q['grasp'], False, 10),
            ('CLOSE', q['grasp'], True, close_dwell), ('LIFT', q['lift'], True, 3), ('TRANSIT', transit, True, 3),
            ('HOLD_PRE', q['hold_pre'], True, 3), ('PLACE', q['place'], True, 5), ('RELEASE', q['place'], False, 8),
            ('RETREAT', q['retreat'], False, 3), ('SWING', swing, False, 3), ('STOW', list(STOW), True, 5)]
    out, prev = [], list(STOW)
    for name, pose, close, dwell in plan:
        st = Stage(name, pose, close, dwell=dwell, timeout=ramp_ticks(prev, pose) + dwell + margin_ticks + (40 if close else 0),
                   check='grip' if name == 'CLOSE' else None)
        out.append(st)
        prev = pose
    return out


class Feedback:
    """The /arm_feedback fields the runner needs (built from the ROS message or by a test)."""

    def __init__(self, q, grip_closed=False, grip_a=float('nan'), current_valid=False, grip_contact=False, moving=False,
                 estimate_valid=True, frozen=False):
        self.q, self.grip_closed, self.grip_a = list(q), bool(grip_closed), float(grip_a)
        self.current_valid, self.grip_contact, self.moving = bool(current_valid), bool(grip_contact), bool(moving)
        self.estimate_valid, self.frozen = bool(estimate_valid), bool(frozen)

    @classmethod
    def from_msg(cls, m):
        return cls(list(m.joint_positions[:4]), m.gripper_state, m.grip_current, getattr(m, 'current_valid', not math.isnan(m.grip_current)),
                   getattr(m, 'grip_contact', False), getattr(m, 'moving', False), getattr(m, 'estimate_valid', False), getattr(m, 'frozen', False))


class WaypointGraspRunner:
    """Steps the fixed-pose stages at the node tick (10 Hz). step(fb) -> (cmd_q, cmd_close, status, stage_name), status 'RUNNING',
    'DONE' or 'FAILED: <reason>' (same contract as grasp_plan.ReachRunner)."""

    def __init__(self, stages, grip_min_a=0.30, slip_a=0.15, slip_ticks=5, regrip_max=1, tol_rad=0.06):
        self.stages, self.grip_min_a, self.slip_a, self.slip_ticks = list(stages), float(grip_min_a), float(slip_a), int(slip_ticks)
        self.regrip_max, self.tol = int(regrip_max), float(tol_rad)
        self.i, self.ticks, self.ok_ticks, self.low_ticks, self.regrips, self.status = 0, 0, 0, 0, 0, 'RUNNING'
        self.grip_mode = ''        # 'current' or 'time', set at the CLOSE check
        self.events = []           # log lines (re-grip, slip, grip mode)
        self.detour = []           # SET_BACK / SET_OPEN after a slip in LIFT, then back to PRE
        self.slip_stage = ''       # first carry stage past LIFT with a slip
        self.lost = False          # the grip was still empty when PLACE ended

    @property
    def stage(self):
        if self.detour:
            return self.detour[0]
        return self.stages[min(self.i, len(self.stages) - 1)]

    def _index(self, name):
        return next(k for k, s in enumerate(self.stages) if s.name == name)

    def _regrip(self, why):
        if self.regrips >= self.regrip_max:
            self.status = f'FAILED: {why} (re-grips used: {self.regrips} of {self.regrip_max})'
            return
        self.regrips += 1
        self.events.append(f'{why}: re-grip {self.regrips} of {self.regrip_max} (open, back to PRE)')
        self.i, self.ticks, self.ok_ticks, self.low_ticks = self._index('PRE'), 0, 0, 0

    def _set_back(self, why):
        """Slip in LIFT: return to the grasp pose with the gripper closed, open there, then re-grip from PRE."""
        if self.regrips >= self.regrip_max:
            self.status = f'FAILED: {why} (re-grips used: {self.regrips} of {self.regrip_max})'
            return
        self.regrips += 1
        self.events.append(f'{why}: re-grip {self.regrips} of {self.regrip_max} (set back closed, open at the grasp pose, then PRE)')
        grasp, lift, release = (self.stages[self._index(n)] for n in ('REACH', 'LIFT', 'RELEASE'))
        self.detour = [Stage('SET_BACK', grasp.q, True, dwell=3, timeout=lift.timeout),
                       Stage('SET_OPEN', grasp.q, False, dwell=release.dwell, timeout=release.timeout)]
        self.ticks = self.ok_ticks = self.low_ticks = 0

    def step(self, fb):
        st = self.stage
        if self.status != 'RUNNING':
            return st.q, st.close, self.status, st.name
        if not fb.frozen:
            self.ticks += 1                   # a frozen arm (E-stop, link lost) does not count against the stage timeout
        if st.name in CARRY_STAGES and fb.current_valid:
            self.low_ticks = self.low_ticks + 1 if fb.grip_a < self.slip_a else 0
            if self.low_ticks >= self.slip_ticks:
                why = f'slip in {st.name} (grip current {fb.grip_a:.2f} A < {self.slip_a:.2f} A)'
                if st.name == 'LIFT':
                    self._set_back(why)
                    return self.stage.q, self.stage.close, self.status, self.stage.name
                if not self.slip_stage:
                    self.slip_stage = st.name
                    self.events.append(f'{why}: keeping the gripper closed, continuing to the place pose')
        err = max(abs(float(a) - float(b)) for a, b in zip(fb.q, st.q))
        settled = err <= self.tol and not (fb.estimate_valid and fb.moving)
        self.ok_ticks = self.ok_ticks + 1 if settled else 0
        if self.ok_ticks >= st.dwell:
            if st.check == 'grip':
                if fb.current_valid:
                    self.grip_mode = 'current'
                    good = fb.grip_closed and (fb.grip_a >= self.grip_min_a or fb.grip_contact)
                else:
                    self.grip_mode = 'time'      # no sensor: the close dwell has passed and the Mega reports the gripper held
                    good = fb.grip_closed or not fb.estimate_valid
                if not good:
                    self._regrip(f'grip check failed (current {fb.grip_a:.2f} A, held {fb.grip_closed})')
                    return self.stage.q, self.stage.close, self.status, self.stage.name
            if st.name == 'PLACE' and self.low_ticks >= min(self.slip_ticks, st.dwell):    # before RELEASE opens
                self.lost = True
                self.events.append('grip still empty at the place pose: payload lost')
            if self.detour:
                self.detour.pop(0)
                if not self.detour:
                    self.i = self._index('PRE')
            else:
                self.i += 1
            self.ticks = self.ok_ticks = self.low_ticks = 0
            if self.i >= len(self.stages):
                self.i = len(self.stages) - 1
                self.status = f"FAILED: payload lost in {self.slip_stage or 'PLACE'}" if self.lost else 'DONE'
        elif self.ticks >= st.timeout and not fb.frozen:
            self.status = f'FAILED: arm not at {st.name} in {st.timeout / 10.0:.1f} s (joint error {err:.2f} rad)'
        return self.stage.q, self.stage.close, self.status, self.stage.name


def area_full(secured, n_slots):
    """True when every payload-area slot holds an object."""
    return int(secured) >= int(n_slots)
