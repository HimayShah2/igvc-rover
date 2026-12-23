"""Python mirror of the Mega arm ramp, waypoint queue and position estimate (firmware/mega_controller/include/arm_ramp.h).

Same integer fixed point (1e-4 rad, remainder carried), same waypoint and gripper rules, so simulated_mega_bridge ramps exactly like
the Mega (the old sim ramped 1.5 rad/s, the Mega 2.0 rad/s). tests/test_arm_ramp.py checks this class against the C++ header,
step by step. Pure Python, no ROS. Defaults come from robot_geometry.yaml (arm_ramp_rad_s, arm_servo_*, gripper_*).
"""
import math
import struct

N_JOINTS = 4
QUEUE_LEN = 3
G_OPENING, G_OPEN, G_CLOSING, G_DWELL, G_HELD = range(5)

F_MOVING, F_FROZEN_LINK, F_FROZEN_ESTOP, F_GRIP_CONTACT, F_GRIP_HELD, F_CURRENT_VALID, F_QUEUE_OVERFLOW, F_CONFIG_RX = (
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80)


def f32(x):
    return struct.unpack('<f', struct.pack('<f', float(x)))[0]


def to_q4(rad):
    """float32 rad -> 1e-4 rad, as arm::toQ4 (float32 multiply, round half away from zero, truncate)."""
    import numpy as np
    s = np.float32(f32(rad)) * np.float32(10000.0)
    s = s + np.float32(0.5) if s >= 0 else s - np.float32(0.5)
    return int(math.trunc(float(s)))


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def defaults_from_geometry(geo):
    """Constructor keyword arguments from a geometry getter geo(name, default) (the robot_geometry.yaml values)."""
    names = ('waist', 'shoulder', 'elbow', 'wrist')
    dmin = (-1.57, -0.78, -2.09, -1.57)
    dmax = (1.57, 1.57, 0.52, 1.57)
    lo = [int(round(geo(f'arm_{n}_min', d) * 1e4)) for n, d in zip(names, dmin)]
    hi = [int(round(geo(f'arm_{n}_max', d) * 1e4)) for n, d in zip(names, dmax)]
    stow = [int(round(math.radians(a) * 1e4)) for a in geo('arm_stow_deg', [0.0, 75.0, -110.0, 35.0])]
    if int(geo('arm_dof', 3)) == 3:
        stow[3] = int(round(geo('arm_wrist_fixed', -1.0472) * 1e4))
    return dict(start_q4=stow, lo=lo, hi=hi,
                rates=[int(round(r * 1000)) for r in geo('arm_ramp_rad_s', [1.2, 1.0, 1.0, 1.0])],
                grip_rate=int(geo('gripper_rate_us_s', 1200)), backoff=int(geo('gripper_backoff_us', 60)),
                stall_ca=int(round(geo('gripper_stall_a', 0.6) * 20)), dwell_10ms=int(round(geo('gripper_dwell_ms', 300) / 10)),
                open_us=int(geo('gripper_open_us', 1000)), close_us=int(geo('gripper_close_us', 2200)))


class Ramp:
    def __init__(self, start_q4, lo, hi, rates, grip_rate, backoff, stall_ca, dwell_10ms, open_us, close_us):
        self.lo, self.hi = list(lo), list(hi)
        self.rates, self.grip_rate, self.backoff, self.stall_ca, self.dwell_10ms = list(rates), int(grip_rate), int(backoff), int(stall_ca), int(dwell_10ms)
        self.open_us, self.close_us = int(open_us), int(close_us)
        self.pos = [clamp(int(q), self.lo[i], self.hi[i]) for i, q in enumerate(start_q4)]
        self.rem = [0] * N_JOINTS
        self.active = (tuple(self.pos), 1)
        sg = 1 if self.close_us >= self.open_us else -1
        self.grip_us = self.close_us - sg * self.backoff
        self.grip_phase = G_HELD
        self.grip_rem = self.grip_ms = self.stall_ms = 0
        self.active_done, self.pending, self.wp_seq = True, [], 0
        self.grip_contact = self.overflow = self.config_rx = False
        self.frozen = False
        self.last_rx = self.active

    # ------------------------------------------------------------------ inputs
    def configure(self, payload13):
        r = list(struct.unpack('<4H', payload13[0:8]))
        gr, = struct.unpack('<H', payload13[8:10])
        if any(not (50 <= v <= 6000) for v in r) or not (100 <= gr <= 10000):
            return False
        self.rates, self.grip_rate = r, gr
        self.backoff, self.stall_ca, self.dwell_10ms = payload13[10], payload13[11], payload13[12]
        self.config_rx = True
        return True

    def command(self, q_rad, close):
        if self.frozen:
            return False
        w = (tuple(clamp(to_q4(q), self.lo[i], self.hi[i]) for i, q in enumerate(q_rad)), 1 if close else 0)
        if w == self.last_rx:
            return False
        self.last_rx = w
        if self.active_done and not self.pending:
            self._activate(w)
            return True
        if len(self.pending) < QUEUE_LEN:
            self.pending.append(w)
            return True
        self.pending[-1] = w
        self.overflow = True
        return True

    def set_frozen(self, f):
        if f and not self.frozen:
            self.active = (tuple(self.pos), 1 if self.grip_phase >= G_CLOSING else 0)
            self.rem = [0] * N_JOINTS
            self.active_done, self.pending = True, []
            self.last_rx = (self.active[0], 2)
        self.frozen = bool(f)

    # ------------------------------------------------------------------ time
    def step(self, dt_ms, grip_ca=-1):
        dt_ms = min(int(dt_ms), 100)
        if not self.frozen:
            tq = self.active[0]
            for i in range(N_JOINTS):
                d = tq[i] - self.pos[i]
                if d == 0:
                    self.rem[i] = 0
                    continue
                num = self.rates[i] * dt_ms + self.rem[i]
                st, self.rem[i] = num // 100, num % 100        # non-negative: // and % agree with C unsigned division
                if d > 0:
                    self.pos[i] = self.pos[i] + st if d > st else tq[i]
                else:
                    self.pos[i] = self.pos[i] - st if -d > st else tq[i]
                if self.pos[i] == tq[i]:
                    self.rem[i] = 0
        self._step_gripper(dt_ms, int(grip_ca))
        if not self.frozen and not self.active_done and tuple(self.pos) == self.active[0] and self._grip_settled():
            self.active_done = True
            self.wp_seq = (self.wp_seq + 1) % 256
        if not self.frozen and self.active_done and self.pending:
            self._activate(self.pending.pop(0))

    # ------------------------------------------------------------------ outputs
    def joints_rad(self):
        return [f32(p * f32(1e-4)) for p in self.pos]

    def grip_closed_state(self):
        return self.grip_phase == G_HELD

    def grip_fraction(self):
        """0 = fully open pulse, 1 = fully closed pulse (the sim maps it onto the finger angle)."""
        span = self.close_us - self.open_us
        return clamp((self.grip_us - self.open_us) / span, 0.0, 1.0) if span else 0.0

    def moving(self):
        return not self.active_done

    def duration_s(self, q_from, q_to):
        """Ramp time (s) from one pose to another: the Pi-side stage timeout scale."""
        return max(abs(to_q4(b) - to_q4(a)) / (r * 10.0) for a, b, r in zip(q_from, q_to, self.rates))

    # ------------------------------------------------------------------ internals
    def _grip_settled(self):
        return self.grip_phase == G_HELD if self.active[1] else self.grip_phase == G_OPEN

    def _activate(self, w):
        self.active, self.active_done = w, False
        self.rem = [0] * N_JOINTS
        if w[1] and self.grip_phase in (G_OPENING, G_OPEN):
            self.grip_phase, self.grip_contact, self.grip_rem, self.stall_ms, self.grip_ms = G_CLOSING, False, 0, 0, 0
        elif not w[1] and self.grip_phase >= G_CLOSING:
            self.grip_phase, self.grip_contact, self.grip_rem = G_OPENING, False, 0

    def _step_gripper(self, dt_ms, grip_ca):
        sg = 1 if self.close_us >= self.open_us else -1
        dwell_ms = self.dwell_10ms * 10
        if self.grip_phase == G_DWELL:
            self.grip_ms = (self.grip_ms + dt_ms) & 0xFFFF
            if self.grip_ms >= dwell_ms:
                self.grip_us -= sg * self.backoff
                self.grip_phase = G_HELD
            return
        if self.frozen or self.grip_phase not in (G_CLOSING, G_OPENING):
            return
        goal = self.close_us if self.grip_phase == G_CLOSING else self.open_us
        num = self.grip_rate * dt_ms + self.grip_rem
        st, self.grip_rem = num // 1000, num % 1000
        d = goal - self.grip_us
        if d > 0:
            self.grip_us = self.grip_us + st if d > st else goal
        elif d < 0:
            self.grip_us = self.grip_us - st if -d > st else goal
        if self.grip_phase == G_CLOSING:
            self.stall_ms = (self.stall_ms + dt_ms) & 0xFFFF if (grip_ca >= 0 and grip_ca >= self.stall_ca) else 0
            if grip_ca >= 0 and self.stall_ms >= dwell_ms:
                self.grip_contact = True
                self.grip_us -= sg * self.backoff
                self.grip_phase = G_HELD
            elif self.grip_us == goal:
                self.grip_phase, self.grip_ms = G_DWELL, 0
        elif self.grip_us == goal:
            self.grip_phase = G_OPEN

    def state_line(self):
        """Same fields as host_protocol 'arm' step output."""
        return (f'{self.pos[0]} {self.pos[1]} {self.pos[2]} {self.pos[3]} {self.grip_us} {self.grip_phase} {1 if self.active_done else 0} '
                f'{self.wp_seq} {len(self.pending)} {1 if self.grip_contact else 0} {1 if self.overflow else 0}')
