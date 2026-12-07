"""Innovation gate for LiDAR landmark fixes. Pure logic, no ROS.

A single match can alias onto the wrong landmark (2026-12-07, PoC maps 3 and 6: a 2.2 m and a 0.9 m jump while the
estimate was right, pose error 1.6-1.9 m for the rest of the run). The gate decides per fix:
  * delta small (<= max_jump_m): accept, apply as before.
  * delta big: accept only after confirm_k consecutive fixes agree within confirm_tol_m (a real re-localisation
    repeats; an alias moves from scan to scan). Then apply it in steps of at most max_step_m per fix. While the
    steps run (trust_s), a fix is accepted if it matches the remaining offset within confirm_tol_m.
The heading is never touched: only x, y offsets pass through here.
"""
import math


class FixGate:
    def __init__(self, max_jump_m=0.35, confirm_k=3, confirm_tol_m=0.25, confirm_window_s=6.0, max_step_m=0.25, trust_s=8.0):
        self.max_jump = float(max_jump_m)
        self.k = max(1, int(confirm_k))
        self.tol = float(confirm_tol_m)
        self.window = float(confirm_window_s)
        self.max_step = float(max_step_m)
        self.trust = float(trust_s)
        self.pending = []            # [(t, dx, dy)] big fixes that agree so far
        self.expected = None         # (dx, dy) still to apply after a confirmed big fix
        self.expected_until = -1e9
        self.n_ok = 0
        self.n_rejected = 0

    @staticmethod
    def _norm(v):
        return math.hypot(v[0], v[1])

    def reset(self):
        self.pending = []
        self.expected = None

    def evaluate(self, now, delta, gain=1.0):
        """delta (dx, dy) = full measured offset. Returns (accept, (ax, ay) to apply, reason)."""
        d = (float(delta[0]), float(delta[1]))
        if self.expected is not None and now <= self.expected_until:
            if self._norm((d[0] - self.expected[0], d[1] - self.expected[1])) <= max(self.tol, self.max_jump):
                return True, self._step(d, gain), 'continuing a confirmed re-localisation'
            self.expected = None                      # the measurement left the confirmed track: forget it
        elif self.expected is not None:
            self.expected = None
        if self._norm(d) <= self.max_jump:
            self.pending = []
            self.n_ok += 1
            return True, (d[0] * gain, d[1] * gain), 'small fix'
        self.pending = [p for p in self.pending if now - p[0] <= self.window]
        if self.pending and self._norm((d[0] - self.pending[-1][1], d[1] - self.pending[-1][2])) > self.tol:
            self.pending = []                          # not the same offset as the last big fix: start over
        self.pending.append((now, d[0], d[1]))
        if len(self.pending) < self.k:
            self.n_rejected += 1
            return False, (0.0, 0.0), (f'jump {self._norm(d):.2f} m > {self.max_jump} m: unconfirmed '
                                       f'({len(self.pending)}/{self.k} agreeing fixes)')
        mx = sum(p[1] for p in self.pending) / len(self.pending)
        my = sum(p[2] for p in self.pending) / len(self.pending)
        self.pending = []
        self.n_ok += 1
        a = self._step((mx, my), gain)
        self.expected = (mx - a[0], my - a[1])
        self.expected_until = now + self.trust
        return True, a, f'confirmed {self.k} agreeing fixes, offset ({mx:+.2f}, {my:+.2f}) applied in steps'

    def _step(self, d, gain):
        a = (d[0] * gain, d[1] * gain)
        n = self._norm(a)
        if n > self.max_step:
            a = (a[0] * self.max_step / n, a[1] * self.max_step / n)
        if self.expected is not None:
            self.expected = (d[0] - a[0], d[1] - a[1])
        return a
