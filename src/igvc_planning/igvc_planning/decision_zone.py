"""Smart decision zone: route choice from QR code, AprilTag or sign board (pure, no rclpy). Block 3, 2026-12-23.

Priority (owner): QR code > AprilTag > sign board (ARROW_LEFT / ARROW_RIGHT turn signs of the Block 1 detector).
Every source read is voted per source: a source is CONFIRMED when its last `confirm[source]` reads all give the same side. The decision:
  * a confirmed QR decides at once;
  * a confirmed AprilTag or sign decides only after `grace_s` with no confirmed higher-priority source (a QR may still be read);
  * a higher-priority confirmed source always wins a disagreement;
  * nothing confirmed after the zone timeout: the fallback side (state machine parameter).
Gating: zone only. The reads count while the rover is in (or within qr_route_radius_m of) the decision zone waypoint, where it stops;
no pole check here because a QR / AprilTag board may stand on a box (the Block 1 pole rule stays for traffic signs outside the zone).
"""
from dataclasses import dataclass, field

QR, APRILTAG, SIGN = 'QR', 'APRILTAG', 'SIGN'
PRIORITY = (QR, APRILTAG, SIGN)


def parse_tag_routes(spec):
    """'1:LEFT,2:RIGHT,3:STRAIGHT' -> {1: 'LEFT', 2: 'RIGHT', 3: 'STRAIGHT'} (bad items skipped)."""
    out = {}
    for item in str(spec).replace(';', ',').split(','):
        if ':' not in item:
            continue
        k, v = item.split(':', 1)
        v = v.strip().upper()
        if k.strip().isdigit() and v in ('LEFT', 'RIGHT', 'STRAIGHT'):
            out[int(k.strip())] = v
    return out


def apriltag_id(tag):
    """'APRILTAG_7' -> 7, else None."""
    t = str(tag).strip().upper()
    if t.startswith('APRILTAG_') and t[9:].isdigit():
        return int(t[9:])
    return None


def sign_side(tag):
    t = str(tag).strip().upper()
    if 'ARROW' in t:
        if 'LEFT' in t:
            return 'LEFT'
        if 'RIGHT' in t:
            return 'RIGHT'
        if 'STRAIGHT' in t or 'AHEAD' in t:
            return 'STRAIGHT'
    return None


@dataclass
class DecisionVoter:
    confirm: dict = field(default_factory=lambda: {QR: 2, APRILTAG: 3, SIGN: 3})
    grace_s: float = 3.0
    reads: dict = field(default_factory=lambda: {QR: [], APRILTAG: [], SIGN: []})
    confirmed_at: dict = field(default_factory=dict)     # source -> (side, time s)
    log: list = field(default_factory=list)              # (time, source, side, raw)

    def add(self, source, side, t_s, raw=''):
        """One read of `source` giving `side` (None = unreadable / ambiguous, it breaks the run of equal reads)."""
        self.log.append((t_s, source, side, raw))
        r = self.reads[source]
        r.append(side)
        n = int(self.confirm.get(source, 2))
        if side is not None and len(r) >= n and all(s == side for s in r[-n:]):
            prev = self.confirmed_at.get(source)
            if prev is None or prev[0] != side:
                self.confirmed_at[source] = (side, t_s)
        elif source in self.confirmed_at and side is not None and side != self.confirmed_at[source][0]:
            del self.confirmed_at[source]                # the source now says something else: not confirmed until it is consistent again

    def decide(self, t_s):
        """(side, source) once decided, else (None, None)."""
        for i, src in enumerate(PRIORITY):
            if src not in self.confirmed_at:
                continue
            side, t_c = self.confirmed_at[src]
            if i == 0 or t_s - t_c >= self.grace_s:
                return side, src
            return None, None                            # a lower-priority result waits for its grace time
        return None, None
