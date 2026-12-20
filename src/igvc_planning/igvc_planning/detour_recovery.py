"""Pure helpers for the blocked-nose recovery of the normal planner. No ROS.

Fault (PoC bench r3, map 2, 2026-12-08): the rover stood nose to nose with a barrel in the lane centre (nose gap 0.12 m) for 330 s.
Every forward arc hits the barrel at that range, the short back-off aborted after 0.05 m (a forward arc became admissible
again after the first centimetres), and the lean side flipped left / right whenever the 14 s side commitment ran out.

reverse_needed       : how far to reverse straight to get the room to turn (limited by what is free behind).
nose_gap_ahead      : free distance between the front edge and the nearest point in the footprint strip.
RevCommit tick      : one reverse is driven to its distance, whatever the arc scoring says; ends on distance, time or a blocked rear.
side_commit_extend  : the committed side outlives its timer while the same obstacle still blocks (no flip-flop).
"""
import math

import numpy as np


def nose_gap_ahead(obs, half_l, half_w, pad=0.1):
    """Distance (m) from the front edge to the nearest obstacle point inside the footprint strip (|y| < half_w + pad). inf = none.
    obs: (n, 3+) base_link x, y, radius."""
    obs = np.asarray(obs, dtype=float).reshape(-1, 3) if np.size(obs) else np.zeros((0, 3))
    if not obs.shape[0]:
        return math.inf
    m = (obs[:, 0] > 0.0) & (np.abs(obs[:, 1]) < half_w + pad)
    if not bool(np.any(m)):
        return math.inf
    return max(0.0, float(obs[m, 0].min()) - half_l)


def reverse_needed(nose_gap, turn_clear, rear_free, max_rev, min_rev=0.15):
    """How far to reverse straight. -> (distance m, status).
    'not_needed': the nose gap already gives the turning room. 'no_room': less than min_rev is free behind (caller keeps its old logic).
    'ok': distance = the gap that is missing, cut to the free room behind and to max_rev (a cut distance is still >= min_rev)."""
    if nose_gap >= turn_clear:
        return 0.0, 'not_needed'
    want = min(turn_clear - nose_gap, max_rev)
    d = min(want, rear_free)
    if d < min_rev - 1e-9:
        return 0.0, 'no_room'
    return float(d), 'ok'


def rev_commit_tick(moved, dist, elapsed, t_max, rear_ok):
    """State of a running straight reverse. -> 'go' | 'done' | 'timeout' | 'rear_blocked'."""
    if moved >= dist - 0.02:
        return 'done'
    if not rear_ok:
        return 'rear_blocked'
    if elapsed > t_max:
        return 'timeout'
    return 'go'


def pref_value(name):
    """avoid_side_preference 'none' | 'left' | 'right' -> 0.0 / +1.0 / -1.0."""
    return {'left': 1.0, 'right': -1.0}.get(str(name).strip().lower(), 0.0)


def pref_side(pref, free_left, free_right, min_gap):
    """Owner 2026-12-19: try the LEFT side first. pref = +1 / -1 / 0. The preferred side when BOTH gaps are passable (>= min_gap =
    body width + 2 * margin); else None (the caller keeps its own rule: the wider gap, so the right is taken only when the left is too narrow)."""
    if pref == 0.0 or free_left < min_gap or free_right < min_gap:
        return None
    return pref


def tie_side(prev=0.0, away=0.0, centre=0.0):
    """Side (+1 left / -1 right) for an EXACT tie, with no hidden left default (owner 2026-12-20).
    Order: the previous choice (prev, +-1) -> the side nearer the lane centre (centre, +-1: the side whose free gap centre is nearer the
    lane centre, or away from an off-centre blocker) -> away (+-1, away from the blocker). Only when all three are 0 (a perfectly
    symmetric scene with no history) the result is +1.0: both sides are then physically identical."""
    for v in (prev, centre, away):
        if v:
            return 1.0 if v > 0.0 else -1.0
    return 1.0


def choose_side(free_left, free_right, tie=1.0, min_diff=0.1, pref=0.0, min_gap=0.0, prev=0.0):
    """+1 left / -1 right: the side with the larger legal gap (tape and obstacles counted by the caller). Within min_diff: tie.
    pref (+1 / -1) with min_gap: the preferred side when both gaps are at least min_gap (pref_side).
    prev (+-1, 0 = none): the previous choice; it wins an equal-gap tie over `tie` (owner 2026-12-20: keep the earlier choice, no flip-flop)."""
    ps = pref_side(pref, free_left, free_right, min_gap)
    if ps is not None:
        return ps
    if abs(free_left - free_right) > min_diff:
        return 1.0 if free_left > free_right else -1.0
    if pref != 0.0:
        return pref                                 # equal gaps: the owner's preferred side
    return tie_side(prev, away=tie if tie else 0.0)


class SideLock:
    """One side for one obstacle, held for a minimum time. get() returns the locked side while the lock is valid; set() never replaces a
    valid lock (no left / right flip-flop): only expiry or clear() frees it."""

    def __init__(self):
        self.side = 0.0
        self.until = -1e9

    def active(self, now):
        return self.side != 0.0 and now <= self.until

    def get(self, now):
        return self.side if self.active(now) else 0.0

    def set(self, side, now, hold_s):
        """-> the side that is locked after the call (the old one while still valid)."""
        if self.active(now):
            return self.side
        self.side, self.until = (1.0 if side > 0.0 else -1.0), now + hold_s
        return self.side

    def refresh(self, now, hold_s):
        if self.side != 0.0:
            self.until = max(self.until, now + hold_s)

    def clear(self):
        self.side, self.until = 0.0, -1e9


def side_commit_extend(commit, blocker_wxy, now, extend_s, born, max_total_s, same_m=0.8):
    """Keep a committed side past its timer while the SAME obstacle still blocks (its world position within same_m of the commit's) and the
    total age is below max_total_s. Returns the (possibly extended) commit or None. commit: dict(side, wx, wy, until)."""
    if commit is None or blocker_wxy is None:
        return None
    if now - born > max_total_s:
        return None
    if math.hypot(blocker_wxy[0] - commit['wx'], blocker_wxy[1] - commit['wy']) > same_m:
        return None
    if now > commit['until']:
        commit = dict(commit)
        commit['until'] = now + extend_s
    return commit
