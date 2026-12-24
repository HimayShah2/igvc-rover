"""Grid path search over the LiDAR obstacle memory (2026-12-18).

When the straight way to the goal is blocked, the planner used to guess a side (lean, re-pick, escape leg). This module
searches the free space instead: obstacles (base_link frame, from the LiDAR memory) are drawn on a small grid around the
rover, grown by the half body width plus the safety margin, and A* finds the shortest free route to the goal. The planner
then steers to a point on that route; the rollout planner still checks every arc against the full footprint.
Pure numpy, no ROS.
"""
import heapq
import math

import numpy as np


def _inflate(occ, r_cells):
    """Grow occupied cells by a disc of r_cells."""
    if r_cells <= 0:
        return occ
    out = occ.copy()
    n = occ.shape[0]
    ys, xs = np.nonzero(occ)
    for dy in range(-r_cells, r_cells + 1):
        for dx in range(-r_cells, r_cells + 1):
            if dx * dx + dy * dy > r_cells * r_cells:
                continue
            yy, xx = ys + dy, xs + dx
            ok = (yy >= 0) & (yy < n) & (xx >= 0) & (xx < n)
            out[yy[ok], xx[ok]] = True
    return out


def plan(obs, goal_b, half_w, margin, res=0.1, half_size=4.0, lookahead=1.2, prefer='none', prefer_bias_m=1.0):
    """A* from the rover (origin, base_link) to goal_b over the obstacles.

    obs: (N, >=2) array of obstacle points x, y (+ optional radius in column 2) in base_link.
    Returns (waypoint (x, y) in base_link, path length m, side) or None when no free route exists inside the grid.
    prefer 'left' / 'right' (owner 2026-12-19: try the left side first): the search first runs with the OTHER half-plane blocked (cells
    ahead of the rover, x > 0, beyond half_w + margin on that side); if that finds no route it runs again without the block.
    side = 'left' / 'right' (the preferred side was searched and used) or 'right (left blocked)' / 'left (right blocked)' (fallback);
    'none' when no preference was given.
    A goal outside the grid is clipped onto its edge along the bearing. The rover's own cell is always free
    (the rover is where it is; a cell blocked by inflation must not stop the search from starting).
    """
    if prefer in ('left', 'right'):
        # LEFT-HEAVY, NOT LEFT-ONLY (owner 2026-12-19): search both sides (sides relative to the rover->goal line). The preferred
        # side wins unless it is more than prefer_bias_m longer than the other (a box sitting on the preferred side leaves only a
        # squeeze there: then the open side is taken). Only one side passable -> that side.
        other = 'right' if prefer == 'left' else 'left'
        rp = _plan(obs, goal_b, half_w, margin, res, half_size, lookahead, other)    # route on the preferred side
        ro = _plan(obs, goal_b, half_w, margin, res, half_size, lookahead, prefer)   # route on the other side
        if rp is not None and (ro is None or rp[1] <= ro[1] + prefer_bias_m):
            return rp[0], rp[1], prefer
        if ro is not None:
            return ro[0], ro[1], f'{other} ({prefer} ' + ('blocked)' if rp is None else 'longer)')
        r = _plan(obs, goal_b, half_w, margin, res, half_size, lookahead, None)
        return None if r is None else (r[0], r[1], 'none')
    r = _plan(obs, goal_b, half_w, margin, res, half_size, lookahead, None)
    return None if r is None else (r[0], r[1], 'none')


def plan_route(obs, goal_b, half_w, margin, res=0.1, half_size=8.0, spacing=1.5):
    """Whole A* route (Block 5 / 6, 2026-12-23): the same search as plan() without a side preference, on a grid of half_size around the
    rover (widen it for a route-level search). Returns (points [(x, y), ...] every `spacing` m along the route, the last point = the goal
    cell, path length m) or None. Frame as plan(): the rover at the origin; the caller adds the venue-map walls to obs as points."""
    r = _plan(obs, goal_b, half_w, margin, res, half_size, 0.0, None, full_path=True)
    if r is None:
        return None
    pts, length = r
    out, acc = [], 0.0
    for a, b in zip(pts, pts[1:]):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if acc >= spacing:
            out.append(b)
            acc = 0.0
    if not out or out[-1] != pts[-1]:
        out.append(pts[-1])
    return out, length


def _plan(obs, goal_b, half_w, margin, res, half_size, lookahead, block, full_path=False):
    """One A* search; block = 'left' / 'right' / None: that half-plane ahead of the rover (x > 0, beyond half_w + margin) is occupied.
    full_path True: returns (all cell centres start -> goal, length m) instead of (lookahead point, length m)."""
    n = int(round(2 * half_size / res))
    occ = np.zeros((n, n), dtype=bool)
    if obs is not None and len(obs):
        o = np.asarray(obs, dtype=float)
        ix = np.floor((o[:, 0] + half_size) / res).astype(int)
        iy = np.floor((o[:, 1] + half_size) / res).astype(int)
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        occ[iy[ok], ix[ok]] = True
        extra = float(np.max(o[:, 2])) if o.shape[1] > 2 and len(o) else 0.0
    else:
        extra = 0.0
    occ = _inflate(occ, int(math.ceil((half_w + margin + extra) / res)))
    if block is not None:
        # sides are taken relative to the LINE rover -> goal, not the rover heading (field PoC 2026-12-19: with the heading-relative
        # half-plane, a rover already turned toward its side saw the goal on the 'blocked' side and flipped left/right).
        c = (np.arange(n) + 0.5) * res - half_size                  # cell centre coordinate (same for x and y)
        yy, xx = c[:, None], c[None, :]
        gd = math.hypot(goal_b[0], goal_b[1]) or 1.0
        ux, uy = goal_b[0] / gd, goal_b[1] / gd
        side = ux * yy - uy * xx                                    # + = left of the rover->goal line
        along = ux * xx + uy * yy
        lim_y = half_w + margin
        occ |= ((side < -lim_y) if block == 'right' else (side > lim_y)) & (along > 0.0)

    gx, gy = float(goal_b[0]), float(goal_b[1])
    d = math.hypot(gx, gy)
    lim = half_size - res
    if d > lim:                                   # goal beyond the grid: aim at the edge point on its bearing
        gx, gy = gx * lim / d, gy * lim / d
    cell = lambda x, y: (int((y + half_size) // res), int((x + half_size) // res))
    s = cell(0.0, 0.0)
    g = cell(gx, gy)
    # clear a small disc around the start: the rover body is there already
    r0 = int(math.ceil(half_w / res))
    for dy in range(-r0, r0 + 1):
        for dx in range(-r0, r0 + 1):
            if 0 <= s[0] + dy < n and 0 <= s[1] + dx < n:
                occ[s[0] + dy, s[1] + dx] = False
    if occ[g]:                                    # goal cell blocked (goal at a wall): take the nearest free cell to it
        ys, xs = np.nonzero(~occ)
        if not len(ys):
            return None
        k = int(np.argmin((ys - g[0]) ** 2 + (xs - g[1]) ** 2))
        g = (int(ys[k]), int(xs[k]))

    steps = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    h = lambda c: math.hypot(c[0] - g[0], c[1] - g[1])
    best = {s: 0.0}
    prev = {}
    pq = [(h(s), 0.0, s)]
    found = False
    while pq:
        _, cost, c = heapq.heappop(pq)
        if c == g:
            found = True
            break
        if cost > best.get(c, 1e18):
            continue
        for dy, dx, w in steps:
            nb = (c[0] + dy, c[1] + dx)
            if not (0 <= nb[0] < n and 0 <= nb[1] < n) or occ[nb]:
                continue
            nc = cost + w
            if nc < best.get(nb, 1e18):
                best[nb] = nc
                prev[nb] = c
                heapq.heappush(pq, (nc + h(nb), nc, nb))
    if not found:
        return None
    path = [g]
    while path[-1] != s:
        path.append(prev[path[-1]])
    path.reverse()
    pts = [((c[1] + 0.5) * res - half_size, (c[0] + 0.5) * res - half_size) for c in path]
    if full_path:
        return pts, best[g] * res
    acc = 0.0
    wp = pts[-1]
    for a, b in zip(pts, pts[1:]):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if acc >= lookahead:
            wp = b
            break
    return wp, best[g] * res
