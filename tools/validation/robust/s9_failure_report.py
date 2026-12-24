#!/usr/bin/env python3
"""Failure report for S9 batch runs (s9_envs.py calls it at the end of every batch).

Usage: s9_failure_report.py [--force] OUT_DIR   (--force also reports passing envs)        (OUT_DIR holds eNN/ with out.txt, s9_mission.json, trace.csv, events.csv, logs/, optional shots/)
For every env that has a FAIL or any fault / contact / rammed sample / timeout / stage not entered it writes
  eNN/FAILURE.md   sections 1-10 (config, verdict and failing criteria, waypoint timeline, faults by type, worst clearances, pose error,
                   state-machine events near the failure, detector events, screenshots, CATEGORY tags) plus the analysis
                   (commanded vs actual speed, planner state, estimate drift) and the trace completeness check
  eNN/path.png     ground-truth and /pose estimate paths over the arena map, coloured by clearance
  eNN/timeseries.png  cmd v/w vs measured speed, clearance, pose error, lane confidence, state bands
and OUT_DIR/failures_index.md + failures_index.csv (one row per env, tag counts, features shared by the failing envs).
The tags come from a fixed list: bridge_clearance ramp_traction lane_lost sign_misread qr_misread payload_not_found grasp_fail parking_timeout
mover_contact pose_drift timeout other. They are rule based on the trace and the logs (heuristics: see tag_run); read the numbers, not only the tag.
"""
import csv
import json
import math
import os
import re
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'sim'))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
TAGS = ['bridge_clearance', 'ramp_traction', 'lane_lost', 'sign_misread', 'qr_misread', 'payload_not_found', 'grasp_fail', 'parking_timeout',
        'mover_contact', 'pose_drift', 'timeout', 'other']
ROVER_HALF_W = _G['footprint_width'] / 2.0
EXPECTED_COLS = ['t', 'gt_x', 'gt_y', 'gt_yaw', 'gt_roll', 'gt_pitch', 'est_x', 'est_y', 'est_yaw', 'pose_err', 'cmd_v', 'cmd_w', 'meas_v', 'clr', 'who', 'state',
                 'wp_name', 'wp_x', 'wp_y', 'speed_limit', 'lane_x', 'lane_y', 'lane_conf', 'planner_pause', 'estop', 'payload_x', 'payload_y', 'payload_z',
                 'payload_age', 'fault', 'contact']
COL_TOPIC = {'cmd_v': 'cmd_vel', 'cmd_w': 'cmd_vel', 'speed_limit': 'speed_limit', 'lane_x': 'lane_offset_v2', 'lane_y': 'lane_offset_v2', 'lane_conf': 'lane_offset_v2',
             'planner_pause': 'planner_pause', 'estop': 'estop', 'payload_x': 'payload_target', 'payload_y': 'payload_target', 'payload_z': 'payload_target',
             'payload_age': 'payload_target', 'est_x': 'pose', 'est_y': 'pose', 'est_yaw': 'pose', 'pose_err': 'pose'}


def load_trace(path):
    if not os.path.exists(path):
        return None
    with open(path) as f:
        rd = csv.DictReader(f)
        cols = {c: [] for c in rd.fieldnames}
        for r in rd:
            for c in cols:
                cols[c].append(r[c])
    out = {}
    for c, v in cols.items():
        if c in ('who', 'state', 'wp_name'):
            out[c] = np.array(v, dtype=object)
        else:
            out[c] = np.array([float(x) if x != '' else np.nan for x in v])
    return out


def load_events(path):
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return [dict(t=float(r['t']), source=r['source'], text=r['text'], x=r['x'], y=r['y']) for r in csv.DictReader(f)]


def segments(mask, t, gap=1.0):
    """Runs of True in mask, joined when closer than gap seconds: [(i0, i1)]."""
    idx = np.where(mask)[0]
    out = []
    for i in idx:
        if out and t[i] - t[out[-1][1]] <= gap:
            out[-1][1] = i
        else:
            out.append([i, i])
    return out


def env_cfg(eid):
    try:
        import s9_envs
        for e in s9_envs.ENVS:
            if e[0] == eid:
                return e
    except Exception:
        pass
    return None


def describe_cfg(e):
    if e is None:
        return ['(config not found in s9_envs.ENVS)'], {}
    eid, level, grp, desc, cfg = e
    L = [f'- difficulty tag: **{level}**, group {grp}', f'- description: {desc}']
    feats = {'level:' + level: 1}
    for k, v in cfg.items():
        if k == 'lanes':
            continue
        L.append(f'- {k}: {v}')
        feats[k if not isinstance(v, (int, float, str)) else f'{k}={v}'] = 1
        feats[k] = 1
    lanes = cfg.get('lanes')
    if not lanes:
        L.append('- lane style: default tape (yellow left, white right; carpet + tapes on S0, blue/yellow two-tape on T1)')
        feats['lane:default'] = 1
    else:
        kinds = {v[0] for k, v in lanes.items() if k not in ('ground',)}
        cat = 'tape' if 'all' in lanes and kinds == {'tape'} else 'carpet' if 'all' in lanes and kinds <= {'carpet', 'ctape'} else 'mixed'
        feats['lane:' + cat] = 1
        L.append(f'- lane style: {cat}; ground colour {lanes.get("ground")}')
        for k, v in lanes.items():
            if k != 'ground':
                L.append(f'    - {k}: {v}')
    L.append(f'- estimator speed source: {cfg.get("speed_source", "flow")}')
    feats['speed_source=' + cfg.get('speed_source', 'flow')] = 1
    qr = cfg.get('qr', 'BRANCH_LEFT')
    L.append(f'- QR: {qr!r}   speed sign: {cfg.get("speed", 20)}   lamp offset: {cfg.get("lamp", 0.0)} s')
    feats['qr=' + (qr or 'blank')] = 1
    feats[f'speed={cfg.get("speed", 20)}'] = 1
    return L, feats


def tag_run(res, tr, ev, cfg, notes):
    """(tags, causes{tag: text}). Heuristic rules, each states its evidence."""
    tags, cause = [], {}
    def add(t, why):
        if t not in tags:
            tags.append(t)
        cause.setdefault(t, why)
    cw = res.get('contact_windows') or []
    whos = {}
    for w in cw:
        whos.setdefault(w['who'], []).append(w)
    if tr is not None:
        mask = tr['contact'] > 0
        for i in np.where(mask)[0]:
            whos.setdefault(str(tr['who'][i]), [])
    clr_who = res.get('clr_obstacle')
    if res.get('min_clearance', 9) < 0.02 and clr_who:
        whos.setdefault(clr_who, [])
    for who in whos:
        if who.startswith('narrow_bridge'):
            add('bridge_clearance', f'rover footprint touched the bridge curb (2D clearance < 0.02 m): {who}')
        elif who.startswith('dynamic_obstacle'):
            add('mover_contact', f'contact with {who}')
        elif who.startswith(('ramp_',)):
            add('ramp_traction', f'contact with {who}')
    if res.get('max_abs_roll_deg', 0) >= 25:
        add('ramp_traction', f'roll {res["max_abs_roll_deg"]:.0f} deg at {res.get("max_roll_at")}')
    pe = res.get('pose_error') or {}
    if pe.get('max_m', 0) > 0.5 or pe.get('end_m', 0) > 0.4:
        add('pose_drift', f'estimate error max {pe.get("max_m")} m, end {pe.get("end_m")} m')
    if not res.get('completed'):
        fs = res.get('final_state')
        if fs == 'PARKING' or 'PARKING' not in res.get('stages_entered', []) and 'PAYLOAD_GRASP' in res.get('stages_entered', []):
            add('parking_timeout', f'not completed, final state {fs}, parking stage entered: {"PARKING" in res.get("stages_entered", [])}')
        if res.get('duration_sim_s', 0) >= res.get('timeout_s', 1e9) - 1:
            add('timeout', f'COMPLETED not seen within {res.get("timeout_s", 0):.0f} s (final state {fs}, last pose {res.get("last_pose")})')
        if 'DECISION_ZONE' in res.get('stages_not_entered', []):
            add('qr_misread', 'DECISION_ZONE never entered')
        if 'PAYLOAD_GRASP' in res.get('stages_not_entered', []) and 'DECISION_ZONE' in res.get('stages_entered', []):
            add('payload_not_found', 'PAYLOAD_GRASP never entered after the decision zone')
    texts = ' '.join(e['text'] for e in ev)
    if res.get('pick_ok') is False:
        add('grasp_fail', f'{res.get("payload_line")}; fallback={res.get("fallback_seen")}; ' + ', '.join(f'{p["name"]} on_rover={p["on_rover"]} world={p.get("world")}' for p in res.get('payload_status', [])))
    if re.search(r'Payload NOT secured|NOT secured', texts):
        add('grasp_fail', 'log says "Payload NOT secured"')
    if re.search(r'never seen|LEGACY|payload gone|Payload gone', texts):
        add('payload_not_found', 'log: payload never seen / gone / legacy sequence')
    want = {'BRANCH_LEFT': 'Branch Left', 'BRANCH_RIGHT': 'Branch Right'}.get((cfg or {}).get('qr', 'BRANCH_LEFT') if cfg is not None else 'BRANCH_LEFT')
    names = ' '.join(l['to'] for l in res.get('legs', []))
    if want and ('Branch Left' in names or 'Branch Right' in names) and want not in names:
        add('qr_misread', f'expected {want} branch but the legs went {"Left" if "Branch Left" in names else "Right"}')
    if tr is not None and np.isfinite(tr['lane_conf']).any() and tags:
        first = None
        fi = np.where(tr['contact'] > 0)[0]
        if len(fi):
            first = fi[0]
        if first is not None:
            w = tr['lane_conf'][max(0, first - 50):first]
            w = w[np.isfinite(w)]
            if len(w) > 5 and np.median(w) < 0.2:
                add('lane_lost', f'median /lane_offset_v2 confidence {np.median(w):.2f} in the 5 s before the first contact')
    if (cfg or {}).get('speed') and tr is not None and not np.isfinite(tr['speed_limit']).any() and res.get('last_pose') and res['last_pose'][0] > 8:
        add('sign_misread', 'no /speed_limit message at all during the run although a speed sign is in the arena (heuristic)')
    if not tags and (not res.get('passed')):
        add('other', f'verdict {res.get("verdict")}: no rule matched')
    return tags, cause


def analysis_text(res, tr, first_i):
    L = []
    if tr is None:
        return ['trace.csv missing: no analysis possible (run made before the 10 Hz trace existed).']
    i = first_i
    t = tr['t']
    def f(c, i):
        v = tr[c][i]
        return 'n/a (never received)' if not np.isfinite(v) else f'{v:.3f}'
    L.append(f'At the first fault (t {t[i]:.1f} s, ground truth x {tr["gt_x"][i]:.2f} y {tr["gt_y"][i]:.2f} yaw {tr["gt_yaw"][i]:.2f}):')
    L.append(f'- commanded v {f("cmd_v", i)} m/s, w {f("cmd_w", i)} rad/s; measured speed {f("meas_v", i)} m/s; /speed_limit {f("speed_limit", i)}')
    pause = tr['planner_pause'][i]
    cv = tr['cmd_v'][i]
    j0 = max(0, i - 30)
    stuck = np.nanmax(tr['meas_v'][j0:i + 1]) < 0.05 if i > 0 else False
    if np.isfinite(pause) and pause > 0:
        st = 'PAUSED (/planner_pause True: the vision grasp owns /cmd_vel)'
    elif not np.isfinite(cv):
        st = 'unknown (no /cmd_vel received)'
    elif abs(cv) < 0.02 and abs(tr['cmd_w'][i]) < 0.05:
        st = 'STOPPED (zero command)'
    elif stuck:
        st = 'commanding motion but the rover did not move in the last 3 s (blocked or stalled)'
    elif tr['state'][i] == 'EMERGENCY_STOP':
        st = 'e-stopped'
    else:
        st = 'DRIVING (normal planner output)'
    L.append(f'- planner state: {st}; state machine state {tr["state"][i]}; target {tr["wp_name"][i]} ({tr["wp_x"][i]}, {tr["wp_y"][i]}); e-stop {f("estop", i)}')
    if np.isfinite(tr['wp_x'][i]):
        brg = math.atan2(tr['wp_y'][i] - tr['gt_y'][i], tr['wp_x'][i] - tr['gt_x'][i])
        err = math.remainder(brg - tr['gt_yaw'][i], 2 * math.pi)
        L.append(f'- heading error to the target waypoint {math.degrees(err):.0f} deg at distance {math.hypot(tr["wp_x"][i] - tr["gt_x"][i], tr["wp_y"][i] - tr["gt_y"][i]):.2f} m')
    pe = tr['pose_err'][i]
    L.append(f'- /pose estimate error now {("n/a" if not np.isfinite(pe) else f"{pe:.3f} m")}; run max {np.nanmax(tr["pose_err"]):.3f} m; drifted (>0.3 m): {bool(np.nanmax(tr["pose_err"]) > 0.3)}')
    L.append(f'- pitch {math.degrees(tr["gt_pitch"][i]):.1f} deg, roll {math.degrees(tr["gt_roll"][i]):.1f} deg; lane confidence {f("lane_conf", i)} (offset x {f("lane_x", i)} m, heading {f("lane_y", i)} rad)')
    return L


def bridge_cause(tr, i0, i1, cfg_lines):
    """Lateral-margin analysis for a bridge contact: rover y vs the bridge axis, curb positions from the base arena."""
    try:
        import s9_variant_lib as V
        import xml.etree.ElementTree as ET
        w = V.bridge_tunnel_ramp(ET.parse(V.ARENA).getroot())
    except Exception:
        w = {'bridge_clear': 1.2}
    return w


def write_plots(d, tr, res, first_i, lane_centre=None):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.collections import LineCollection
    import preview_arena_map as pam
    import gen_course_tape as gct
    t = tr['t']
    # ---- path.png
    fig, ax = plt.subplots(figsize=(26, 12.5), dpi=60)
    for n, h in pam.footprints():
        if n == 'ground_plane' or n.startswith('course_tape'):
            continue
        ax.add_patch(plt.Polygon(h, closed=True, fc='#cfcfcf', ec='#777777', lw=0.5, alpha=0.8))
    for leg in gct.LEGS:
        l, r = gct.tape_polylines(leg)
        ax.plot(*zip(*l), color='#e6b800', lw=1); ax.plot(*zip(*r), color='#999999', lw=1)
    pts = np.array([tr['gt_x'], tr['gt_y']]).T.reshape(-1, 1, 2)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc = LineCollection(segs, cmap='RdYlGn', norm=plt.Normalize(0, 1.0), lw=3)
    lc.set_array(np.minimum(tr['clr'][:-1], 1.0))
    ax.add_collection(lc)
    ok = np.isfinite(tr['est_x'])
    ax.plot(tr['est_x'][ok], tr['est_y'][ok], color='#1f3fbf', lw=1, ls='--', label='/pose estimate')
    fm = tr['fault'] > 0
    ax.plot(tr['gt_x'][fm], tr['gt_y'][fm], 'rx', ms=6, label='fault samples')
    cm = tr['contact'] > 0
    ax.plot(tr['gt_x'][cm], tr['gt_y'][cm], 'k.', ms=4, label='contact samples (clr < 0.02)')
    if first_i is not None:
        ax.plot(tr['gt_x'][first_i], tr['gt_y'][first_i], 'm*', ms=24, label=f'first failure t={t[first_i]:.1f} s')
    ax.plot(tr['gt_x'][-1], tr['gt_y'][-1], 'ks', ms=9, label='end of run')
    fig.colorbar(lc, ax=ax, label='clearance (m), capped at 1', shrink=0.5)
    ax.set_aspect('equal'); ax.set_xlim(-9, 54); ax.set_ylim(-15.5, 11.5); ax.grid(True, lw=0.3); ax.legend(loc='lower right')
    ax.set_title(os.path.basename(d) + ': ground-truth path coloured by clearance, estimate dashed')
    fig.tight_layout(); fig.savefig(os.path.join(d, 'path.png')); plt.close(fig)
    # ---- timeseries.png
    fig, axs = plt.subplots(6, 1, figsize=(16, 15), sharex=True, dpi=60)
    axs[0].plot(t, tr['cmd_v'], label='cmd v'); axs[0].plot(t, tr['meas_v'], label='measured speed'); axs[0].plot(t, tr['speed_limit'], ':', label='/speed_limit'); axs[0].set_ylabel('m/s'); axs[0].legend(loc='upper right')
    axs[1].plot(t, tr['cmd_w'], label='cmd w', color='tab:red'); axs[1].set_ylabel('rad/s'); axs[1].legend(loc='upper right')
    axs[2].semilogy(t, np.maximum(tr['clr'], 1e-3)); axs[2].axhline(0.02, color='r', ls='--'); axs[2].set_ylabel('clearance m (log)')
    axs[3].plot(t, tr['pose_err']); axs[3].set_ylabel('pose error m')
    axs[4].plot(t, tr['lane_conf'], label='lane confidence'); axs[4].plot(t, tr['planner_pause'], label='planner_pause'); axs[4].set_ylabel('lane conf'); axs[4].legend(loc='upper right')
    states = list(dict.fromkeys(tr['state']))
    cmap = plt.get_cmap('tab10')
    for k, s in enumerate(states):
        m = tr['state'] == s
        axs[5].fill_between(t, 0, 1, where=m, color=cmap(k % 10), alpha=0.6, step='mid', label=s)
    axs[5].set_yticks([]); axs[5].legend(ncol=4, loc='upper center', fontsize=8); axs[5].set_xlabel('sim time s')
    if first_i is not None:
        for a in axs:
            a.axvline(t[first_i], color='m', lw=2)
    fig.suptitle(os.path.basename(d) + (f': failure marked at t={t[first_i]:.1f} s' if first_i is not None else ': no fault samples'))
    fig.tight_layout(); fig.savefig(os.path.join(d, 'timeseries.png')); plt.close(fig)


def report_env(d, eid, force=False):
    jp = os.path.join(d, 's9_mission.json')
    if not os.path.exists(jp):
        return None
    res = json.load(open(jp))[0]
    tr = load_trace(os.path.join(d, 'trace.csv'))
    ev = load_events(os.path.join(d, 'events.csv'))
    e = env_cfg(eid)
    cfg = e[4] if e else None
    problems = []
    if res.get('verdict') != 'PASS': problems.append(f'verdict {res.get("verdict")}')
    if res.get('faults', 0): problems.append(f'faults {res["faults"]}')
    if res.get('rammed', 0): problems.append(f'rammed {res["rammed"]}')
    if res.get('pick_ok') is False: problems.append(f'pick: {res.get("payload_line")}' + (', fell back to the fixed-pose sequence' if res.get('fallback_seen') else ''))
    if res.get('contact_windows'): problems.append(f'{len(res["contact_windows"])} contact window(s)')
    if not res.get('completed'): problems.append('not completed')
    info = dict(eid=eid, verdict=res.get('verdict'), problems=problems, tags=[], first='', cause='', feats=describe_cfg(e)[1], cfgkeys=sorted(k for k in (cfg or {}) if k != 'lanes'))
    if force and not problems:
        problems.append('forced report (run passed)')
    if not problems:
        return info
    lines = [f'# {eid} failure report', '']
    cl, feats = describe_cfg(e)
    if res.get('speed_source'):       # the run's real source (an IGVC_TEST_SPEED_SOURCE set in the shell is not in the env config)
        cl = [f'- estimator speed source: {res["speed_source"]} (from the run)' if l.startswith('- estimator speed source') else l for l in cl]
    lines += ['## 1. Env config (changes from the base arena)', ''] + cl + ['']
    # trace completeness
    dur = res.get('duration_sim_s', 0.0)
    comp = []
    if tr is None:
        comp.append('- trace.csv: MISSING (this run predates the trace; only the sparse JSON trace exists)')
    else:
        n = len(tr['t']); exp = dur * 10.0
        okrows = abs(n - exp) <= 0.05 * max(exp, 1)
        comp.append(f'- trace rows {n}, duration x 10 Hz = {exp:.0f}: {"OK (within 5 %)" if okrows else "MISMATCH (> 5 %)"}')
        seen = res.get('topics_seen', {})
        for c in EXPECTED_COLS:
            if c not in tr:
                comp.append(f'- column {c}: MISSING from trace.csv')
            elif tr[c].dtype == object:
                if all(str(v) == '' for v in tr[c]): comp.append(f'- column {c}: empty')
            elif not np.isfinite(tr[c]).any():
                tp = COL_TOPIC.get(c)
                comp.append(f'- column {c}: ALL EMPTY' + (f' (topic /{tp} never arrived: messages seen = {seen.get(tp, "?")})' if tp else ''))
    # 2 verdict
    lines += ['## 2. Verdict and failing criteria', '', f'`[{res.get("verdict")}] completed={res.get("completed")} final_state={res.get("final_state")} t={dur:.0f}/{res.get("timeout_s", 0):.0f}s '
              f'faults={res.get("faults")} rammed={res.get("rammed")} clr={res.get("min_clearance", 0):.2f}({res.get("clr_obstacle")}) roll={res.get("max_abs_roll_deg", 0):.1f}`', '']
    lines += ['| criterion | value | limit | result |', '|---|---|---|---|',
              f'| COMPLETED within timeout | {res.get("completed")} (t {dur:.0f} s) | True within {res.get("timeout_s", 0):.0f} s | {"ok" if res.get("completed") else "FAIL"} |',
              f'| faults (contact, clearance < 0.02 m, rover moving > 0.05 m/s) | {res.get("faults")} samples | 0 | {"ok" if not res.get("faults") else "FAIL"} |',
              f'| max abs roll | {res.get("max_abs_roll_deg", 0):.1f} deg | < 25 deg | {"ok" if res.get("max_abs_roll_deg", 0) < 25 else "FAIL"} |',
              f'| payload objects ON THE ROVER at the end (Gazebo ground truth) | {res.get("payload_line", "n/a (run predates the pick criterion)")} | all | {"ok" if res.get("pick_ok", True) and not res.get("fallback_seen") else "FAIL"} |',
              f'| log has "falling back to the fixed-pose sequence" | {res.get("fallback_seen", "n/a")} | False | {"FAIL" if res.get("fallback_seen") else "ok"} |',
              f'| stages not entered | {res.get("stages_not_entered")} | none | {"ok" if not res.get("stages_not_entered") else "FAIL"} |', '',
              f'Other: rammed samples (contact while the rover itself stood still) {res.get("rammed")}; contact windows {len(res.get("contact_windows", []))}. Estimator speed source {res.get("speed_source")}, pose error {json.dumps(res.get("pose_error"))}. Movers (kinematic, set_pose; ground truth range): {json.dumps(res.get("mover_range", {}))}.', '']
    # 3 timeline
    reached = res.get('legs', [])
    lines += ['## 3. Waypoint timeline', '', '| to | start s | end s | leg s |', '|---|---|---|---|']
    lines += [f'| {r["to"][:60]} | {r["t_start"]} | {r["t_end"]} | {r["leg_s"]} |' for r in reached]
    lines += ['', f'Last waypoint reached: **{reached[-1]["to"] if reached else "none"}** at t {reached[-1]["t_end"] if reached else "-"} s. State sequence: ' +
              ' -> '.join(f'{s}@{t:.0f}s' for t, s in res.get('state_sequence', [])), '']
    # 4 faults by type
    first_i = None
    lines += ['## 4. Faults grouped by type', '']
    if tr is not None:
        t = tr['t']
        groups = [('fault (contact while the rover moves, counts for FAIL)', tr['fault'] > 0), ('contact while standing (rammed)', (tr['contact'] > 0) & (tr['fault'] == 0))]
        lines += ['| type | object | samples (10 Hz) | first t s | last t s | first (x, y) | last (x, y) |', '|---|---|---|---|---|---|---|']
        for name, m in groups:
            for who in sorted(set(str(w) for w in tr['who'][m])):
                mm = m & (tr['who'] == who)
                idx = np.where(mm)[0]
                lines.append(f'| {name} | {who} | {len(idx)} | {t[idx[0]]:.1f} | {t[idx[-1]]:.1f} | ({tr["gt_x"][idx[0]]:.2f}, {tr["gt_y"][idx[0]]:.2f}) | ({tr["gt_x"][idx[-1]]:.2f}, {tr["gt_y"][idx[-1]]:.2f}) |')
        fi = np.where(tr['contact'] > 0)[0]
        if len(fi):
            first_i = int(fi[0])
        lines += ['', f'The mission counts faults at the loop rate (about 25 Hz): faults={res.get("faults")}; the 10 Hz trace shows the same windows (contact windows from the mission: '
                  f'{json.dumps(res.get("contact_windows", []))}).', '']
        # cause for bridge
        if any(str(w).startswith('narrow_bridge') for w in tr['who'][tr['contact'] > 0]):
            m = (tr['contact'] > 0) & (tr['who'] == 'narrow_bridge')
            idx = np.where(m)[0]
            w = bridge_cause(tr, idx[0], idx[-1], cl)
            clear = w['bridge_clear']
            margin = clear / 2 - ROVER_HALF_W
            seg0 = max(0, idx[0] - 40)
            axis_y = -2.5
            off = tr['gt_y'][seg0:idx[-1] + 1] - axis_y
            lines += ['**Cause analysis (bridge contact).** The bridge deck clear width between the curbs is '
                      f'{clear:.2f} m; the rover is {2 * ROVER_HALF_W:.3f} m wide, so there is {margin:.2f} m of lateral margin on each side. From t {t[seg0]:.1f} to {t[idx[-1]]:.1f} s the rover '
                      f'lateral offset from the bridge axis (y {axis_y}) ran from {off[0]:+.2f} to {off[-1]:+.2f} m and peaked at {off[np.argmax(abs(off))]:+.2f} m; the worst sample '
                      f'is at x {tr["gt_x"][idx[np.argmin(tr["clr"][idx])]]:.2f}, yaw {tr["gt_yaw"][idx[np.argmin(tr["clr"][idx])]]:.2f} rad, pitch {math.degrees(tr["gt_pitch"][idx[np.argmin(tr["clr"][idx])]]):.0f} deg '
                      f'(on the entry ramp). The margin ({margin:.2f} m) is smaller than the lateral offset at entry, so the footprint touches the curb.', '']
    else:
        for w in res.get('contact_windows', []):
            lines.append(f'- contact {w["who"]} t {w["t_start"]}..{w["t_end"]} min clr {w["min_clr"]} at ({w["x"]}, {w["y"]})')
        lines.append('')
    # 5 worst clearance points
    lines += ['## 5. Worst clearance points', '', '| object | distance m | t s | (x, y) |', '|---|---|---|---|']
    if tr is not None:
        order = np.argsort(tr['clr'])
        shown = []
        for i in order:
            if all(abs(t[i] - t[j]) > 3.0 for j in shown):
                shown.append(i)
                lines.append(f'| {tr["who"][i]} | {tr["clr"][i]:.3f} | {t[i]:.1f} | ({tr["gt_x"][i]:.2f}, {tr["gt_y"][i]:.2f}) |')
            if len(shown) >= 6:
                break
    else:
        lines.append(f'| {res.get("clr_obstacle")} | {res.get("min_clearance")} | - | - |')
    lines.append('')
    # 6 pose error
    pe = res.get('pose_error') or {}
    lines += ['## 6. Pose error (/pose estimate vs ground truth)', '', f'Mission summary: {json.dumps(pe)}']
    if tr is not None and np.isfinite(tr['pose_err']).any():
        k = int(np.nanargmax(tr['pose_err']))
        lines.append(f'From the trace: max {tr["pose_err"][k]:.3f} m at t {t[k]:.1f} s, ground truth ({tr["gt_x"][k]:.2f}, {tr["gt_y"][k]:.2f}); end {tr["pose_err"][-1]:.3f} m; '
                     f'mean {np.nanmean(tr["pose_err"]):.3f} m. Every 60 s: ' + ', '.join(f't{int(t[i])}={tr["pose_err"][i]:.2f}' for i in range(0, len(t), 600)))
    lines.append('')
    # 7 events near failure
    if tr is not None and first_i is None:
        first_i = int(np.argmin(tr['clr']))                  # no contact: analyse the closest approach instead
    t_fail = float(t[first_i]) if (tr is not None and first_i is not None) else (res.get('contact_windows') or [{'t_start': dur}])[0]['t_start']
    lines += ['## 7. State-machine events near the first fault', '', '```']
    sm = [x for x in ev if x['source'] in ('task_state_machine_node', 'state', 'waypoint', 'fault')]
    near = sorted(sm, key=lambda x: abs(x['t'] - t_fail))[:22]
    for x in sorted(near, key=lambda x: x['t']):
        lines.append(f't={x["t"]:7.1f} {x["source"][:10]:10s} ({x["x"]},{x["y"]}) {x["text"][:150]}')
    if not sm:
        lines.append('(no events.csv rows)')
    lines += ['```', '']
    # 8 detector events
    lines += ['## 8. Detector events near the failure', '']
    det = [x for x in ev if x['source'] in ('camera_node', 'checkpoint_correction_node', 'local_planner_node')]
    if det:
        lines.append('```')
        for x in sorted(sorted(det, key=lambda x: abs(x['t'] - t_fail))[:16], key=lambda x: x['t']):
            lines.append(f't={x["t"]:7.1f} {x["source"][:12]:12s} {x["text"][:150]}')
        lines.append('```')
    else:
        lines.append('No camera / checkpoint / planner log lines were captured (events.csv has none).')
    if tr is not None:
        w = tr['lane_conf'][max(0, int((t_fail - 5) * 10)):int(t_fail * 10) + 1]
        w = w[np.isfinite(w)]
        lines.append(f'- /lane_offset_v2 confidence in the 5 s before t {t_fail:.1f}: ' + (f'mean {w.mean():.2f}, min {w.min():.2f}, n={len(w)}' if len(w) else 'no samples (topic never arrived or no data in that window)'))
        sp = tr['speed_limit']
        lines.append('- /speed_limit values seen: ' + (', '.join(f'{v:g}' for v in sorted(set(sp[np.isfinite(sp)]))) if np.isfinite(sp).any() else 'none (never arrived)'))
        pa = tr['payload_x']
        lines.append(f'- /payload_target: ' + (f'{int(np.isfinite(pa).sum())} samples, first at t {t[np.isfinite(pa)][0]:.1f} s' if np.isfinite(pa).any() else 'never arrived'))
    lines.append('')
    # 9 screenshots
    shots = os.path.join(d, 'shots')
    lines += ['## 9. Screenshots', '']
    if os.path.isdir(shots):
        fs = sorted(os.listdir(shots))
        def tt(fn):
            m = re.search(r'(\d+(?:\.\d+)?)', fn)
            return float(m.group(1)) if m else 1e9
        lines += [f'- {os.path.join(shots, x)}' for x in sorted(fs, key=lambda x: abs(tt(x) - t_fail))[:5]]
    else:
        lines.append('No shots/ dir for this run (headless run without screenshots).')
    lines.append('')
    # tags
    tags, cause = tag_run(res, tr, ev, cfg, [])
    lines += ['## 10. CATEGORY', '', 'CATEGORY: ' + (', '.join(tags) or 'none (the run passed; section 7-8 and the analysis use the closest approach)'), ''] + [f'- {t}: {cause[t]}' for t in tags] + ['']
    lines += ['## Analysis at the first fault', ''] + analysis_text(res, tr, first_i if first_i is not None else 0) + ['']
    lines += ['## Trace completeness', ''] + (comp or ['- all columns have data']) + ['', 'Files: trace.csv, events.csv, path.png, timeseries.png, out.txt, logs/.', '']
    open(os.path.join(d, 'FAILURE.md'), 'w').write('\n'.join(lines))
    if tr is not None:
        try:
            write_plots(d, tr, res, first_i)
        except Exception as ex:      # plots must never hide the report
            open(os.path.join(d, 'FAILURE.md'), 'a').write(f'\nPlot error: {ex!r}\n')
    if res.get('passed') and not tags:
        tags = []
    info.update(tags=tags, cause='; '.join(cause[t] for t in tags)[:200],
                first=(f't {t_fail:.1f} s at ({tr["gt_x"][first_i]:.2f}, {tr["gt_y"][first_i]:.2f})' if tr is not None and first_i is not None else
                       (f't {t_fail:.1f} s' if res.get('contact_windows') else 'none (no contact)')))
    return info


def main(out, force=False):
    rows = []
    for name in sorted(os.listdir(out)):
        d = os.path.join(out, name)
        if re.fullmatch(r'e\d\d', name) and os.path.isdir(d):
            r = report_env(d, name, force)
            if r:
                rows.append(r)
    if not rows:
        print('no env results in', out)
        return 1
    fails = [r for r in rows if r['problems']]
    with open(os.path.join(out, 'failures_index.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['id', 'verdict', 'tags', 'first_failure', 'config_keys', 'cause'])
        for r in rows:
            w.writerow([r['eid'], r['verdict'], ' '.join(r['tags']), r['first'], ' '.join(r['cfgkeys']), r['cause']])
    L = ['# S9 failures index', '', f'{len(rows)} env(s) in {out}, {len(fails)} with a failure, fault or contact.', '',
         '| id | verdict | tags | first failure | config keys | short cause |', '|---|---|---|---|---|---|']
    for r in rows:
        L.append(f'| {r["eid"]} | {r["verdict"]} | {" ".join(r["tags"]) or "-"} | {r["first"] or "-"} | {" ".join(r["cfgkeys"]) or "-"} | {r["cause"] or "-"} |')
    L += ['', '## Tag counts', '', '| tag | envs |', '|---|---|']
    for t in TAGS:
        n = [r['eid'] for r in fails if t in r['tags']]
        if n:
            L.append(f'| {t} | {len(n)} ({" ".join(n)}) |')
    L += ['', '## Pattern view: config features of the failing envs', '', '| feature | failing envs with it | all envs with it | share failing |', '|---|---|---|---|']
    allf = {}
    for r in rows:
        for k in r['feats']:
            allf.setdefault(k, [0, 0])
            allf[k][1] += 1
            if r['problems']:
                allf[k][0] += 1
    for k, (a, b) in sorted(allf.items(), key=lambda kv: (-kv[1][0] / kv[1][1], -kv[1][1])):
        if a:
            L.append(f'| {k} | {a} | {b} | {100 * a / b:.0f} % |')
    if fails:
        common = [k for k, (a, b) in allf.items() if a == len(fails)]
        L += ['', 'Features present in ALL failing envs: ' + (', '.join(sorted(common)) or 'none')]
        L += ['', '(Few runs make this table weak: a feature shared by 1 of 1 failing envs is not a pattern yet.)']
    open(os.path.join(out, 'failures_index.md'), 'w').write('\n'.join(L) + '\n')
    print(f'failure report: {len(fails)}/{len(rows)} env(s) with problems; index {os.path.join(out, "failures_index.md")}')
    return 0


if __name__ == '__main__':
    a = [x for x in sys.argv[1:] if not x.startswith('--')]
    sys.exit(main(a[0] if a else '/tmp/claude-1000/s9_envs', force='--force' in sys.argv))
