#!/usr/bin/env python3
"""Competition 2026 mission (no painted line): the real-rover nodes drive tools/real/routes/competition_2026_route.yaml on the world
src/igvc_simulation/worlds/competition_2026.sdf (tools/sim/competition_world.py). Raw run only; the verdict is in comp_bench.py (judge).

Env (set by comp_bench.py): COMP_SPAWN=x,y,yaw_deg (where the rover is PLACED, world = route frame), COMP_START=x,y,yaw_deg (what the pose estimator is TOLD:
launch args start_x/start_y/start_yaw), COMP_FIXES=1|0 (zone-edge + ramp axis fixes, pose_fix_node), ROBUST_RESULTS (output dir), S9_LOGS (log dir),
COMP_TIMEOUT_S. Real-rover settings: lane_enabled false, scan_match off, movers off, arm off, soft map + hard boundary from the map YAML, route from the
route YAML, zone_detect ON (bottom camera for the zone edges only), scan_tilt_gate_deg 3, planner_traversable_zones zeros, require_route.
The bottom camera exists in the model because zone_detect forces it (rover_bringup.launch.py down_eff); it never feeds a lane.
"""
import csv, math, os, re, sys, time, glob
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'simulation'))
import rclpy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan, Image
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from igvc_msgs.msg import CheckpointCorrection
from harness import Sim, write_result
from common import rpy_of
import yaml

ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
WORLD = os.environ.get('COMP_WORLD') or os.path.join(ROOT, 'src', 'igvc_simulation', 'worlds', 'competition_2026.sdf')   # COMP_WORLD / COMP_MAP / COMP_LANDMARKS: another field (block56_bench.py)
ROUTE = os.environ.get('COMP_ROUTE') or os.path.join(ROOT, 'tools', 'real', 'routes', 'competition_2026_route.yaml')   # COMP_ROUTE: another route YAML (live-avoid variant)
MAP = os.environ.get('COMP_MAP') or os.path.join(ROOT, 'tools', 'real', 'routes', 'competition_2026_map.yaml')
LANDMARKS = os.environ.get('COMP_LANDMARKS') or os.path.join(ROOT, 'tools', 'real', 'routes', 'competition_2026_landmarks.yaml')
TRACE_COLS = ['t', 'gt_x', 'gt_y', 'gt_yaw', 'gt_roll', 'gt_pitch', 'est_x', 'est_y', 'est_yaw', 'pose_err', 'state', 'wp_name']
NAV_RE = re.compile(r'Navigating to Waypoint \[(\d+)\]: (.*?) \((-?[\d.]+), (-?[\d.]+)\)')
TAIL = {'checkpoint_correction_node.log': r'LiDAR|landmark',
        'task_state_machine_node.log': r'.', 'pose_fix_node.log': r'axis fix|ignored|blocked|pose_fix', 'camera_node.log': r'Perception Event|STOP|Sign|sign',
        'pose_estimator_node.log': r'>>>|rejected|Start heading', 'zone_edge_node.log': r'.', 'local_planner_node.log': r'Soft map|boundary|escape|Escape|detour|Detour|stuck|blocked|No safe|tilt|sensor use'}


class Tail:
    def __init__(self, p): self.p, self.pos, self.buf = p, 0, ''
    def lines(self):
        try:
            with open(self.p, errors='replace') as f:
                f.seek(self.pos); d = f.read(); self.pos = f.tell()
        except OSError:
            return []
        self.buf += d
        *ls, self.buf = self.buf.split('\n')
        return ls


def main():
    out = os.environ.get('ROBUST_RESULTS', os.path.join(HERE, 'results'))
    logs = os.environ.get('S9_LOGS', os.path.join(out, 'logs'))
    os.makedirs(out, exist_ok=True); os.makedirs(logs, exist_ok=True)
    sp = [float(v) for v in os.environ.get('COMP_SPAWN', '0,0,0').split(',')]
    st = [float(v) for v in os.environ.get('COMP_START', '0,0,0').split(',')]
    setup = os.environ.get('COMP_SETUP', 'zr')                 # none = no axis fixes, zr = zone-edge + ramp fixes, zrl = zr + LiDAR landmark fixes, zry = zr + side-tape-line y fix, l = LiDAR landmark fixes only
    fixes = setup in ('zr', 'zrl', 'zry')
    os.environ['IGVC_SIM_SPAWN'] = f'{sp[0]},{sp[1]},{math.radians(sp[2])}'
    wps = [(float(w[0]), float(w[1])) for w in yaml.safe_load(open(ROUTE))['waypoints']]
    length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip([(0.0, 0.0)] + wps, wps))
    timeout = float(os.environ.get('COMP_TIMEOUT_S', length / 0.25 + 240.0))
    zl, zh = '[20,100,100]', '[40,255,255]'
    np_ = {'pose_estimator_node': [f'flow_scale_init:={os.environ.get("S9_FLOW_SCALE_INIT", "1.03")}', f'start_x:={st[0]}', f'start_y:={st[1]}', f'start_yaw:={math.radians(st[2])}'],
           'local_planner_node': ['lane_enabled:=false', 'tape_map_enabled:=false', f'soft_map_file:={MAP}', 'scan_tilt_gate_deg:=3.0', 'traversable_zones:=[0.0,0.0,0.0,0.0]', f"narrow_zones:={os.environ.get('COMP_NARROW_ZONES') or '[0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0]'}"],
           'checkpoint_correction_node': ['scan_match_enabled:=false'] if setup not in ('zrl', 'l') else
               ['scan_match_enabled:=true', f'landmark_map_file:={LANDMARKS}', 'scan_match_slip_block:=true', 'scan_match_search_m:=0.8'] if setup == 'l' else
               ['scan_match_enabled:=true', f'landmark_map_file:={LANDMARKS}', 'scan_match_use_optional:=false', 'scan_match_slip_block:=true', 'scan_match_search_m:=0.8',
                'scan_match_pole_min_features:=1', 'scan_match_pole_min_inliers:=3', 'scan_match_gate_m:=0.10'],
           # sign face box 0.675 m = 1.5 x the 0.45 m default: size and published-range basis scale with it. COMP_CAMERA_PARAMS replaces them ('' = node defaults)
           'camera_node': os.environ.get('COMP_CAMERA_PARAMS', 'stop_size_m:=0.675 sign_range_basis_m:=0.525').split(),
           'task_state_machine_node': [f'route_file:={ROUTE}', 'require_route:=true', f'zone_detect:={os.environ.get("COMP_ZONE_DETECT", "true")}', 'planner_traversable_zones:=[0.0,0.0,0.0,0.0]']
                                      + [q for q in os.environ.get('COMP_TSM_PARAMS', '').split() if q],      # e.g. route_block_map_file:=... (block56_bench.py)
           'zone_edge_node': ['always_armed:=true', f'zone_hsv_low:={zl}', f'zone_hsv_high:={zh}', 'zone_row_fraction:=0.3', 'zone_min_rows:=2'],
           'pose_fix_node': [f'fix_map_file:={MAP}', f'side_fix_enabled:={"true" if setup == "zry" else "false"}']
                             + [v for v in os.environ.get('COMP_POSE_FIX_PARAMS', '').split() if v]}   # COMP_POSE_FIX_PARAMS: extra name:=value for pose_fix_node (test option)
    extra = [('igvc_planning', 'task_state_machine_node'), ('igvc_perception', 'zone_edge_node'), ('igvc_localization', 'slip_detector_node')]
    if fixes:
        extra.append(('igvc_localization', 'pose_fix_node'))
    world = WORLD
    if float(os.environ.get('COMP_BOX_DY', '0')) != 0.0:          # box_vs_softwall: a world variant with the static box moved (written next to the worlds so textures resolve)
        sys.path.insert(0, os.path.join(ROOT, 'tools', 'sim'))
        import competition_world as CW
        world = os.path.join(os.path.dirname(WORLD), f'_variant_comp_box_{os.getpid()}.sdf')
        open(world, 'w').write(CW.build())
    extra_sdf = os.environ.get('COMP_WORLD_EXTRA')               # an SDF snippet (e.g. payload pedestals and objects) inserted into the world
    if extra_sdf:
        base = open(world).read()
        world = os.path.join(os.path.dirname(WORLD), f'_variant_comp_extra_{os.getpid()}.sdf')
        open(world, 'w').write(base.replace('</world>', open(extra_sdf).read() + '</world>', 1))
    gt_models = [m for m in os.environ.get('COMP_GT_MODELS', '').split(',') if m]   # models whose ground truth is logged (objects.csv) and reported
    obj_rows = []
    sim = Sim(stack=True, log_dir=logs, extra_nodes=extra, skip=('lane_estimator_node',), world_file=world, node_params=np_)
    res = dict(box_dy=float(os.environ.get('COMP_BOX_DY', '0')), case=os.environ.get('COMP_CASE', ''), spawn=sp, start=st, setup=setup, fixes=fixes, route_len_m=length, timeout_s=timeout, completed=False)
    rows, evs, fixlog = [], [], []
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = rclpy.create_node('comp_client', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        est = [None]
        n.create_subscription(PoseStamped, '/pose', lambda m: est.__setitem__(0, m), 10)
        n.create_subscription(CheckpointCorrection, '/checkpoint_correction', lambda m: fixlog.append((n.get_clock().now().nanoseconds * 1e-9, m.checkpoint_id, m.x, m.y)), 10)
        img = [None]
        n.create_subscription(Image, '/camera/image_raw', lambda m: img.__setitem__(0, m), qos_profile_sensor_data)
        shot_at = [0.5, 1.5, 2.5, 3.5, 4.5, 5.2]     # top-camera frames while driving the upper leg (y > 5): sign x 5.5 -> 5.0, 4.0, 3.0, 2.0, 1.0, 0.3 m ahead
        os.makedirs(os.path.join(out, 'frames'), exist_ok=True)
        scan = [None]
        scans = []        # one scan every 1.5 sim s with the GT pose: what the LiDAR really sees (landmark map design, scan_hits.py)
        n.create_subscription(LaserScan, '/scan', lambda m: scan.__setitem__(0, m), qos_profile_sensor_data)
        last_scan = [-1e9]
        tails = {}
        state, wpn = 'INIT', ''
        t0 = n.get_clock().now().nanoseconds * 1e-9; w0 = time.time(); last_row = -1e9
        now = lambda: n.get_clock().now().nanoseconds * 1e-9 - t0
        stall_s = float(os.environ.get('COMP_STALL_S', '60'))
        stalled = None
        hooks = None
        if any(os.environ.get(k) for k in ('COMP_SIGNAL', 'COMP_GT_MODELS', 'COMP_CLOUDS', 'COMP_DATA')):
            from comp_hooks import Hooks          # signal cycle, sun changes, object ground truth and dataset recording (finale_bench.py)
            hooks = Hooks(sim, n, now, out, evs)
        while now() < timeout and time.time() - w0 < timeout * 6 + 60 and state not in ('COMPLETED', 'STALLED'):
            rclpy.spin_once(n, timeout_sec=0.04)
            for pth in glob.glob(os.path.join(logs, '*.log')):
                b = os.path.basename(pth)
                if b in TAIL and b not in tails: tails[b] = Tail(pth)
            g = sim.gt.get('igvc_rover')
            if hooks: hooks.step(g, img[0])
            for b, tl in tails.items():
                for ln in tl.lines():
                    if re.search(TAIL[b], ln):
                        evs.append((round(now(), 2), b[:-4], ln.strip()[-220:], round(g[0], 3) if g else '', round(g[1], 3) if g else ''))
                    if b == 'task_state_machine_node.log':
                        m = NAV_RE.search(ln)
                        if m: wpn = m.group(2); state = state if state != 'INIT' else 'NAVIGATE'
                        if 'Fully Completed' in ln: state = 'COMPLETED'
            if g is not None and scan[0] is not None and now() - last_scan[0] > 1.5:
                last_scan[0] = now(); m_ = scan[0]
                scans.append((now(), g[0], g[1], g[3], m_.angle_min, m_.angle_increment, np.array(m_.ranges, dtype=np.float32)))
            if g is not None and g[1] > 5.0 and shot_at and g[0] >= shot_at[0] and img[0] is not None:
                import cv2
                m_ = img[0]; a_ = np.frombuffer(m_.data, np.uint8).reshape(m_.height, m_.width, -1)
                cv2.imwrite(os.path.join(out, 'frames', f'top_camera_x{g[0]:.1f}_sign{5.5 - g[0]:.1f}m_ahead.png'), cv2.cvtColor(a_, cv2.COLOR_RGB2BGR) if m_.encoding == 'rgb8' else a_)
                shot_at.pop(0)
            if gt_models and g is not None and (not obj_rows or now() - obj_rows[-1][0] >= 0.5):
                for mname in gt_models:
                    q = sim.gt.get(mname)
                    if q is not None:
                        obj_rows.append((now(), mname, q[0], q[1], q[2], g[0], g[1], g[2], g[3]))
            if g is None or now() - last_row < 0.1: continue
            last_row = now()
            roll, pitch = rpy_of(g[4])
            e = est[0]
            ex, ey = (e.pose.position.x, e.pose.position.y) if e else ('', '')
            eyaw = 2 * math.atan2(e.pose.orientation.z, e.pose.orientation.w) if e else ''
            pe = math.hypot(ex - g[0], ey - g[1]) if e else ''
            rows.append((now(), g[0], g[1], g[3], roll, pitch, ex, ey, eyaw, pe, state, wpn))
            # stall detector: the ground-truth position moved less than 0.15 m in stall_s sim seconds (the NAV STOP dwell 4 s and the STOP halt 3 s are far shorter)
            k = len(rows) - 1
            while k > 0 and now() - rows[k][0] < stall_s: k -= 1
            if now() > stall_s and now() - rows[k][0] >= stall_s and math.hypot(g[0] - rows[k][1], g[1] - rows[k][2]) < 0.15:
                stalled = dict(t=round(now(), 1), x=round(g[0], 2), y=round(g[1], 2), wp=wpn, pitch_deg=round(math.degrees(pitch), 1), est=(round(ex, 2), round(ey, 2)) if e else None)
                state = 'STALLED'
        res.update(completed=(state == 'COMPLETED'), duration_sim_s=now(), final_state=state, stalled=stalled)
        n.destroy_node()
    finally:
        if 'hooks' in locals() and hooks: hooks.close()
        with open(os.path.join(out, 'trace.csv'), 'w', newline='') as f:
            w = csv.writer(f); w.writerow(TRACE_COLS)
            for r in rows: w.writerow([f'{v:.4f}' if isinstance(v, float) else v for v in r])
        with open(os.path.join(out, 'events.csv'), 'w', newline='') as f:
            w = csv.writer(f); w.writerow(['t', 'source', 'text', 'gt_x', 'gt_y'])
            for r in sorted(evs, key=lambda q: q[0]): w.writerow(r)
        if obj_rows:
            with open(os.path.join(out, 'objects.csv'), 'w', newline='') as f:
                w = csv.writer(f); w.writerow(['t', 'model', 'x', 'y', 'z', 'rover_x', 'rover_y', 'rover_z', 'rover_yaw'])
                for r in obj_rows: w.writerow([f'{v:.4f}' if isinstance(v, float) else v for v in r])
        if scans:
            np.savez_compressed(os.path.join(out, 'scans.npz'), t=[q[0] for q in scans], pose=[q[1:4] for q in scans], amin=scans[0][4], ainc=scans[0][5], ranges=np.array([q[6] for q in scans]))
        res['checkpoint_msgs'] = [dict(t=round(a, 2), id=b, x=round(c, 3), y=round(d, 3)) for a, b, c, d in fixlog]
        write_result(os.path.join(out, 'comp_mission.json'), [res])
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        if world != WORLD:
            try: os.remove(world)
            except OSError: pass
    print('COMP:', res.get('case'), 'completed', res['completed'], 't', round(res.get('duration_sim_s', 0), 1), flush=True)


if __name__ == '__main__':
    main()
