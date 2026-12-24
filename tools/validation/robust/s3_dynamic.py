#!/usr/bin/env python3
"""S3 robust dynamic-obstacle suite (competition Stage 5: stop / wait / resume, no contact).

Runs the real perception + planner stack (LiDAR, dynamic_obstacle_node, local_planner_node) on a bare-ground world
that holds only moving cylinders (generated variant; igvc_arena.sdf is never edited). The task state machine is NOT in
this stack: it is covered by the full-mission test. Judged on Gazebo ground truth.

Case families (see archive/2026-12-06/docs/PLAN_NEXT_PHASE.md phase 1 for the feasibility arithmetic):
  yield:  a mover crosses the rover's path ONCE and parks outside the corridor, so stop-wait-resume is a physically fair test.
  avoid:  the mover ends up (or stays) in the rover's lane: waiting cannot clear it, the rover has to go around.
  stress: a mover patrols back and forth forever (the arena's own Stage 5 behaviour). Waiting alone may be infeasible, so these are
          reported but judged only on FAULTS: contact while the rover itself is moving (> 0.05 m/s). Contact by a mover that rams a
          stationary rover is reported as 'rammed' and does not count as a fault.
Every case runs on a taped straight path (white tape right, yellow tape left, centres at y = +-LANE_HALF, as the arena course tape) and
the lane estimator runs, as on the rover. The rover must stay on the path while it avoids: lane_out = how far the footprint went past
a tape centre line; any lane_out > 0 is a FAIL in every family. Avoid-family obstacles sit near one tape so a pass inside the tape
exists on the other side (lane 1.76 m, rover 0.733 m: a centred 0.5 m obstacle leaves no pass; decision 2026-12-03).
Pass (yield and avoid) = reached goal AND min clearance to every cylinder >= MIN_CLR (cylinder surface to the rover footprint)
AND roll < 25 deg AND lane_out == 0. Static cases also need waited <= STATIC_MAX_WAIT_S (a static object is passed, not stared at). Pass (stress) = reached goal AND no fault AND roll < 25 deg. The limits are never relaxed to make a case pass.
Reported (not gated): time the rover waited (speed < 0.05 m/s while a cylinder was within 3 m) and whether it moved again afterwards.

Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), S3_LOGS=<dir>, argv = substrings of case names to run.
"""
import math, os, re, sys, threading, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from geometry_msgs.msg import PoseStamped
from harness import Sim, write_result
from common import Rc, clearance, rpy_of, ROVER_HX, ROVER_HY

ARENA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
MIN_CLR = 0.10
LANE_HALF = 0.88          # m: tape centre lines (ASSUMED arena lane, tools/sim/gen_course_tape.py HALF_LANE)
STATIC_MAX_WAIT_S = 2.0
R = 0.25
# The stock arena patrol (TrajectoryFollower, 25 N) never moves: ground friction is mu 0.9 * 5 kg * g = 44 N, and raising the thrust
# makes the cylinder tumble and fly off. So the test moves each cylinder kinematically along its waypoints at an exact speed (set_pose).

# name, [patrols: (name, waypoints, speed m/s[, loop])], start (x,y,yaw), goal (x,y), timeout_s.  loop defaults to True; loop=False = one-shot:
# the mover walks the waypoints once and stays at the last one.
CASES = [
 # --- yield: cross once, then park outside the corridor (|y| > 2.2) ---
 ('yield: crosses path (slow)',     [('dynamic_obstacle', [(6, 1.5), (6, -2.5)], 0.4, False)],  (0, 0, 0), (14, 0), 120),
 ('yield: crosses path (fast)',     [('dynamic_obstacle', [(6, 1.5), (6, -2.5)], 1.0, False)],  (0, 0, 0), (14, 0), 120),
 ('yield: crosses close to start',  [('dynamic_obstacle', [(3, 1.5), (3, -2.5)], 0.6, False)],  (0, 0, 0), (12, 0), 120),
 ('yield: crosses at 45 deg',       [('dynamic_obstacle', [(5, 2), (9, -3)], 0.5, False)],      (0, 0, 0), (14, 0), 120),
 ('yield: two movers in sequence',  [('dynamic_obstacle', [(5, 1.5), (5, -2.5)], 0.5, False), ('dynamic_obstacle_2', [(9, -2.5), (9, 1.5)], 0.5, False)],
                                                                                              (0, 0, 0), (14, 0), 180),
 # --- avoid: the mover ends in (or stays in) the lane, near one tape: a pass INSIDE the tape exists on the other side ---
 ('avoid: head-on in lane',         [('dynamic_obstacle', [(11, -0.55), (5, -0.55)], 0.4, False)], (0, 0, 0), (14, 0), 150),
 ('avoid: same direction ahead',    [('dynamic_obstacle', [(4, 0.55), (12, 0.55)], 0.3, False)],   (0, 0, 0), (14, 0), 150),
 ('avoid: parked in lane (static)', [('dynamic_obstacle', [(7, -0.55)], 0.4)],                     (0, 0, 0), (14, 0), 120),
 ('avoid: parked left (static)',    [('dynamic_obstacle', [(7, 0.55)], 0.4)],                      (0, 0, 0), (14, 0), 120),
 # --- stress: back-and-forth patrols, judged on faults only ---
 ('stress: patrol 0.4 m/s (3.4 m leg)', [('dynamic_obstacle', [(6, 2.0), (6, -1.4)], 0.4)],     (0, 0, 0), (14, 0), 150),
 # --- segment (Block 2, 2026-12-23): route with ONE tagged "Dynamic zone" leg (tools/real/routes/block2_dynamic_segment.yaml). The goal is
 # the route's waypoint list; the planner gets the route as mover_zone_route_file, so movers are handled only on the leg to (12, 0).
 # A crossing patrol at x 7 (wait-and-dash) and a head-on mover along the lane near the right tape (yield / pass as a static obstacle).
 ('segment: plain lane, no movers (false-stop check)', [], (0, 0, 0), 'block2_dynamic_segment.yaml', 120),
 ('segment: crossing patrol + head-on mover', [('dynamic_obstacle', [(7, 1.8), (7, -1.8)], 0.35), ('dynamic_obstacle_2', [(16, -0.5), (9.5, -0.5)], 0.3, False)],
                                                                                              (0, 0, 0), 'block2_dynamic_segment.yaml', 220),
 # 'stress: patrol 0.8 m/s' removed (user decision 2026-12-04): a mover faster than the rover's 0.6 m/s top speed is out of scope
]


def make_world(patrols, tag):
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for pl in list(world.findall('plugin')):
        if 'trajectory-follower' in pl.get('filename', ''):
            world.remove(pl)
    for name, wps, speed, *_loop in patrols:
        x0, y0 = wps[0]
        wp_xml = ''.join('<waypoint>%.3f %.3f</waypoint>' % w for w in wps)
        plug = ''
        world.append(ET.fromstring(
            '<model name="%s"><pose>%.3f %.3f 0.4 0 0 0</pose><link name="link"><gravity>false</gravity><kinematic>true</kinematic><inertial><mass>5.0</mass><inertia>'
            '<ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>'
            '<collision name="c"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry></collision>'
            '<visual name="v"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry>'
            '<material><diffuse>0.9 0.1 0.8 1</diffuse></material></visual></link>%s</model>' % (name, x0, y0, R, R, plug)))
    world.append(ET.fromstring(
        '<model name="s3_lane_tape"><static>true</static><pose>7 0 0.004 0 0 0</pose><link name="link">'
        '<visual name="tape_l"><pose>0 %.3f 0 0 0 0</pose><geometry><box><size>20 0.09 0.005</size></box></geometry>'
        '<material><diffuse>0.98 0.85 0.05 1</diffuse></material></visual>'
        '<visual name="tape_r"><pose>0 %.3f 0 0 0 0</pose><geometry><box><size>20 0.09 0.005</size></box></geometry>'
        '<material><diffuse>0.98 0.98 0.98 1</diffuse></material></visual></link></model>' % (LANE_HALF, -LANE_HALF)))
    path = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '_variant_s3_%s_%d.sdf' % (re.sub(r'\W+', '_', tag), os.getpid()))
    tree.write(path)
    return path


class Mover:
    """Moves static cylinders along looping waypoint paths at a fixed speed using Gazebo's set_pose service (sim-time driven)."""
    def __init__(self, patrols):
        from gz.transport13 import Node
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.boolean_pb2 import Boolean
        self.node, self.Pose, self.Boolean = Node(), Pose, Boolean
        # patrol = (name, waypoints, speed[, loop[, z]]); z = model centre height (default 0.4 = the arena cylinder, 0.8 m tall)
        self.patrols = [(nm, [tuple(map(float, w)) for w in wps], float(v), (rest[0] if rest else True), (rest[1] if len(rest) > 1 else 0.4)) for nm, wps, v, *rest in patrols if len(wps) > 1]

    @staticmethod
    def at(wps, speed, t, loop=True):
        pts = wps + [wps[0]] if loop else list(wps)
        legs = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])]
        total = sum(legs)
        d = (speed * t) % total if loop else min(speed * t, total)
        for (a, b), L in zip(zip(pts, pts[1:]), legs):
            if d <= L:
                f = d / L if L > 0 else 0.0
                return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
            d -= L
        return pts[-1]

    def step(self, t):
        for nm, wps, v, loop, z in self.patrols:
            x, y = self.at(wps, v, t, loop)
            m = self.Pose(); m.name = nm; m.position.x = x; m.position.y = y; m.position.z = z; m.orientation.w = 1.0
            self.node.request('/world/igvc_arena/set_pose', m, self.Pose, self.Boolean, 5)   # 5 ms: the pose is applied without the reply; 200 ms per call made every mover move in ~0.4 s steps (2026-12-23)

    def start(self):
        """Move the cylinders from their own thread at ~100 Hz of wall time, driven by Gazebo's simulation clock, so a slow test loop
        cannot make them jump."""
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        self.t_sim, self.t0, self.running = None, None, True
        def cb(msg): self.t_sim = msg.sim_time.sec + msg.sim_time.nsec * 1e-9
        self.node.subscribe(WorldStatistics, '/world/igvc_arena/stats', cb)
        def loop():
            while self.running:
                if self.t_sim is not None:
                    if self.t0 is None: self.t0 = self.t_sim
                    self.step(self.t_sim - self.t0)
                time.sleep(0.01)
        self.th = threading.Thread(target=loop, daemon=True); self.th.start()

    def stop(self):
        self.running = False


ROUTES = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'real', 'routes')


def run_case(name, patrols, start, goal, timeout_s, idx=0):
    # goal = (x, y), or the file name of a route in tools/real/routes: its waypoints are driven in order; with S3_ZONES=1 the planner also
    # gets the file as mover_zone_route_file (movers only on the "Dynamic zone" legs; default: movers everywhere, the rover default)
    route = None
    if isinstance(goal, str):
        import yaml
        route = os.path.abspath(os.path.join(ROUTES, goal))
        with open(route) as f_:
            goals = [(float(w[0]), float(w[1])) for w in yaml.safe_load(f_)['waypoints']]
    else:
        goals = [goal]
    goal = goals[-1]
    world = make_world(patrols, name)
    log_dir = os.environ.get('S3_LOGS')
    if log_dir:
        log_dir = os.path.join(log_dir, '%02d_%s' % (idx, re.sub(r'[^a-z0-9]+', '_', name.lower()).strip('_')))
        os.makedirs(log_dir, exist_ok=True)
    sim = Sim(stack=True, log_dir=log_dir, world_file=world, extra_nodes=[('igvc_perception', 'lane_estimator_node')],
              # obstacle suite: the estimator starts calibrated to the sim flow sensor (sim_flow_sensor_node flow_scale_err 0.03), so a
              # miss is avoidance, not the deliberate sensor error (user 2026-12-03). Test-only: the rover config is unchanged.
              node_params=dict({'pose_estimator_node': ['flow_scale_init:=1.03']},
                               **({'local_planner_node': ['mover_zone_route_file:=' + route]} if route and os.environ.get('S3_ZONES') == '1' else {}),
                               **({'dynamic_obstacle_node': ['debug_dump_file:=' + os.environ['S3_TRACKER_DUMP']]} if os.environ.get('S3_TRACKER_DUMP') else {})))
    res = None
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt, world=world); n.spin_for(2)
        names = [p[0] for p in patrols]
        n.teleport(*start); n.wait_sim(2.0)
        gi = 0
        wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x, wp.pose.position.y = float(goals[0][0]), float(goals[0][1])
        mover = Mover(patrols); mover.start()
        tr = []; t0 = n.sim_now(); w0 = time.time(); reached = False
        while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 10:
            wp.header.stamp = n.get_clock().now().to_msg(); n.wp_pub.publish(wp)
            rclpy.spin_once(n, timeout_sec=0.04)
            p = n.rover()
            if p is None: continue
            circles = [(nm, (q[0], q[1], R)) for nm in names for q in [sim.gt.get(nm)] if q]
            cl, who = clearance((p[0], p[1], p[3]), [], circles)
            roll, _ = rpy_of(p[4])
            dmin = min([math.hypot(c[1][0] - p[0], c[1][1] - p[1]) for c in circles] or [99])
            cy_, sy_ = math.cos(p[3]), math.sin(p[3])
            lane_out = max(abs(p[1] + ax * ROVER_HX * sy_ + ay * ROVER_HY * cy_) for ax in (-1, 1) for ay in (-1, 1)) - LANE_HALF
            tr.append(dict(lane_out=lane_out, cyl=[round(circles[0][1][0],2), round(circles[0][1][1],2)] if circles else None, t=n.sim_now() - t0, x=p[0], y=p[1], clr=cl, who=who, roll=roll, dmin=dmin))
            if gi < len(goals) - 1 and math.hypot(goals[gi][0] - p[0], goals[gi][1] - p[1]) < 0.45:
                gi += 1; wp.pose.position.x, wp.pose.position.y = float(goals[gi][0]), float(goals[gi][1])
                print(f'[{n.sim_now() - t0:.1f}s] waypoint {gi}: {goals[gi]}', flush=True)
            if gi == len(goals) - 1 and math.hypot(goal[0] - p[0], goal[1] - p[1]) < 0.45: reached = True; break
        mover.stop()
        _e = n.est.pose.position if getattr(n, 'est', None) is not None else None
        _g = n.rover()
        est_err = math.hypot(_e.x - _g[0], _e.y - _g[1]) if (_e is not None and _g is not None) else -1.0
        n.cmd_pub.publish(__import__('geometry_msgs.msg', fromlist=['Twist']).Twist())
        # speed from ground-truth positions over 0.5 s windows
        waited = 0.0; last_wait_t = None
        for i in range(1, len(tr)):
            dt = tr[i]['t'] - tr[i - 1]['t']
            if dt <= 0: continue
            # 0.5 s window (as the fault counter): the ground-truth pose updates slower than this loop samples it, so consecutive
            # samples often repeat a position and a per-sample speed read 0 while the rover drove (2026-12-03: 'waited 14 s' in a
            # 31 s run that needs 23 s of driving). The limit is unchanged; only the measurement is fixed.
            j = i
            while j > 0 and tr[i]['t'] - tr[j]['t'] < 0.5: j -= 1
            dtw = tr[i]['t'] - tr[j]['t']
            v = math.hypot(tr[i]['x'] - tr[j]['x'], tr[i]['y'] - tr[j]['y']) / dtw if dtw > 0.2 else 1.0
            if v < 0.05 and tr[i]['dmin'] < 3.0:
                waited += dt; last_wait_t = tr[i]['t']
        # stops: time the rover stood (< 0.05 m/s over 0.5 s) after its first 3 s, anywhere (a false stop on a lane with no movers shows here)
        stops = 0.0
        for i in range(1, len(tr)):
            j = i
            while j > 0 and tr[i]['t'] - tr[j]['t'] < 0.5: j -= 1
            dtw = tr[i]['t'] - tr[j]['t']
            if tr[i]['t'] > 3.0 and dtw > 0.2 and math.hypot(tr[i]['x'] - tr[j]['x'], tr[i]['y'] - tr[j]['y']) / dtw < 0.05:
                stops += tr[i]['t'] - tr[i - 1]['t']
        moved_after = bool(reached and tr and last_wait_t is not None and tr[-1]['t'] - last_wait_t > 0.5)
        last = tr[-1] if tr else None
        res = dict(est_err=est_err, case=name, reached=reached, final_err=math.hypot(goal[0] - last['x'], goal[1] - last['y']) if last else -1,
                   min_clearance=min(q['clr'] for q in tr) if tr else -1, clr_obstacle=min(tr, key=lambda q: q['clr'])['who'] if tr else None,
                   max_abs_roll_deg=math.degrees(max(abs(q['roll']) for q in tr)) if tr else 0,
                   waited_s=waited, stopped_s=stops, resumed=bool(moved_after) if last_wait_t is not None else None,
                   duration_sim_s=last['t'] if last else 0,
                   lane_out=max([q['lane_out'] for q in tr] + [0.0]) if tr else 0.0)
        if tr:
            w = min(tr, key=lambda q: q['clr']); i = tr.index(w)
            res['worst'] = [dict(t=round(q['t'], 2), x=round(q['x'], 2), y=round(q['y'], 2), clr=round(q['clr'], 3), dmin=round(q['dmin'], 2), cyl=q.get('cyl')) for q in tr[max(0, i - 12):i + 3]]
        res['trace'] = [dict(t=round(q['t'],1), x=round(q['x'],2), y=round(q['y'],2), dmin=round(q['dmin'],2), cyl=q.get('cyl')) for q in tr[::25]]
        # fault = contact while the rover itself is moving (> 0.05 m/s over a 0.5 s window); 'rammed' = contact while it stands still
        faults = rammed = 0; j = 0
        for i in range(len(tr)):
            while j < i and tr[i]['t'] - tr[j]['t'] > 0.5: j += 1
            dtw = tr[i]['t'] - tr[j]['t']
            v = math.hypot(tr[i]['x'] - tr[j]['x'], tr[i]['y'] - tr[j]['y']) / dtw if dtw > 0.2 else 0.0
            if tr[i]['clr'] < MIN_CLR:
                if v > 0.05: faults += 1
                else: rammed += 1
        res['faults'] = faults; res['rammed'] = rammed
        if name.startswith('stress'):
            res['passed'] = bool(reached and faults == 0 and res['max_abs_roll_deg'] < 25 and res['lane_out'] <= 0.0)
        else:
            res['passed'] = bool(reached and res['min_clearance'] >= MIN_CLR and res['max_abs_roll_deg'] < 25 and res['lane_out'] <= 0.0
                                 and not ('static' in name and waited > STATIC_MAX_WAIT_S)
                                 and not ('no movers' in name and stops > 1.0))
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        try: os.remove(world)
        except OSError: pass
    return res


def main():
    only = sys.argv[1:]; out = []
    for idx, (name, patrols, start, goal, tmo) in enumerate(CASES):
        if only and not any(o in name for o in only): continue
        r = run_case(name, patrols, start, goal, tmo, idx)
        out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: reached={r['reached']} err={r['final_err']:.2f} "
              f"clr={r['min_clearance']:.2f}({r['clr_obstacle']}) waited={r['waited_s']:.1f}s stopped={r['stopped_s']:.1f}s resumed={r['resumed']} "
              f"est_err={r['est_err']:.2f} lane_out={r['lane_out']:.2f} faults={r['faults']} rammed={r['rammed']} roll={r['max_abs_roll_deg']:.1f} t={r['duration_sim_s']:.0f}s", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's3_dynamic.json'), out)
    for fam in ('yield', 'avoid', 'stress', 'segment'):
        rr = [r for r in out if r['case'].startswith(fam)]
        if rr: print(f"S3 {fam}: {sum(r['passed'] for r in rr)}/{len(rr)} passed", flush=True)
    print(f"S3: {sum(r['passed'] for r in out)}/{len(out)} passed")


if __name__ == '__main__':
    main()
