#!/usr/bin/env python3
"""S3 robust dynamic-obstacle suite (competition Stage 5: stop / wait / resume, no contact).

Runs the real perception + planner stack (LiDAR, dynamic_obstacle_node, local_planner_node) on a bare-ground world
that holds only patrolling cylinders (generated variant; igvc_arena.sdf is never edited). The task state machine is NOT in
this stack: it is covered by the full-mission test. Judged on Gazebo ground truth.

Pass = reached goal AND min clearance to every patrolling cylinder >= MIN_CLR (cylinder surface to the rover footprint)
AND roll < 25 deg. Reported (not gated): time the rover waited (speed < 0.05 m/s while a cylinder was within 3 m) and
whether it moved again afterwards (resume).

Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), S3_LOGS=<dir>, argv = substrings of case names to run.
"""
import math, os, re, sys, threading, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from geometry_msgs.msg import PoseStamped
from harness import Sim, write_result
from common import Rc, clearance, rpy_of

ARENA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
MIN_CLR = 0.10
R = 0.25
# The stock arena patrol (TrajectoryFollower, 25 N) never moves: ground friction is mu 0.9 * 5 kg * g = 44 N, and raising the thrust
# makes the cylinder tumble and fly off. So the test moves each cylinder kinematically along its waypoints at an exact speed (set_pose).

# name, [patrols: (name, waypoints, force)], start (x,y,yaw), goal (x,y), timeout_s
CASES = [
 ('crosses path (slow)',      [('dynamic_obstacle', [(6, 1.5), (6, -1.5)], 0.4)],            (0, 0, 0), (14, 0), 120),
 ('crosses path (fast)',      [('dynamic_obstacle', [(6, 1.5), (6, -1.5)], 1.0)],            (0, 0, 0), (14, 0), 120),
 ('crosses close to start',   [('dynamic_obstacle', [(3, 1.5), (3, -1.5)], 0.6)],        (0, 0, 0), (12, 0), 120),
 ('head-on in lane',          [('dynamic_obstacle', [(11, 0), (4, 0)], 0.4)],            (0, 0, 0), (14, 0), 150),
 ('same direction ahead',     [('dynamic_obstacle', [(4, 0), (12, 0)], 0.3)],            (0, 0, 0), (14, 0), 150),
 ('two crossing patrols',     [('dynamic_obstacle', [(5, 1.5), (5, -1.5)], 0.5), ('dynamic_obstacle_2', [(9, -1.5), (9, 1.5)], 0.5)],
                                                                                         (0, 0, 0), (14, 0), 180),
 ('parked in lane (static)',  [('dynamic_obstacle', [(7, 0)], 0.4)],                     (0, 0, 0), (14, 0), 120),
 ('crosses at 45 deg',        [('dynamic_obstacle', [(5, 2), (8, -2)], 0.5)],            (0, 0, 0), (14, 0), 120),
]


def make_world(patrols, tag):
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for pl in list(world.findall('plugin')):
        if 'trajectory-follower' in pl.get('filename', ''):
            world.remove(pl)
    for name, wps, speed in patrols:
        x0, y0 = wps[0]
        wp_xml = ''.join('<waypoint>%.3f %.3f</waypoint>' % w for w in wps)
        plug = ''
        world.append(ET.fromstring(
            '<model name="%s"><pose>%.3f %.3f 0.4 0 0 0</pose><link name="link"><gravity>false</gravity><kinematic>true</kinematic><inertial><mass>5.0</mass><inertia>'
            '<ixx>0.1</ixx><ixy>0</ixy><ixz>0</ixz><iyy>0.1</iyy><iyz>0</iyz><izz>0.1</izz></inertia></inertial>'
            '<collision name="c"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry></collision>'
            '<visual name="v"><geometry><cylinder><radius>%.2f</radius><length>0.8</length></cylinder></geometry>'
            '<material><diffuse>0.9 0.1 0.8 1</diffuse></material></visual></link>%s</model>' % (name, x0, y0, R, R, plug)))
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
        self.patrols = [(nm, [tuple(map(float, w)) for w in wps], float(v)) for nm, wps, v in patrols if len(wps) > 1]

    @staticmethod
    def at(wps, speed, t):
        pts = wps + [wps[0]]
        legs = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])]
        d = (speed * t) % sum(legs)
        for (a, b), L in zip(zip(pts, pts[1:]), legs):
            if d <= L:
                f = d / L if L > 0 else 0.0
                return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
            d -= L
        return pts[0]

    def step(self, t):
        for nm, wps, v in self.patrols:
            x, y = self.at(wps, v, t)
            m = self.Pose(); m.name = nm; m.position.x = x; m.position.y = y; m.position.z = 0.4; m.orientation.w = 1.0
            self.node.request('/world/igvc_arena/set_pose', m, self.Pose, self.Boolean, 200)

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


def run_case(name, patrols, start, goal, timeout_s):
    world = make_world(patrols, name)
    log_dir = os.environ.get('S3_LOGS')
    sim = Sim(stack=True, log_dir=log_dir, world_file=world)
    res = None
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt, world=world); n.spin_for(2)
        names = [p[0] for p in patrols]
        n.teleport(*start); n.wait_sim(2.0)
        wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x, wp.pose.position.y = float(goal[0]), float(goal[1])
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
            tr.append(dict(cyl=[round(circles[0][1][0],2), round(circles[0][1][1],2)] if circles else None, t=n.sim_now() - t0, x=p[0], y=p[1], clr=cl, who=who, roll=roll, dmin=dmin))
            if math.hypot(goal[0] - p[0], goal[1] - p[1]) < 0.45: reached = True; break
        mover.stop()
        n.cmd_pub.publish(__import__('geometry_msgs.msg', fromlist=['Twist']).Twist())
        # speed from ground-truth positions over 0.5 s windows
        waited = 0.0; last_wait_t = None
        for i in range(1, len(tr)):
            dt = tr[i]['t'] - tr[i - 1]['t']
            if dt <= 0: continue
            v = math.hypot(tr[i]['x'] - tr[i - 1]['x'], tr[i]['y'] - tr[i - 1]['y']) / dt
            if v < 0.05 and tr[i]['dmin'] < 3.0:
                waited += dt; last_wait_t = tr[i]['t']
        moved_after = bool(reached and tr and last_wait_t is not None and tr[-1]['t'] - last_wait_t > 0.5)
        last = tr[-1] if tr else None
        res = dict(case=name, reached=reached, final_err=math.hypot(goal[0] - last['x'], goal[1] - last['y']) if last else -1,
                   min_clearance=min(q['clr'] for q in tr) if tr else -1, clr_obstacle=min(tr, key=lambda q: q['clr'])['who'] if tr else None,
                   max_abs_roll_deg=math.degrees(max(abs(q['roll']) for q in tr)) if tr else 0,
                   waited_s=waited, resumed=bool(moved_after) if last_wait_t is not None else None,
                   duration_sim_s=last['t'] if last else 0)
        if tr:
            w = min(tr, key=lambda q: q['clr']); i = tr.index(w)
            res['worst'] = [dict(t=round(q['t'], 2), x=round(q['x'], 2), y=round(q['y'], 2), clr=round(q['clr'], 3), dmin=round(q['dmin'], 2), cyl=q.get('cyl')) for q in tr[max(0, i - 12):i + 3]]
        res['trace'] = [dict(t=round(q['t'],1), x=round(q['x'],2), y=round(q['y'],2), dmin=round(q['dmin'],2), cyl=q.get('cyl')) for q in tr[::25]]
        res['passed'] = bool(reached and res['min_clearance'] >= MIN_CLR and res['max_abs_roll_deg'] < 25)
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
    for name, patrols, start, goal, tmo in CASES:
        if only and not any(o in name for o in only): continue
        r = run_case(name, patrols, start, goal, tmo)
        out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: reached={r['reached']} err={r['final_err']:.2f} "
              f"clr={r['min_clearance']:.2f}({r['clr_obstacle']}) waited={r['waited_s']:.1f}s resumed={r['resumed']} "
              f"roll={r['max_abs_roll_deg']:.1f} t={r['duration_sim_s']:.0f}s", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's3_dynamic.json'), out)
    print(f"S3: {sum(r['passed'] for r in out)}/{len(out)} passed")


if __name__ == '__main__':
    main()
