#!/usr/bin/env python3
"""S8 endurance: 3 minutes of continuous path following with the full autonomy stack, judged on Gazebo ground truth.

The rover is teleported to the start of a closed rectangular loop in a free part of the arena (south of the course, every
waypoint, edge and corner >= 1 m from every static obstacle in igvc_arena.sdf; checked at start-up, the test aborts if not) and
/target_waypoint is fed one corner at a time. The next corner is sent as soon as the GROUND-TRUTH distance to the current one is
below ADVANCE_TOL (0.45 m), so the planner never stops at a corner. The task state machine is NOT running (this test owns /target_waypoint).

Pass = DURATION_S (180 s) of SIMULATION time completed AND no stall longer than 15 s (ground-truth speed < 0.05 m/s, 0.5 s window)
AND min clearance to static obstacles (and the arena mover) >= 0.07 m AND |roll| < 25 deg AND local_planner_node still in the ROS graph.
Reported: laps, mean speed, worst clearance, longest stall.

Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), S8_LOGS=<dir> (node logs), ROBUST_RESULTS, S8_DURATION_S (default 180, for quick
trial runs only; the gate always uses the value in force), argv = substrings of case names to run.
"""
import math, os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from harness import Sim, write_result
from common import Rc, clearance, rpy_of

DURATION_S = float(os.environ.get('S8_DURATION_S', '180'))
ADVANCE_TOL = 0.45          # m, ground truth
MAX_STALL_S = 15.0
STALL_SPEED = 0.05          # m/s
MIN_CLR = 0.07              # m (the planner's own safety margin)
MAX_ROLL_DEG = 25.0
STATIC_MARGIN = 1.0         # m: loop corners/edges must be at least this far from any static obstacle

# name, loop corners (counter-clockwise, rover starts at corner 0 heading to corner 1)
CASES = [
 ('loop 8x5 m south of course', [(3.0, -7.0), (11.0, -7.0), (11.0, -12.0), (3.0, -12.0)]),
 # L-shaped loop: the concave corner (7, -9.5) gives a LEFT turn; the others are right turns (Stage 1: left AND right turns)
 ('L loop left and right turns', [(3.0, -7.0), (11.0, -7.0), (11.0, -12.0), (7.0, -12.0), (7.0, -9.5), (3.0, -9.5)]),
]


def loop_free_check(corners, obstacles):
    """Smallest distance from the closed polyline (sampled every 0.25 m) to any static obstacle surface."""
    best = 1e9
    pts = corners + [corners[0]]
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        n = max(1, int(math.hypot(bx - ax, by - ay) / 0.25))
        for i in range(n + 1):
            x, y = ax + (bx - ax) * i / n, ay + (by - ay) * i / n
            for o in obstacles:
                if o['kind'] == 'circle':
                    d = max(0.0, math.hypot(o['x'] - x, o['y'] - y) - o['r'])
                else:
                    c, s = math.cos(-o['yaw']), math.sin(-o['yaw'])
                    lx, ly = c * (x - o['x']) - s * (y - o['y']), s * (x - o['x']) + c * (y - o['y'])
                    d = math.hypot(max(0.0, abs(lx) - o['hx']), max(0.0, abs(ly) - o['hy']))
                best = min(best, d)
    return best


def run_case(name, corners):
    log_dir = os.environ.get('S8_LOGS')
    if log_dir: os.makedirs(log_dir, exist_ok=True)
    sim = Sim(stack=True, log_dir=log_dir)
    res = None
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt); n.spin_for(2)
        free = loop_free_check(corners, n.obstacles)
        if free < STATIC_MARGIN:
            raise RuntimeError(f'loop is only {free:.2f} m from a static obstacle (< {STATIC_MARGIN} m): pick another loop')
        (x0, y0), (x1, y1) = corners[0], corners[1]
        n.teleport(x0, y0, math.atan2(y1 - y0, x1 - x0)); n.wait_sim(1.0)
        wp = PoseStamped(); wp.header.frame_id = 'odom'
        idx, laps, tr = 1, 0, []
        t0 = n.sim_now(); w0 = time.time(); wall_cap = DURATION_S * 8 + 60
        while n.sim_now() - t0 < DURATION_S and time.time() - w0 < wall_cap:
            gx, gy = corners[idx]
            wp.pose.position.x, wp.pose.position.y = float(gx), float(gy)
            wp.header.stamp = n.get_clock().now().to_msg(); n.wp_pub.publish(wp)
            rclpy.spin_once(n, timeout_sec=0.04)
            p = n.rover()
            if p is None: continue
            x, y, yaw = p[0], p[1], p[3]
            roll, _ = rpy_of(p[4])
            cl, who = clearance((x, y, yaw), n.obstacles, n.dyn_circle())
            tr.append(dict(t=n.sim_now() - t0, x=x, y=y, clr=cl, who=who, roll=roll, idx=idx))
            if math.hypot(gx - x, gy - y) < ADVANCE_TOL:
                idx = (idx + 1) % len(corners)
                if idx == 1: laps += 1
        completed_s = tr[-1]['t'] if tr else 0.0
        n.cmd_pub.publish(Twist())
        n.spin_for(1.0)
        planner_alive = 'local_planner_node' in [nm for nm in n.get_node_names()]
        # ground-truth speed over >= 0.5 s windows; longest run of speed < STALL_SPEED
        stall_run = longest = 0.0; j = 0; dist = 0.0; stall_at = None; run_start = None
        for i in range(1, len(tr)):
            dist += math.hypot(tr[i]['x'] - tr[i - 1]['x'], tr[i]['y'] - tr[i - 1]['y'])
            while j < i - 1 and tr[i]['t'] - tr[j]['t'] > 0.5: j += 1
            dtw = tr[i]['t'] - tr[j]['t']
            if dtw < 0.2: continue
            v = math.hypot(tr[i]['x'] - tr[j]['x'], tr[i]['y'] - tr[j]['y']) / dtw
            if v < STALL_SPEED:
                if run_start is None: run_start = tr[j]['t']
                stall_run = tr[i]['t'] - run_start
                if stall_run > longest: longest, stall_at = stall_run, run_start
            else:
                run_start = None
        worst = min(tr, key=lambda q: q['clr']) if tr else None
        res = dict(case=name, duration_target_s=DURATION_S, completed_sim_s=completed_s, laps=laps,
                   distance_m=dist, mean_speed_mps=dist / completed_s if completed_s > 0 else 0.0,
                   worst_clearance=min(worst['clr'], 9.99) if worst else -1, clr_obstacle=worst['who'] if worst else None,
                   longest_stall_s=longest, longest_stall_start_s=stall_at,
                   max_abs_roll_deg=math.degrees(max(abs(q['roll']) for q in tr)) if tr else 0.0,
                   planner_alive=planner_alive, loop_static_margin_m=free,
                   trace=[dict(t=round(q['t'], 1), x=round(q['x'], 2), y=round(q['y'], 2), idx=q['idx']) for q in tr[::50]])
        res['passed'] = bool(completed_s >= DURATION_S - 0.5 and longest <= MAX_STALL_S and res['worst_clearance'] >= MIN_CLR
                             and res['max_abs_roll_deg'] < MAX_ROLL_DEG and planner_alive)
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
    return res


def main():
    only = sys.argv[1:]; out = []
    for name, corners in CASES:
        if only and not any(o in name for o in only): continue
        r = run_case(name, corners); out.append(r)
        print(f"[{'PASS' if r['passed'] else 'FAIL'}] {name}: sim={r['completed_sim_s']:.0f}/{r['duration_target_s']:.0f}s laps={r['laps']} "
              f"mean_speed={r['mean_speed_mps']:.2f}m/s worst_clr={r['worst_clearance']:.2f}({r['clr_obstacle']}) "
              f"longest_stall={r['longest_stall_s']:.1f}s(limit {MAX_STALL_S:.0f}) roll={r['max_abs_roll_deg']:.1f} planner_alive={r['planner_alive']}", flush=True)
    write_result(os.path.join(os.environ.get('ROBUST_RESULTS', os.path.join(os.path.dirname(__file__), 'results')), 's8_endurance.json'), out)
    print(f"S8: {sum(r['passed'] for r in out)}/{len(out)} passed")


if __name__ == '__main__':
    main()
