"""S1c: lane-following on a generated complex course (straights, left/right curves, S-bend), no obstacles, in colour variants.

The world is the arena with everything removed except the ground; a lane (two tapes, optional fill between them) is generated from a
turtle spec, so the course can be changed freely. The rover is steered along the centre line by waypoints ~LOOKAHEAD m ahead that are
pushed BIAS m sideways on purpose (emulating localisation drift). Pass = rover reaches the end of the course AND the ground-truth
distance to the centre line stays below LAT_LIMIT (0.88 half lane - 0.3665 footprint half width - 0.045 tape = 0.47) except in the last
END_ZONE metres. BIAS 0 shows whether the camera hurts; a BIAS above the limit can only pass if the camera pulls the rover back.

Usage: s1c_lane_course.py [variant ...]    env: S1C_BIASES=0,0.6 (default)  S1C_NOLANE=1 (camera off)  S1C_LANE2=1 (new estimator, default on)
       S1C_COURSE=<name>  S1C_LOGS=<dir>  S1C_DUMP=<prefix> (trace json)  S1C_ORACLE=1 (diagnostic: true lane offset, no camera)
"""
import math, os, re, sys, time
import xml.etree.ElementTree as ET
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim, write_result
from common import Rc

ARENA = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
HALF_W, LAT_LIMIT, END_ZONE, STEP = 0.88, 0.47, 0.8, 0.1
LOOKAHEAD = float(os.environ.get('S1C_LOOKAHEAD', '1.8'))
ORACLE = bool(os.environ.get('S1C_ORACLE'))     # diagnostic only: feed the planner the TRUE lane offset instead of the camera

# turtle spec: ('S', metres) | ('L', degrees, radius) | ('R', degrees, radius). Radii >= 2.5 m (camera sees ~2.4 m ahead).
COURSES = {
    'mixed': dict(start=(-9.0, -7.0, 0.0), spec=[('S', 3.0), ('L', 90, 3.0), ('S', 2.0), ('R', 90, 3.0), ('R', 60, 2.5), ('L', 60, 2.5), ('S', 3.0)]),
    'sbend': dict(start=(-9.0, 0.0, 0.0), spec=[('S', 2.0), ('L', 45, 4.0), ('R', 90, 4.0), ('L', 45, 4.0), ('S', 2.0)]),
    'uturn': dict(start=(-6.0, -5.0, 0.0), spec=[('S', 3.0), ('L', 180, 2.5), ('S', 3.0)]),
}

# name: ground RGB or None, fill (between the tapes) RGB or None, left tape RGB, right tape RGB
YEL, BLU, WHT, RED = (0.98, 0.85, 0.05), (0.05, 0.45, 0.98), (0.98, 0.98, 0.98), (0.95, 0.12, 0.12)
VARIANTS = {
    'default (bare grass, yellow/blue)': (None, None, YEL, BLU),
    'dark carpet in, yellow/white':      (None, (0.12, 0.12, 0.14), YEL, WHT),
    'same dark in/out':                  ((0.12, 0.12, 0.14), (0.12, 0.12, 0.14), WHT, WHT),
    'same light in/out':                 ((0.80, 0.80, 0.78), (0.80, 0.80, 0.78), (0.30, 0.30, 0.30), (0.30, 0.30, 0.30)),
    'same green in/out':                 ((0.35, 0.55, 0.35), (0.35, 0.55, 0.35), WHT, WHT),
    'sand out, blue in':                 ((0.80, 0.70, 0.40), (0.10, 0.20, 0.70), WHT, WHT),
    'red clay, grey in':                 ((0.60, 0.25, 0.15), (0.45, 0.45, 0.48), WHT, YEL),
    'light ground, dark in':             ((0.85, 0.85, 0.80), (0.10, 0.10, 0.12), WHT, WHT),
}


def centreline(start, spec, ds=STEP):
    """Dense list of (x, y, heading) at spacing ds."""
    x, y, h = start; pts = [(x, y, h)]
    for seg in spec:
        if seg[0] == 'S':
            n = max(1, int(round(seg[1] / ds)))
            for _ in range(n):
                x += ds * math.cos(h); y += ds * math.sin(h); pts.append((x, y, h))
        else:
            sgn = 1.0 if seg[0] == 'L' else -1.0
            ang, rad = math.radians(seg[1]), seg[2]
            n = max(1, int(round(ang * rad / ds))); dh = sgn * ang / n
            for _ in range(n):
                h += dh; x += ds * math.cos(h - dh / 2); y += ds * math.sin(h - dh / 2); pts.append((x, y, h))
    return pts


def _col(c): return '%.3f %.3f %.3f 1' % tuple(c)


def make_world(name, course, variant, out_dir=None):
    ground, fill, tl, tr = variant
    tree = ET.parse(ARENA); world = tree.getroot().find('world')
    for m in list(world.findall('model')):
        if m.get('name') != 'ground_plane':
            world.remove(m)
    for pl in list(world.findall('plugin')):                          # trajectory follower belongs to the removed patrol obstacle
        if 'trajectory-follower' in pl.get('filename', ''):
            world.remove(pl)
    if ground:
        mat = world.find("model[@name='ground_plane']/link/visual/material")
        for tag in ('ambient', 'diffuse'): mat.find(tag).text = _col(ground)
    pts = centreline(COURSES[course]['start'], COURSES[course]['spec'])[::3]       # 0.3 m pieces
    parts = []
    for i, (x, y, h) in enumerate(pts):
        nx, ny = -math.sin(h), math.cos(h)
        if fill:
            parts.append(('f%d' % i, x, y, h, 0.0, 0.40, 2 * HALF_W, 0.003, 0.0016, fill))
        parts.append(('l%d' % i, x + HALF_W * nx, y + HALF_W * ny, h, 0, 0.45, 0.09, 0.005, 0.0025, tl))
        parts.append(('r%d' % i, x - HALF_W * nx, y - HALF_W * ny, h, 0, 0.45, 0.09, 0.005, 0.0025, tr))
    vis = ''.join('<visual name="%s"><pose>%.4f %.4f %.4f 0 0 %.4f</pose><geometry><box><size>%.3f %.3f %.4f</size></box></geometry>'
                  '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>' % (n, px, py, z, h, L, W, T, _col(c), _col(c))
                  for n, px, py, h, _, L, W, T, z, c in parts)
    model = ET.fromstring('<model name="lane_course"><static>true</static><link name="l">%s</link></model>' % vis)
    world.append(model)
    path = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '_variant_s1c_%s_%s_%d.sdf' % (course, re.sub(r'\W+', '_', name), os.getpid()))   # unique: runs may be parallel
    tree.write(path)
    return path


def metrics(trace, path, end_zone=END_ZONE):
    """(max distance to the centre line before the last end_zone metres, furthest progress index fraction, path length)."""
    L = (len(path) - 1) * STEP; dev = 0.0; far = 0
    for p in trace:
        j = min(range(max(0, far - 5), min(len(path), far + 80)), key=lambda k: (path[k][0] - p['x']) ** 2 + (path[k][1] - p['y']) ** 2)
        far = max(far, j)
        d = math.hypot(path[j][0] - p['x'], path[j][1] - p['y'])
        if j * STEP <= L - end_zone: dev = max(dev, d)
    return dev, far * STEP, L


def follow(n, path, bias, timeout_s):
    """Publish waypoints LOOKAHEAD ahead of the nearest centre-line point (pushed `bias` m to the left) until the end. Returns (trace, reached)."""
    from geometry_msgs.msg import PoseStamped, Twist, Vector3
    wp = PoseStamped(); wp.header.frame_id = 'odom'
    t0, w0, near, trace, reached = n.sim_now(), time.time(), 0, [], False
    la = int(LOOKAHEAD / STEP); last = len(path) - 1
    est = {}
    n.create_subscription(PoseStamped, '/pose', lambda m: est.update(x=m.pose.position.x, y=m.pose.position.y), 10)
    n.create_subscription(Vector3, '/lane_offset_v2', lambda m: est.update(lat=m.x, hdg=m.y, conf=m.z), 10)      # diagnostics only
    n.create_subscription(Twist, '/cmd_vel', lambda m: est.update(v=m.linear.x, w=m.angular.z), 10)
    oracle = n.create_publisher(Vector3, '/lane_offset_v2', 10) if ORACLE else None
    t_or = -1.0
    while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 10:
        p = n.rover()
        if p is None:
            rclpy.spin_once(n, timeout_sec=0.04); continue
        x, y = p[0], p[1]
        near = min(range(max(0, near - 3), min(last + 1, near + 60)), key=lambda k: (path[k][0] - x) ** 2 + (path[k][1] - y) ** 2)
        if oracle is not None and n.sim_now() - t_or >= 0.1:      # ground-truth lane cue (isolates the planner from the estimator)
            t_or = n.sim_now(); px, py, ph = path[near]; m = Vector3()
            m.x = -(x - px) * math.sin(ph) + (y - py) * math.cos(ph); m.y = math.atan2(math.sin(p[3] - ph), math.cos(p[3] - ph)); m.z = 0.95
            oracle.publish(m)
        gx, gy, gh = path[min(last, near + la)]
        wp.pose.position.x = gx - bias * math.sin(gh); wp.pose.position.y = gy + bias * math.cos(gh)
        wp.header.stamp = n.get_clock().now().to_msg(); n.wp_pub.publish(wp)
        rclpy.spin_once(n, timeout_sec=0.04)
        trace.append(dict(t=n.sim_now() - t0, x=x, y=y, ex=est.get('x'), ey=est.get('y'), yaw=p[3], gx=wp.pose.position.x, gy=wp.pose.position.y,
                          near=near, lat=est.get('lat'), hdg=est.get('hdg'), conf=est.get('conf'), v=est.get('v'), w=est.get('w')))
        if math.hypot(path[last][0] - x, path[last][1] - y) < 0.7 or near >= last - 3:
            reached = True; break
    n.cmd_pub.publish(Twist())
    return trace, reached


def run_variant(vname, course, biases, log_dir):
    world = make_world(vname, course, VARIANTS[vname])
    nolane = bool(os.environ.get('S1C_NOLANE'))
    lane_p = ['lane_enabled:=false'] if nolane else ['lane_enabled:=true', 'lane_topic:=/lane_offset_v2']
    lane_p += [q for q in os.environ.get('S1C_PLANNER_PARAMS', '').split() if q]      # experiments, e.g. 'lane_gain:=2.0'
    extra = [] if (nolane or ORACLE) else [('igvc_perception', 'lane_estimator_node')]
    if log_dir:                                                      # one sub-directory per variant: node logs are not overwritten
        log_dir = os.path.join(log_dir, '%s_%s' % (course, re.sub(r'\W+', '_', vname))); os.makedirs(log_dir, exist_ok=True)
    sim = Sim(stack=True, log_dir=log_dir, world_file=world, node_params={'local_planner_node': lane_p}, extra_nodes=extra, skip=('lane_estimator_node',) if (nolane or ORACLE) else ())
    rclpy.init(); out = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt, world=world); n.spin_for(2)
        spec = COURSES[course]; path = centreline(spec['start'], spec['spec'])
        for bias in biases:
            n.teleport(spec['start'][0], spec['start'][1], spec['start'][2]); n.wait_sim(1.5)
            L = (len(path) - 1) * STEP
            trace, reached = follow(n, path, bias, timeout_s=L / 0.25 + 30)
            n.wait_sim(0.5)
            if os.environ.get('S1C_DUMP'):
                import json; json.dump(trace, open(os.environ['S1C_DUMP'] + '_%s_%s_%+.1f.json' % (course, re.sub(r'\W+', '_', vname), bias), 'w'))
            dev, prog, L = metrics(trace, path) if trace else (99.0, 0.0, L)
            got = reached or prog >= L - 0.8
            ok = bool(got and dev < LAT_LIMIT)
            out.append(dict(variant=vname, course=course, bias=bias, passed=ok, reached=got, max_dev=dev, progress=prog, length=L,
                            t=trace[-1]['t'] if trace else 0.0, camera=not nolane))
            print(f"[{'PASS' if ok else 'FAIL'}] {vname} | {course} | bias {bias:+.1f}m | camera={'off' if nolane else 'on'}: "
                  f"reached={got} progress={prog:.1f}/{L:.1f}m max_dev={dev:.2f}/{LAT_LIMIT} t={out[-1]['t']:.0f}s", flush=True)
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
        try: os.remove(world)
        except OSError: pass
    return out


def main():
    names = sys.argv[1:] or list(VARIANTS)
    course = os.environ.get('S1C_COURSE', 'mixed')
    biases = [float(b) for b in os.environ.get('S1C_BIASES', '0,0.6').split(',')]
    res = []
    for v in names:
        res += run_variant(v, course, biases, os.environ.get('S1C_LOGS'))
    tag = 'off' if os.environ.get('S1C_NOLANE') else 'on'
    write_result(os.path.join(os.path.dirname(__file__), 'results', 's1c_lane_course_%s_%s.json' % (course, tag)), res)
    print(f"S1c: {sum(r['passed'] for r in res)}/{len(res)} passed")


if __name__ == '__main__':
    main()
