"""S1b: stay-in-path test (camera lane guidance + LiDAR safety) on the 3D lane courses, in colour variants of the world.

Division of labour under test: LiDAR gives hard collision constraints, the camera (/lane_offset) steers along the painted path.
Pass = rover reaches the end of the leg AND its footprint never reaches a tape line:
ground-truth lateral distance from the true lane centreline stays below LAT_LIMIT (lane half width 0.88 - footprint half 0.3665 - tape 0.045 = 0.47).

Each leg runs twice: nominal waypoint, and a waypoint deliberately pushed WP_BIAS m sideways (emulating localisation drift). With a bias the
waypoint alone would pull the rover onto the tape, so passing needs the camera.
Usage: s1b_lane.py [variant ...]   (default: all variants).   env S1B_LOGS=<dir> writes node logs.
"""
import os, math, os, re, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim, write_result
from common import Rc

ARENA = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
LAT_LIMIT, WP_BIAS = 0.47, float(os.environ.get('S1B_BIAS', '0.80'))
# name: (start x, y), (goal x, y), lat limit
LEGS = {
    'two-tape straight':   ((12.5, 3.2), (15.5, 3.2), LAT_LIMIT),
    'two-tape right turn': ((15.5, 3.2), (17.45, -0.5), LAT_LIMIT),   # first 65 %: the end of the course runs into the bridge
}
# ground RGB, carpet RGB (None = leave), tapes on carpet shown?
VARIANTS = {
    'default':                (None, None, True),
    'same dark in/out':       ((0.12, 0.12, 0.14), (0.12, 0.12, 0.14), True),
    'same light in/out':      ((0.80, 0.80, 0.78), (0.80, 0.80, 0.78), True),
    'same green in/out':      ((0.35, 0.55, 0.35), (0.35, 0.55, 0.35), True),
    'light ground, dark in':  ((0.85, 0.85, 0.80), (0.10, 0.10, 0.12), True),
    'dark ground, light in':  ((0.10, 0.10, 0.12), (0.80, 0.80, 0.75), True),
    'sand out, blue in':      ((0.80, 0.70, 0.40), (0.10, 0.20, 0.70), True),
    'red clay, grey in':      ((0.60, 0.25, 0.15), (0.45, 0.45, 0.48), True),
}

def make_world(name, ground, carpet, tapes, out_dir):
    s = open(ARENA).read()
    def c3(c): return f'{c[0]} {c[1]} {c[2]} 1'
    if ground:
        s = s.replace('<ambient>0.3 0.45 0.3 1</ambient>\n            <diffuse>0.35 0.55 0.35 1</diffuse>',
                      f'<ambient>{c3(ground)}</ambient>\n            <diffuse>{c3(ground)}</diffuse>', 1)
    if carpet:
        s = s.replace('<diffuse>0.12 0.12 0.14 1</diffuse>', f'<diffuse>{c3(carpet)}</diffuse>')
    # path-keeping is not the moving-obstacle test (that is S3): park the patrol cylinder, which crosses the right-turn lane
    s = s.replace('<pose>20.0 -10.0 0.4 0 0 0</pose>', '<pose>20.0 40.0 0.4 0 0 0</pose>', 1)
    # cone_2 sits 0.35 m off the centre of the two-tape lane, where a 0.8 m-biased waypoint wants the rover: that is an obstacle-in-lane test (S1/S3), not lane keeping
    s = s.replace('<pose>14.2 3.55 0.3 0 0 0</pose>', '<pose>14.2 7.5 0.3 0 0 0</pose>', 1)
    s = re.sub(r'<plugin filename="gz-sim-trajectory-follower-system".*?</plugin>', '', s, count=1, flags=re.S)
    # textures are referenced relatively (../textures); keep the variant next to the original world
    path = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '_variant_%s.sdf' % re.sub(r'\W+', '_', name))
    open(path, 'w').write(s)
    return path

END_ZONE = 0.8     # m before the lane end where the commanded waypoint (biased on purpose) legitimately pulls the rover off the line

def lane_metrics(trace, a, b):
    """(max cross-track deviation over the lane except its last END_ZONE metres, furthest along-track progress)."""
    L = math.hypot(b[0] - a[0], b[1] - a[1]); ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
    pts = [((p['x'] - a[0]) * ux + (p['y'] - a[1]) * uy, abs((b[0] - a[0]) * (a[1] - p['y']) - (a[0] - p['x']) * (b[1] - a[1])) / L) for p in trace]
    dev = max((c for s_, c in pts if s_ <= L - END_ZONE), default=99.0)
    return dev, max(s_ for s_, _ in pts), L

def run_variant(vname, spec, log_dir):
    ground, carpet, tapes = spec
    world = make_world(vname, ground, carpet, tapes, None)
    if os.environ.get('S1B_LANE2'):     # colour-agnostic estimator (/lane_offset_v2) steers the planner
        lane_p, extra = ['lane_enabled:=true', 'lane_topic:=/lane_offset_v2'], [('igvc_perception', 'lane_estimator_node')]
    else:
        lane_p, extra = ['lane_enabled:=%s' % ('false' if os.environ.get('S1B_NOLANE') else os.environ.get('S1B_LANE', 'true'))], []
    sim = Sim(stack=True, log_dir=log_dir, world_file=world, node_params={'local_planner_node': lane_p}, extra_nodes=extra, skip=() if extra else ('lane_estimator_node',)); rclpy.init(); out = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt, world=world); n.spin_for(2)
        for leg, (a, b, lim) in LEGS.items():
            yaw = math.atan2(b[1] - a[1], b[0] - a[0]); L = math.hypot(b[0] - a[0], b[1] - a[1])
            nx, ny = -math.sin(yaw), math.cos(yaw)            # left normal
            for tag, bias in (('nominal', 0.0), ('wp biased %.1fm' % WP_BIAS, WP_BIAS)):
                n.teleport(a[0], a[1], yaw); n.wait_sim(1.5)
                m = n.drive_to(b[0], b[1], timeout_s=60, tol=0.5, line_from=a,
                               publish_as=(b[0] + bias * nx, b[1] + bias * ny))
                n.wait_sim(0.5)
                dev, prog, L = lane_metrics(n.last_trace, a, b) if n.last_trace else (99.0, 0.0, 1.0)
                got_there = bool(m.get('reached')) or prog >= L - 0.6       # the biased waypoint is up to 0.8 m off the lane end
                ok = bool(got_there and dev < lim and m.get('min_clearance', 0) > 0)
                out.append(dict(variant=vname, leg=leg, case=tag, passed=ok, reached=m.get('reached'), centre_dev=dev,
                                min_clearance=m.get('min_clearance'), t=m.get('duration_sim_s')))
                print(f"[{'PASS' if ok else 'FAIL'}] {vname} | {leg} | {tag}: reached={got_there} dev={dev:.2f}/{lim} t={m.get('duration_sim_s',0):.0f}s", flush=True)
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
        try: os.remove(world)
        except OSError: pass
    return out

def main():
    names = sys.argv[1:] or list(VARIANTS)
    res = []
    for v in names:
        res += run_variant(v, VARIANTS[v], os.environ.get('S1B_LOGS'))
    write_result(os.path.join(os.path.dirname(__file__), 'results', 's1b_lane.json'), res)
    print(f"S1b: {sum(r['passed'] for r in res)}/{len(res)} passed")
main()
