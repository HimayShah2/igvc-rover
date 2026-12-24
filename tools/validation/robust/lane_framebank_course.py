"""Grab camera frames at known ground-truth poses along a generated S1c lane course (curves included).
Lets the lane estimator be scored offline on CURVED lanes (lane_framebank.py only covers straight painted sections).
Usage: lane_framebank_course.py <out_dir> [course] [variant name]        (output: <out_dir>/*.png + bank.json, readable by lane_score.py)
Truth: lat = signed distance from the course centre line at the nearest point (+ = rover LEFT), hdg = rover yaw - centre-line
tangent there, kappa = signed centre-line curvature at that point (+ = turning left).
"""
import json, math, os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import cv2, numpy as np, rclpy
from sensor_msgs.msg import Image, LaserScan
from rclpy.qos import qos_profile_sensor_data
from harness import Sim
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
from common import Rc
from s1c_lane_course import COURSES, VARIANTS, STEP, centreline, make_world

S_STEP = float(os.environ.get('BANK_S_STEP', '0.8'))
POSES = [(0.0, 0.0), (0.3, 0.0), (-0.3, 0.0), (0.0, 0.2), (0.0, -0.2)]     # (lateral offset m, yaw offset rad)
if os.environ.get('BANK_POSES'):     # e.g. '0.4:0' -- one dense 'drive' at a fixed offset (S_STEP 0.1) for sequence tests
    POSES = [tuple(float(v) for v in p.split(':')) for p in os.environ['BANK_POSES'].split(',')]


def curvature(path, j):
    a, b = path[max(0, j - 2)], path[min(len(path) - 1, j + 2)]
    ds = max(1e-6, (min(len(path) - 1, j + 2) - max(0, j - 2)) * STEP)
    return math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])) / ds


def truth(path, x, y, yaw, j0):
    j = min(range(max(0, j0 - 15), min(len(path), j0 + 15)), key=lambda k: (path[k][0] - x) ** 2 + (path[k][1] - y) ** 2)
    px, py, ph = path[j]
    lat = -(x - px) * math.sin(ph) + (y - py) * math.cos(ph)
    d = yaw - ph
    return lat, math.atan2(math.sin(d), math.cos(d)), curvature(path, j)


def main():
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    course = sys.argv[2] if len(sys.argv) > 2 else 'mixed'
    vname = sys.argv[3] if len(sys.argv) > 3 else 'default (bare grass, yellow/blue)'
    world = make_world('bank_' + vname, course, VARIANTS[vname])
    spec = COURSES[course]; path = centreline(spec['start'], spec['spec'])
    sim = Sim(stack=False, world_file=world); rclpy.init(); bank = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt, world=world); n.spin_for(2)
        last = [None]; scan = [None]
        n.create_subscription(Image, '/camera/image_raw', lambda m: last.__setitem__(0, m), 10)
        n.create_subscription(LaserScan, '/scan', lambda m: scan.__setitem__(0, m), qos_profile_sensor_data)
        stride = max(1, int(round(S_STEP / STEP)))
        for j in range(0, len(path) - int(1.0 / STEP), stride):
            px, py, ph = path[j]
            for dl, dy in POSES:
                x, y, yaw = px - dl * math.sin(ph), py + dl * math.cos(ph), ph + dy
                n.teleport(x, y, yaw, sync=False); last[0] = None; n.wait_sim(1.0); n.spin_for(0.5)
                m = last[0]; p = n.rover_xyyaw()
                if m is None or p is None: continue
                img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
                if m.encoding.startswith('rgb'): img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                fn = f'{course}_s{j * STEP:05.1f}_l{dl:+.1f}_y{dy:+.2f}.png'; cv2.imwrite(os.path.join(out, fn), img)
                pts = []
                if scan[0] is not None:
                    sc = scan[0]
                    for i_, r_ in enumerate(sc.ranges):
                        if math.isfinite(r_) and 0.15 < r_ < 4.0 and i_ % 2 == 0:
                            a_ = sc.angle_min + i_ * sc.angle_increment; pts.append([round(_G['lidar_x'] + r_ * math.cos(a_), 3), round(r_ * math.sin(a_), 3)])
                tl, th, k = truth(path, *p, j)
                bank.append(dict(file=fn, course='%s_%s' % (course, 'curve' if abs(k) > 0.05 else 'straight'), x=p[0], y=p[1], yaw=p[2],
                                 s=j * STEP, lat=tl, hdg=th, kappa=k, scan=pts))
                print(fn, f'lat={tl:+.2f} hdg={th:+.2f} kappa={k:+.2f}', flush=True)
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
        try: os.remove(world)
        except OSError: pass
    json.dump(bank, open(os.path.join(out, 'bank.json'), 'w'), indent=1)
    print('frames', len(bank))


if __name__ == '__main__':
    main()
