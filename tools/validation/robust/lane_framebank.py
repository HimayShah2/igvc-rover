"""Grab a bank of camera frames at known ground-truth poses on the four painted courses.
The bank lets the lane estimator be developed and regression-tested offline (no simulator) against exact truth.
Usage: lane_framebank.py <out_dir> [world_variant_name]    (output: <out_dir>/*.png + bank.json)
Truth convention: lat = signed distance of the rover from the lane centre line, + = rover LEFT of centre; hdg = rover yaw - lane direction.
"""
import json, math, os, re, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import cv2, numpy as np, rclpy
from sensor_msgs.msg import Image, LaserScan
from rclpy.qos import qos_profile_sensor_data
from harness import Sim
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
from common import Rc

ARENA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
# name: (centre x, centre y, direction rad, half length m)   -- lane half width 0.88 between tape/carpet edges
# NOTE (2026-12-01): the model twotape_turn_right (the red/white diagonal) was removed from igvc_arena.sdf; the entry below no longer has tape in the world
# (it is replaced by the generated course_tape_* legs, tools/sim/gen_course_tape.py). Drop it, or add new entries, before the next frame bank run.
COURSES = {'carpet_straight': (3.0, 0.0, 0.0, 3.2), 'carpet_turn_left': (9.25, 1.6, 0.457, 3.7),
           'twotape_straight': (14.0, 3.2, 0.0, 1.6), 'twotape_turn_right': (17.0, 0.35, -1.086, 3.3)}
SS, LATS, YAWS = (-0.9, 0.7), (-0.4, 0.0, 0.4), (-0.25, 0.0, 0.25)


def truth(course, x, y, yaw):
    cx, cy, phi, _ = COURSES[course]
    lat = -(x - cx) * math.sin(phi) + (y - cy) * math.cos(phi)
    d = yaw - phi
    return lat, math.atan2(math.sin(d), math.cos(d))


def main():
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    s = open(ARENA).read()
    s = s.replace('<pose>20.0 -10.0 0.4 0 0 0</pose>', '<pose>20.0 40.0 0.4 0 0 0</pose>', 1)
    s = re.sub(r'<plugin filename="gz-sim-trajectory-follower-system".*?</plugin>', '', s, count=1, flags=re.S)
    world = os.path.join(os.path.dirname(os.path.abspath(ARENA)), '_variant_framebank.sdf'); open(world, 'w').write(s)
    sim = Sim(stack=False, world_file=world); rclpy.init(); bank = []
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt); n.spin_for(2)
        last = [None]; scan = [None]; n.create_subscription(Image, '/camera/image_raw', lambda m: last.__setitem__(0, m), 10)
        n.create_subscription(LaserScan, '/scan', lambda m: scan.__setitem__(0, m), qos_profile_sensor_data)
        for cname, (cx, cy, phi, half) in COURSES.items():
            for s_ in SS:
                for lat in LATS:
                    for dy in YAWS:
                        x = cx + s_ * math.cos(phi) - lat * math.sin(phi); y = cy + s_ * math.sin(phi) + lat * math.cos(phi); yaw = phi + dy
                        n.teleport(x, y, yaw, sync=False); last[0] = None; n.wait_sim(1.2); n.spin_for(0.6)
                        m = last[0]; p = n.rover_xyyaw()
                        if m is None or p is None: continue
                        img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
                        if m.encoding.startswith('rgb'): img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
                        fn = f'{cname}_s{s_:+.1f}_l{lat:+.1f}_y{dy:+.2f}.png'; cv2.imwrite(os.path.join(out, fn), img)
                        pts = []
                        if scan[0] is not None:    # LiDAR hits in the base frame (lidar at x=lidar_x), so the camera can be scored with the LiDAR exclusion
                            sc = scan[0]
                            for i_, r_ in enumerate(sc.ranges):
                                if math.isfinite(r_) and 0.15 < r_ < 4.0 and i_ % 2 == 0:
                                    a_ = sc.angle_min + i_ * sc.angle_increment; pts.append([round(_G['lidar_x'] + r_ * math.cos(a_), 3), round(r_ * math.sin(a_), 3)])
                        tl, th = truth(cname, *p)    # truth from the measured ground-truth pose, not the commanded one
                        bank.append(dict(file=fn, course=cname, x=p[0], y=p[1], yaw=p[2], lat=tl, hdg=th, scan=pts))
                        print(fn, f'lat={tl:+.2f} hdg={th:+.2f}', flush=True)
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()
        try: os.remove(world)
        except OSError: pass
    json.dump(bank, open(os.path.join(out, 'bank.json'), 'w'), indent=1)
    print('frames', len(bank))


if __name__ == '__main__':
    main()
