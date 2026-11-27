#!/usr/bin/env python3
"""Camera ground speed (/vo_speed) vs Gazebo ground-truth speed, on the textured floor strip of odo_fused.py.

Open-loop legs at several speeds; prints, per leg, the mean ratio vo_speed.x / true forward speed over the samples with
quality > 0.2, the share of samples accepted, the mean quality, the image rate and the share of duplicate frames.
Raw samples (vo, truth, image stamps) are written to $VO_LOGS/vo_probe_<floor>.json for offline analysis, plus two raw
frames (PNG) from the 0.30 m/s leg.
Used to find the camera-term bias (scale, saturation, dropouts).
Env: IGVC_TEST_DOMAIN / IGVC_GZ_PARTITION (harness), VO_LOGS=<dir>. argv: optional 'flat' to use the flat-colour floor.
"""
import json, math, os, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, Vector3Stamped
from sensor_msgs.msg import Image
from harness import Sim
from common import Rc
import odo_fused

# (v, w, sim seconds): straights for the scale, arcs for the camera in turns and the true forward speed in a turn (motor model)
LEGS = [(0.15, 0.0, 12.0), (0.30, 0.0, 12.0), (0.45, 0.0, 10.0), (0.60, 0.0, 8.0),
        (0.40, 0.4, 12.0), (0.40, -0.5, 12.0), (0.40, 0.8, 10.0), (0.30, 0.3, 12.0), (0.60, 0.4, 10.0), (0.20, 0.8, 10.0)]


def main():
    tex = 'flat' not in sys.argv[1:]
    floor = 'textured' if tex else 'flat'
    log_dir = os.environ.get('VO_LOGS')
    world = odo_fused.make_world(tex, 'voprobe')
    sim = Sim(stack=True, skip=('local_planner_node',), log_dir=log_dir, world_file=world,
              node_params={'pose_estimator_node': ['speed_source:=fused']},
              extra_nodes=[('igvc_perception', 'visual_odometry_node')])
    dump = dict(floor=floor, legs=[])
    try:
        rclpy.init()
        sim.start(); time.sleep(4)
        n = Rc(sim.gt); n.spin_for(2)
        samples, imgs, keep = [], [], {}
        n.create_subscription(Vector3Stamped, '/vo_speed', lambda m: samples.append(
            (n.sim_now(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.vector.x, m.vector.y, m.vector.z)), 10)

        def img_cb(m):
            a = np.frombuffer(m.data, dtype=np.uint8)
            imgs.append((n.sim_now(), m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, float(a[::97].astype(np.float32).sum())))
            if keep.get('want') and len(keep.get('frames', [])) < 2:
                keep.setdefault('frames', []).append(a.reshape(m.height, m.width, 3).copy())
        n.create_subscription(Image, '/camera/image_raw', img_cb, qos_profile_sensor_data)
        print(f'floor: {floor}', flush=True)
        for v, w, secs in LEGS:
            n.teleport(0.0, 0.0, 0.0); n.wait_sim(2.0)
            samples.clear(); imgs.clear(); keep['want'] = abs(v - 0.30) < 1e-6
            cmd = Twist(); cmd.linear.x = v; cmd.angular.z = w
            t0 = n.sim_now(); w0 = time.time(); pts = []
            while n.sim_now() - t0 < secs and time.time() - w0 < secs * 6 + 10:
                n.cmd_pub.publish(cmd); rclpy.spin_once(n, timeout_sec=0.04)
                if keep['want'] and n.sim_now() - t0 > 4.0 and len(keep.get('frames', [])) >= 2:
                    keep['want'] = False
                p = n.rover()
                if p: pts.append((n.sim_now(), p[0], p[1], p[3]))
            t_end = n.sim_now()
            n.cmd_pub.publish(Twist()); n.wait_sim(1.0)
            steady = [q for q in pts if q[0] - t0 > 3.0]
            # true speed = path length rate (not the chord, so arcs work too); true yaw rate from the unwrapped yaw
            tv, tw = float('nan'), float('nan')
            if len(steady) > 2:
                plen = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(steady, steady[1:]))
                dyaw = sum(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3])) for a, b in zip(steady, steady[1:]))
                tv, tw = plen / (steady[-1][0] - steady[0][0]), dyaw / (steady[-1][0] - steady[0][0])
            # only samples whose frames lie inside the steady part (not the stop after the leg): stamp = interval middle
            ss = [s for s in samples if s[1] - t0 > 3.3 and s[1] < t_end - 0.3]
            ok = [s for s in ss if s[4] > 0.2]
            mean_vo = sum(s[2] for s in ok) / len(ok) if ok else float('nan')
            q = sum(s[4] for s in ss) / len(ss) if ss else float('nan')
            ii = [s for s in imgs if s[1] - t0 > 3.0 and s[1] < t_end]
            dup = sum(1 for a, b in zip(ii, ii[1:]) if a[2] == b[2])
            rate = (len(ii) - 1) / (ii[-1][1] - ii[0][1]) if len(ii) > 2 and ii[-1][1] > ii[0][1] else float('nan')
            med = sorted(s[2] for s in ok)[len(ok) // 2] if ok else float('nan')
            print(f"cmd {v:.2f} m/s w {w:+.2f}: true {tv:.3f} m/s (x{tv / v:.3f}) w {tw:+.3f} (x{tw / w if w else float('nan'):.3f})  vo {mean_vo:.3f} m/s  ratio {mean_vo / tv if tv else float('nan'):.3f} (median {med / tv if tv else float('nan'):.3f})  "
                  f"accepted {len(ok)}/{len(ss)}  mean quality {q:.2f}  images {rate:.1f}/s sim  duplicates {dup}/{max(len(ii) - 1, 0)}",
                  flush=True)
            dump['legs'].append(dict(cmd=v, w=w, true=tv, true_w=tw, truth=pts, vo=samples[:], img=imgs[:]))
        if log_dir and keep.get('frames'):
            import cv2
            for i, f in enumerate(keep['frames']):
                cv2.imwrite(os.path.join(log_dir, f'vo_probe_{floor}_frame{i}.png'), cv2.cvtColor(f, cv2.COLOR_RGB2BGR))
        n.destroy_node()
    finally:
        try: rclpy.shutdown()
        except Exception: pass
        sim.stop()
        for f in (world, odo_fused.RAMP_PNG):
            try: os.remove(f)
            except OSError: pass
        if log_dir:
            with open(os.path.join(log_dir, f'vo_probe_{floor}.json'), 'w') as f:
                json.dump(dump, f)


if __name__ == '__main__':
    main()
