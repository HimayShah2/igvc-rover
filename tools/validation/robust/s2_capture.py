#!/usr/bin/env python3
"""Capture real camera frames near each sign (stop, speed 20/30/50 boards) for offline classifier tests.
Usage: S2C_OUT=/tmp/dir python3 s2_capture.py   (run under flock /tmp/claude-1000/gz.lock). Writes <label>.png and detections.txt."""
import math, os, sys, time
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import s2_camera as S  # noqa: E402
from common import Rc  # noqa: E402

OUT = os.environ.get('S2C_OUT', '/tmp/claude-1000/s2_capture')
CASES = [  # label, sign xy, distance, yaw offset deg, expected token
    ('stop_1.2_0', (23.96, 1.5), 1.2, 0, 'STOP_SIGN'), ('stop_2.0_0', (23.96, 1.5), 2.0, 0, 'STOP_SIGN'),
    ('stop_3.2_30', (23.96, 1.5), 3.2, 30, 'STOP_SIGN'), ('stop_4.8_m30', (23.96, 1.5), 4.8, -30, 'STOP_SIGN'),
    ('s20_1.5_0', (4.0, -8.5), 1.5, 0, 'SPEED_LIMIT_20'), ('s20_2.5_0', (4.0, -8.5), 2.5, 0, 'SPEED_LIMIT_20'),
    ('s20_4.5_30', (4.0, -8.5), 4.5, 30, 'SPEED_LIMIT_20'),
    ('s30_1.5_0', (10.0, -8.5), 1.5, 0, 'SPEED_LIMIT_30'), ('s30_2.5_0', (10.0, -8.5), 2.5, 0, 'SPEED_LIMIT_30'),
    ('s50_1.5_0', (16.0, -8.5), 1.5, 0, 'SPEED_LIMIT_50'), ('s50_2.5_0', (16.0, -8.5), 2.5, 0, 'SPEED_LIMIT_50'),
]


def main():
    os.makedirs(OUT, exist_ok=True)
    sim = S._setup_sim()
    cam = None
    spawned = []
    rclpy.init()
    try:
        sim.start()
        cam = sim._spawn(['ros2', 'run', 'igvc_perception', 'camera_node', '--ros-args', '-p', 'use_sim_time:=true'], 'camera_node')
        time.sleep(2.5)
        rc = Rc(sim.gt)
        rc.spin_for(2.0)
        S._stow_arm(rc)
        for nm, tex, x in (('tmp_speed_20', 'sign_speed_20.png', 4.0), ('tmp_speed_30', 'sign_speed_30.png', 10.0), ('tmp_speed_50', 'sign_speed_50.png', 16.0)):
            if S._spawn_temp_sign(nm, tex, x, -8.5, sim.env):
                spawned.append(nm)
        rc.wait_sim(0.6)
        img = {'m': None}
        rc.create_subscription(Image, '/camera/image_raw', lambda m: img.__setitem__('m', m), qos_profile_sensor_data)
        lines = []
        for label, (tx, ty), dist, yaw, exp in CASES:
            rx, ry, ryaw = S._pose_view(tx, ty, dist, yaw)
            rc.teleport(rx, ry, ryaw, sync=False)
            rc.wait_sim(1.0)
            ok, hit, seen = S._wait_det(rc, (exp,), timeout_s=4.5)
            m = img['m']
            a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
            if m.encoding == 'rgb8':
                a = a[:, :, ::-1]
            cv2.imwrite(os.path.join(OUT, label + '.png'), a)
            lines.append(f'{label} expected={exp} ok={ok} seen={sorted(set(seen))}')
            print(lines[-1], flush=True)
        open(os.path.join(OUT, 'detections.txt'), 'w').write('\n'.join(lines) + '\n')
        rc.destroy_node()
    finally:
        for nm in spawned:
            S._remove_temp_sign(nm, sim.env)
        if cam is not None:
            try: cam.terminate()
            except Exception: pass
        rclpy.shutdown()
        sim.stop()


if __name__ == '__main__':
    main()
