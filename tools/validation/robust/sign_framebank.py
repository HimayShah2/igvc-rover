"""Grab camera frames of the STOP sign, a speed sign and the traffic lamp of poc_bench_3 at known distances, plus background frames.
Usage: sign_framebank.py <out_dir>      (one headless sim, no autonomy stack; output: <out_dir>/*.png)
The frames feed tests/data (tests/test_sign_detect.py). Distances in the file names are CAMERA ranges in m (camera is camera_x ahead of base_link; banks recorded earlier used 0.325)."""
import math, os, subprocess, sys, time
sys.path.insert(0, os.path.dirname(__file__))
import cv2, numpy as np, rclpy
from sensor_msgs.msg import Image
from harness import Sim
from common import Rc

WORLD = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'poc_bench_3.sdf')
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
CAM = _G['camera_x']
LAMP_X = {'red': (32.675, 32.8, 32.8), 'amber': (32.8, 32.8, 32.8), 'green': (32.8, 32.8, 32.8)}


def set_model_x(name, x, y, z):
    req = f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{x: 0, y: 0.7071, z: 0, w: 0.7071}}'
    subprocess.run(['gz', 'service', '-s', '/world/igvc_arena/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '3000', '--req', req], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)


def lamp(state):
    for nm, z in (('red', 0.84), ('amber', 0.68), ('green', 0.52)):
        set_model_x(f'traffic_signal_light_{nm}', 32.675 if nm == state else 32.8, -3.6, z)


def shots():
    out = []
    for d in (0.9, 1.5, 2.5, 4.0):
        out.append((f'stop_a_{d:.1f}', 21.25, -14.494 + d + CAM, -math.pi / 2, None))
    for d in (1.5, 2.5):
        out.append((f'stop_b_{d:.1f}', 21.25, -14.494 - d - CAM, math.pi / 2, None))
    for d in (2.0, 3.0, 4.5):
        out.append((f'speed30_{d:.1f}', 30.786 - d - CAM, -1.25, 0.0, None))
    for st in ('red', 'amber', 'green'):
        for d in (2.0, 4.0, 6.0):
            out.append((f'lamp_{st}_{d:.1f}', 32.8 - d - CAM, -3.6, 0.0, st))
    for st in ('red', 'green'):
        for i, (x, y, yaw) in enumerate(((27.8, -2.6, 0.1), (28.8, -2.5, 0.0))):
            out.append((f'combo_{st}_{i}', x, y, yaw, st))
    for i, (x, y, yaw) in enumerate(((6, 0, 0.3), (12, 2, 0.5), (3, 0, 0.0), (16, -4, -0.8), (25, -10, 1.6), (36, -6, 2.0))):
        out.append((f'bg_{i}', x, y, yaw, 'red'))
    return out


def main():
    out = sys.argv[1]; os.makedirs(out, exist_ok=True)
    sim = Sim(stack=False, world_file=os.path.abspath(WORLD)); rclpy.init()
    try:
        sim.start(); time.sleep(4); n = Rc(sim.gt); n.spin_for(2)
        last = [None]; n.create_subscription(Image, '/camera/image_raw', lambda m: last.__setitem__(0, m), 10)
        cur = None
        for name, x, y, yaw, st in shots():
            if st is not None and st != cur:
                lamp(st); cur = st; time.sleep(0.5)
            n.teleport(x, y, yaw, sync=False); last[0] = None; n.wait_sim(1.2); n.spin_for(0.8)
            m = last[0]
            if m is None:
                print('no frame', name); continue
            img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
            if m.encoding.startswith('rgb'): img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            cv2.imwrite(os.path.join(out, name + '.png'), img); print(name, img.shape, flush=True)
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()


if __name__ == '__main__':
    main()
