"""Optional parts of comp_mission.py, used by finale_bench.py. Env:
  COMP_SIGNAL=x,y      run the traffic signal at (x, y): red until the rover is within 6 m west of it, then 10 s red, 20 s green, 3 s amber, repeat
  COMP_CLOUDS=period_s change the sun brightness every period (gz light_config service): passing clouds
  COMP_GT_MODELS=a,b   ground-truth pose of these models into <out>/objects.csv at 10 Hz
  COMP_DATA=dir        dataset: rosbag2 (mcap) of the stack topics, camera frames (JPEG, 2 Hz sim) + frames.csv with the rover ground truth
Only subscribes to ROS topics; publishes nothing."""
import csv
import math
import os
import random
import signal
import subprocess

FRAME_PERIOD = 0.5       # sim s between saved camera frames (2 Hz)
BAG_TOPICS = ['/scan', '/imu/data', '/vo_speed', '/cmd_vel', '/pose', '/odometry/filtered_own', '/qr_detection', '/target_waypoint', '/speed_limit',
              '/estop', '/obstacle_list', '/planner_pause', '/battery_voltage', '/clock', '/tf_static']


def pose_at(poses, stamp):
    """(x, y, z, yaw, roll, pitch) at `stamp`, interpolated in [(t, (x, y, z, yaw, quaternion))]; None outside the buffer."""
    if not poses or stamp < poses[0][0] or stamp > poses[-1][0] + 0.05:
        return None
    from common import rpy_of
    i = next((k for k in range(len(poses)) if poses[k][0] >= stamp), len(poses) - 1)
    (t0, a), (t1, b) = poses[max(i - 1, 0)], poses[i]
    f = min(max((stamp - t0) / (t1 - t0), 0.0), 1.0) if t1 > t0 else 1.0
    yaw = a[3] + f * math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))
    ra, rb = rpy_of(a[4]), rpy_of(b[4])
    return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), yaw, ra[0] + f * (rb[0] - ra[0]), ra[1] + f * (rb[1] - ra[1]))


class Hooks:
    def __init__(self, sim, node, now, out, events):
        self.sim, self.node, self.now, self.events = sim, node, now, events
        self.signal_xy = [float(v) for v in os.environ['COMP_SIGNAL'].split(',')] if os.environ.get('COMP_SIGNAL') else None
        self.tsm = None
        if self.signal_xy:
            from traffic_signal_controller import TrafficSignalStateMachine
            env = dict(sim.env, IGVC_SIGNAL_XY=os.environ['COMP_SIGNAL'])
            self.tsm = TrafficSignalStateMachine('igvc_arena', env)
        self.sig_state, self.sig_t = None, None
        self.clouds = float(os.environ.get('COMP_CLOUDS') or 0)
        self.cloud_next, self.rng = 0.0, random.Random(int(os.environ.get('IGVC_SIM_NOISE_SEED') or 1))
        self.models = [m for m in os.environ.get('COMP_GT_MODELS', '').split(',') if m]
        self.obj_next = self.frame_next = 0.0
        self.poses = []                  # (absolute sim time, ground-truth pose): a frame is paired with the pose at ITS OWN stamp
        self.sig_hist = []               # (absolute sim time, phase)
        self.obj_f = self.obj_w = None
        if self.models:
            self.obj_f = open(os.path.join(out, 'objects.csv'), 'w', newline='')
            self.obj_w = csv.writer(self.obj_f)
            self.obj_w.writerow(['t', 'name', 'x', 'y', 'z', 'yaw'])
        self.data = os.environ.get('COMP_DATA')
        self.bag = self.frames_f = None
        if self.data:
            os.makedirs(os.path.join(self.data, 'frames'), exist_ok=True)
            self.frames_f = open(os.path.join(self.data, 'frames.csv'), 'w', newline='')
            self.frames_w = csv.writer(self.frames_f)
            self.frames_w.writerow(['t', 'file', 'rover_x', 'rover_y', 'rover_z', 'rover_yaw', 'rover_roll', 'rover_pitch', 'signal'])
            self.bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '--use-sim-time', '-o', os.path.join(self.data, 'bag'), '--topics'] + BAG_TOPICS,
                                        env=sim.env, stdout=open(os.path.join(self.data, 'bag.log'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)

    def _signal(self, g):
        t = self.now()
        x, y = self.signal_xy
        if self.sig_state is None:
            self.tsm.set_state('red')
            self.sig_state = 'red'
        if self.sig_t is None:
            if g is not None and 0.0 < x - g[0] < 6.0 and abs(y - g[1]) < 2.0:
                self.sig_t = t
                self.events.append((round(t, 2), 'signal', 'cycle start: red', round(g[0], 3), round(g[1], 3)))
            return
        phase = (t - self.sig_t) % 33.0
        want = 'red' if phase < 10.0 else 'green' if phase < 30.0 else 'amber'
        if want != self.sig_state:
            self.tsm.set_state(want)
            self.sig_state = want
            self.events.append((round(t, 2), 'signal', want, round(g[0], 3) if g else '', round(g[1], 3) if g else ''))

    def _sun(self):
        k = self.rng.uniform(0.3, 1.0)
        req = (f'name: "sun" type: DIRECTIONAL diffuse: {{r: {0.9 * k:.2f} g: {0.88 * k:.2f} b: {0.82 * k:.2f} a: 1}} specular: {{r: 0.3 g: 0.3 b: 0.3 a: 1}} '
               'direction: {x: 0.4 y: -0.25 z: -0.85} cast_shadows: true intensity: 1.0')
        subprocess.Popen(['timeout', '5', 'gz', 'service', '-s', '/world/igvc_arena/light_config', '--reqtype', 'gz.msgs.Light', '--reptype', 'gz.msgs.Boolean',
                          '--timeout', '2000', '--req', req], env=self.sim.env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def step(self, g, image):
        t = self.now()
        clock = self.node.get_clock().now().nanoseconds * 1e-9
        if self.tsm:
            self._signal(g)
            if self.sig_state and (not self.sig_hist or self.sig_hist[-1][1] != self.sig_state):
                self.sig_hist.append((clock, self.sig_state))
        if self.clouds and t >= self.cloud_next:
            self.cloud_next = t + self.clouds
            self._sun()
        if self.obj_w and t >= self.obj_next:
            self.obj_next = t + 0.1
            for m in self.models:
                p = self.sim.gt.get(m)
                if p is not None:
                    self.obj_w.writerow([f'{t:.2f}', m, f'{p[0]:.3f}', f'{p[1]:.3f}', f'{p[2]:.3f}', f'{p[3]:.3f}'])
        if self.data and g is not None:
            self.poses.append((clock, g))
            del self.poses[:-400]
        if self.data and image is not None and len(self.poses) > 1:
            stamp = image.header.stamp.sec + 1e-9 * image.header.stamp.nanosec
            pose = pose_at(self.poses, stamp)
            if pose is not None and stamp >= self.frame_next:
                self.frame_next = stamp + FRAME_PERIOD
                self._save(image, stamp, stamp - (clock - t), pose)

    def _save(self, image, stamp, t, pose):
        import cv2
        import numpy as np
        a = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, -1)
        name = f'{int(round(t * 10)):06d}.jpg'
        cv2.imwrite(os.path.join(self.data, 'frames', name), cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if image.encoding == 'rgb8' else a)
        signal_now = next((s for c, s in reversed(self.sig_hist) if c <= stamp), '')
        self.frames_w.writerow([f'{t:.2f}', name] + [f'{v:.4f}' for v in pose] + [signal_now])

    def close(self):
        for f in (self.obj_f, self.frames_f):
            if f:
                f.close()
        if self.bag and self.bag.poll() is None:
            os.killpg(self.bag.pid, signal.SIGINT)
            try:
                self.bag.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(self.bag.pid, signal.SIGKILL)
