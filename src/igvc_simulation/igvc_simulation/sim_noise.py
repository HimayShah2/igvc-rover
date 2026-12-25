"""Sim sensor noise levels (finale test maps, 2026-12-25) and the gz-side relay that adds what Gazebo cannot: LiDAR dropouts and spurious
returns, camera auto-exposure changes and motion blur. SIM ONLY. No ROS topics: the relay reads gz /scan and /camera/image_raw and writes
gz /scan_noisy and /camera/image_noisy; simulation.launch.py points the ros_gz bridge at those (ROS topic names unchanged).

WEATHER (env IGVC_SIM_WEATHER) is emulated here too: the project renders with ogre (ogre2 crashes under software rendering), and with it
Gazebo particles change neither the camera nor the gpu_lidar, and gz-rendering has no fog. So rain and fog are added to the sensor data:
rain = false near LiDAR returns, lost beams, streaks and a light veil; fog = shorter LiDAR range, false returns, a grey veil that is
strongest toward the horizon and above. Weather only ADDS to the noise level.

Levels (env IGVC_SIM_NOISE): 'low' = the values used before this file (no relay), 'nominal', 'high'. Never below 'low'.
  python3 -m igvc_simulation.sim_noise --level nominal      (started by simulation.launch.py)
"""
import math
import os
import random
import sys
import time

import numpy as np

#            low = baseline           nominal                 high
LEVELS = {
    'lidar_std':      (0.015, 0.020, 0.030),     # m, gpu_lidar gaussian range noise
    'lidar_dropout':  (0.0, 0.01, 0.04),         # share of beams with no return
    'lidar_spurious': (0.0, 0.001, 0.004),       # share of beams with a false short return (dust, sun, mixed pixels)
    'cam_std':        (0.007, 0.012, 0.022),     # gaussian image noise, 0..1
    'cam_gain':       (0.0, 0.15, 0.35),         # auto-exposure: gain swings in 1 +- this
    'cam_blur_px':    (0.0, 3.0, 6.0),           # horizontal motion-blur kernel, max length
    'gyro_std':       (0.0002, 0.001, 0.003),    # rad/s
    'gyro_bias':      (0.0, 0.002, 0.006),       # rad/s, constant bias drawn at start
    'gyro_bias_drift': (0.0, 0.0002, 0.0008),    # rad/s, slow random walk (60 s correlation)
    'accel_std':      (0.017, 0.03, 0.06),       # m/s^2
    'flow_noise':     (0.02, 0.03, 0.05),        # m/s
    'flow_dropout':   (0.02, 0.05, 0.12),        # share of samples with quality 0
    'flow_quality':   (0.8, 0.75, 0.65),         # nominal surface quality (below 0.3 = ignored)
    'flow_scale_err': (0.03, 0.03, 0.05),
}
NAMES = ('low', 'nominal', 'high')
# rain: (added spurious share, added dropout share, streaks per frame, veil 0..1)
RAIN = dict(rain_light=(0.002, 0.005, 60, 0.05), rain=(0.006, 0.02, 150, 0.10), rain_heavy=(0.015, 0.05, 350, 0.20))
# fog: (LiDAR range in m beyond which returns are progressively lost, added spurious share, veil 0..1)
FOG = dict(fog=(8.0, 0.001, 0.25), fog_dense=(5.0, 0.004, 0.50))
WEATHERS = ('clear', 'rain_light', 'rain', 'rain_heavy', 'fog', 'fog_dense', 'rain+fog')
LIDAR_TOPICS = ('/scan', '/scan_noisy')
CAM_TOPICS = ('/camera/image_raw', '/camera/image_noisy')


def values(level):
    if level not in NAMES:
        raise ValueError(f'noise level must be one of {NAMES}, got {level!r}')
    return {k: v[NAMES.index(level)] for k, v in LEVELS.items()}


def level_from_env(env=None):
    lv = (env or os.environ).get('IGVC_SIM_NOISE', 'low').strip().lower() or 'low'
    values(lv)
    return lv


def weather_parts(weather):
    """(rain key or None, fog key or None)."""
    if weather not in WEATHERS:
        raise ValueError(f'weather must be one of {WEATHERS}, got {weather!r}')
    if weather == 'rain+fog':
        return 'rain', 'fog'
    return (weather if weather in RAIN else None), (weather if weather in FOG else None)


def weather_from_env(env=None):
    w = (env or os.environ).get('IGVC_SIM_WEATHER', 'clear').strip().lower() or 'clear'
    weather_parts(w)
    return w


def xacro_args(level):
    v = values(level)
    return dict(lidar_noise=v['lidar_std'], cam_noise=v['cam_std'], gyro_noise=v['gyro_std'], gyro_bias=v['gyro_bias'],
                gyro_bias_drift=v['gyro_bias_drift'], accel_noise=v['accel_std'])


def flow_params(level):
    if level == 'low':
        return {}
    v = values(level)
    return dict(flow_noise_std=v['flow_noise'], dropout_prob=v['flow_dropout'], quality_nominal=v['flow_quality'], flow_scale_err=v['flow_scale_err'])


def relayed_topics(level, weather='clear'):
    """{gz topic from the sensor: gz topic the bridge must read}."""
    v = values(level)
    out = {}
    wet = weather != 'clear'
    if wet or v['lidar_dropout'] or v['lidar_spurious']:
        out[LIDAR_TOPICS[0]] = LIDAR_TOPICS[1]
    if wet or v['cam_gain'] or v['cam_blur_px']:
        out[CAM_TOPICS[0]] = CAM_TOPICS[1]
    return out


def corrupt_ranges(ranges, level, rng, range_min=0.15, range_max=12.0, weather='clear'):
    """Dropouts (inf = no return) and spurious short returns. rng: numpy Generator."""
    v = values(level)
    r = np.array(ranges, dtype=np.float64)
    u = rng.random(r.size)
    r[u < v['lidar_dropout']] = math.inf
    sp = (u > 1.0 - v['lidar_spurious'])
    r[sp] = rng.uniform(range_min + 0.3, min(range_max, 4.0), int(sp.sum()))
    rain, fog = weather_parts(weather)
    if fog:                                           # returns beyond the fog range are lost, more surely the farther they are
        cap = FOG[fog][0]
        finite = np.where(np.isfinite(r), r, 0.0)
        r[rng.random(r.size) < np.clip((finite - cap) / (0.5 * cap), 0.0, 1.0)] = math.inf
    drop = RAIN[rain][1] if rain else 0.0
    spur = (RAIN[rain][0] if rain else 0.0) + (FOG[fog][1] if fog else 0.0)
    if drop or spur:
        u = rng.random(r.size)
        r[u < drop] = math.inf
        sp = u > 1.0 - spur                           # a drop or a fog bank close to the sensor
        r[sp] = rng.uniform(range_min + 0.1, 2.0, int(sp.sum()))
    return r


def weather_image(img, weather, rng):
    """Grey veil (rows above the middle are farther away: more veil) and rain streaks."""
    rain, fog = weather_parts(weather)
    if not (rain or fog):
        return img
    h, w = img.shape[:2]
    veil = max(RAIN[rain][3] if rain else 0.0, FOG[fog][2] if fog else 0.0)
    rows = np.clip(1.6 - np.arange(h, dtype=np.float32) / h * 1.4, 0.35, 1.25)           # 1.25 at the top, 0.35 near the bumper
    a = np.clip(veil * rows, 0.0, 0.85)[:, None, None]
    out = img.astype(np.float32) * (1.0 - a) + 190.0 * a
    if rain:
        n = RAIN[rain][2]
        x, y, length = rng.integers(0, w, n), rng.integers(0, h, n), rng.integers(8, 24, n)
        for k in range(12):
            on = (k < length) & (y + k < h)
            xs = np.clip(x[on] + k // 6, 0, w - 1)
            out[y[on] + k, xs] = 0.55 * out[y[on] + k, xs] + 0.45 * 215.0
    return np.clip(out, 0, 255).astype(np.uint8)


def corrupt_image(img, level, t_s, phase=0.0):
    """Exposure swing (slow, two periods) and horizontal motion blur that comes and goes. img: HxWx3 uint8."""
    v = values(level)
    out = img
    gain = 1.0 + v['cam_gain'] * (0.7 * math.sin(2 * math.pi * t_s / 11.0 + phase) + 0.3 * math.sin(2 * math.pi * t_s / 2.3 + 2 * phase))
    if v['cam_gain']:
        out = np.clip(out.astype(np.float32) * gain, 0, 255).astype(np.uint8)
    k = int(round(v['cam_blur_px'] * max(0.0, math.sin(2 * math.pi * t_s / 3.7 + phase))))
    if k >= 2:
        import cv2
        out = cv2.blur(out, (k, 1))
    return out


def main(argv=None):
    a = list(sys.argv[1:] if argv is None else argv)
    level = a[a.index('--level') + 1] if '--level' in a else level_from_env()
    weather = a[a.index('--weather') + 1] if '--weather' in a else weather_from_env()
    relayed = relayed_topics(level, weather)
    if not relayed:
        return 0
    from gz.transport13 import Node
    from gz.msgs10.laserscan_pb2 import LaserScan
    from gz.msgs10.image_pb2 import Image
    seed = int(os.environ.get('IGVC_SIM_NOISE_SEED', '1'))
    rng, phase = np.random.default_rng(seed), random.Random(seed).uniform(0, 6.28)
    node = Node()
    if LIDAR_TOPICS[0] in relayed:
        pub = node.advertise(LIDAR_TOPICS[1], LaserScan)

        def scan_cb(m):
            r = corrupt_ranges(m.ranges, level, rng, m.range_min, m.range_max, weather)
            del m.ranges[:]
            m.ranges.extend(r.tolist())
            pub.publish(m)
        node.subscribe(LaserScan, LIDAR_TOPICS[0], scan_cb)
    if CAM_TOPICS[0] in relayed:
        cpub = node.advertise(CAM_TOPICS[1], Image)

        def img_cb(m):
            if len(m.data) == m.width * m.height * 3:
                img = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
                t = m.header.stamp.sec + 1e-9 * m.header.stamp.nsec
                m.data = weather_image(corrupt_image(img, level, t, phase), weather, rng).tobytes()
            cpub.publish(m)
        node.subscribe(Image, CAM_TOPICS[0], img_cb)
    print(f'sim sensor noise relay: level {level}, weather {weather}, {relayed}', flush=True)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        return 0


if __name__ == '__main__':
    sys.exit(main())
