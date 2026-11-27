import sys, os, math
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
import numpy as np
from igvc_localization.speed_fusion import SpeedFusion
from igvc_perception.ground_speed import GroundSpeed


def run(f, v_cmd, true_v, secs, vo_fn=None, dt=0.02):
    f.set_command(v_cmd); dist = 0.0; est = 0.0; t = 0.0
    for i in range(int(secs / dt)):
        t += dt
        if vo_fn and i % 3 == 0:
            f.set_vo(*vo_fn(true_v), t)
        v = f.step(dt, t); est += v * dt; dist += true_v * dt
    return est, dist


def test_model_only_tracks_command():
    f = SpeedFusion(k=1.0)
    est, dist = run(f, 0.4, 0.4, 20.0)
    assert abs(est - dist) / dist < 0.03


def test_battery_sag_lowers_model_speed():
    f = SpeedFusion(); f.set_battery(10.8)
    est, _ = run(f, 0.4, 0.4, 10.0)
    assert 0.87 < est / (0.4 * 10.0) < 0.91     # 0.9 x model minus the 0.25 s lag


def test_camera_corrects_wrong_gain_and_learns_k():
    f = SpeedFusion(k=1.0)       # real rover only achieves 80 % of the commanded speed
    est, dist = run(f, 0.4, 0.32, 40.0, vo_fn=lambda v: (v, 0.9))
    assert abs(est - dist) / dist < 0.03
    assert 0.8 < f.k < 0.95          # a 20 % gain error persists past k_learn_persist (15 s), so it is learned


def test_low_quality_camera_is_ignored():
    f = SpeedFusion(k=1.0)
    est, _ = run(f, 0.4, 0.32, 10.0, vo_fn=lambda v: (0.0, 0.05))
    assert abs(est - 4.0) < 0.2 and f.k == 1.0


def test_zero_velocity_update_when_still():
    f = SpeedFusion(); f.v_model = 0.3
    run(f, 0.0, 0.0, 1.0)
    assert f.v_est == 0.0 and f.src == 'zupt'


def _texture(h=240, w=300, seed=1):
    rng = np.random.RandomState(seed)
    base = rng.rand(h + 200, w + 200).astype(np.float32)
    import cv2
    return cv2.GaussianBlur(base, (0, 0), 3.0) * 255.0


def test_ground_speed_known_shift():
    big = _texture(); gs = GroundSpeed(res=0.01)
    gs.update(big[100:340, 100:400], 0.0)
    out = None
    for k in range(1, 6):                    # forward motion: texture slides DOWN the image, 4 px per 0.05 s = 0.8 m/s... use 0.2 m/s: 1 px per 0.05 s
        out = gs.update(big[100 - k:340 - k, 100:400], 0.05 * k) or out
    vx, vy, q = out
    assert abs(vx - 0.2) < 0.03 and abs(vy) < 0.03 and q > 0.5


def test_ground_speed_sideways_sign():
    big = _texture(); gs = GroundSpeed(res=0.01)
    gs.update(big[100:340, 100:400], 0.0)
    out = None
    for k in range(1, 6):
        out = gs.update(big[100:340, 100 - k:400 - k], 0.05 * k) or out
    assert out[1] > 0.1          # texture moves right => rover moves left (+y)


def test_ground_speed_no_texture_reports_zero_quality():
    gs = GroundSpeed(); flat = np.full((240, 300), 120.0, np.float32)
    gs.update(flat, 0.0); out = None
    for k in range(1, 6):
        out = gs.update(flat, 0.05 * k) or out
    assert out[2] == 0.0


# ---- camera protection, latency, slip (speed_fusion v2) --------------------------------------------------------------

def _drive(f, legs, vo_fn=None, vo_delay=0.25, dt=0.02, vo_every=4):
    """legs: [(v_cmd, true_v, secs)]. The camera sample for time t arrives vo_delay later, stamped at its interval middle."""
    t = 0.0; est = 0.0; dist = 0.0; i = 0; pending = []; v_true = 0.0; hist = []
    for v_cmd, true_v, secs in legs:
        f.set_command(v_cmd)
        for _ in range(int(secs / dt)):
            t += dt; i += 1
            v_true += (dt / (0.25 + dt)) * (true_v - v_true)
            hist.append(v_true)
            if vo_fn and i % vo_every == 0 and len(hist) > 10:     # mean speed over the last 0.2 s, stamped at its middle
                pending.append((t + vo_delay, vo_fn(sum(hist[-10:]) / 10.0), t - 0.1))
            while pending and pending[0][0] <= t:
                _, (vv, q), stamp = pending.pop(0)
                f.set_vo(vv, q, stamp, arrival=t)
            est += f.step(dt, t) * dt; dist += v_true * dt
    return est, dist


def test_biased_camera_is_gated_off():
    f = SpeedFusion(k=1.0)                       # camera reads 3x the true speed: must never take over
    est, dist = _drive(f, [(0.4, 0.4, 20.0)], vo_fn=lambda v: (3.0 * v, 0.9))
    assert abs(est - dist) / dist < 0.03
    assert not f.cam_healthy and f.n_rejected > 0


def test_stopped_camera_is_gated_off():
    f = SpeedFusion(k=1.0)                       # frozen camera (reads 0 while moving)
    est, dist = _drive(f, [(0.4, 0.4, 20.0)], vo_fn=lambda v: (0.0, 0.9))
    assert abs(est - dist) / dist < 0.03


def test_camera_latency_does_not_hurt_stop_go():
    f = SpeedFusion(k=1.0)                       # exact camera, 0.25 s late: the scale must stay ~1 through starts and stops
    legs = [(0.5, 0.5, 6.0), (0.0, 0.0, 3.0), (0.5, 0.5, 6.0), (0.0, 0.0, 2.0)]
    est, dist = _drive(f, legs, vo_fn=lambda v: (v, 0.9))
    est_m, _ = _drive(SpeedFusion(k=1.0), legs)          # model only: its error here is the stand-still cut-off at the stops
    assert abs(est - dist) <= abs(est_m - dist) + 0.01
    assert 0.97 < f.s < 1.03


def test_camera_tracks_wheel_slip_inside_gate():
    f = SpeedFusion(k=1.0)                       # 30 % slip for 8 s: camera inside the gate, estimate follows it
    est, dist = _drive(f, [(0.4, 0.4, 5.0), (0.4, 0.28, 8.0), (0.4, 0.4, 5.0)], vo_fn=lambda v: (v, 0.9))
    assert abs(est - dist) / dist < 0.03


def test_camera_dropout_falls_back_to_learned_gain():
    f = SpeedFusion(k=1.0)                       # true gain 0.9: learned while the camera works, kept through a dropout
    est1, dist1 = _drive(f, [(0.4, 0.36, 40.0)], vo_fn=lambda v: (v, 0.9))
    est2, dist2 = _drive(f, [(0.4, 0.36, 10.0)])
    assert abs(est2 - dist2) / dist2 < 0.05 and f.k < 0.97


def test_ground_speed_ignores_duplicate_stamp():
    big = _texture(); gs = GroundSpeed(res=0.01)
    gs.update(big[100:340, 100:400], 0.0)
    assert gs.update(big[99:339, 100:400], 0.0) is None


def test_ground_speed_derotates_with_yaw():
    """Pure rotation about the rover origin (no translation): with the IMU yaw the forward speed must read ~0."""
    import cv2
    rng = np.random.RandomState(3)
    floor = cv2.GaussianBlur(rng.rand(600, 600).astype(np.float32), (0, 0), 2.5) * 255.0   # 1 cm/px, rover at the centre

    def view(yaw):                               # BEV rows x 2.2 -> 0.95 m, cols y +0.5 -> -0.5 m
        xs = np.arange(2.2, 0.95, -0.01) - 0.005; ys = np.arange(0.5, -0.5, -0.01) - 0.005
        gx, gy = np.meshgrid(xs, ys, indexing='ij')
        wx = np.cos(yaw) * gx - np.sin(yaw) * gy; wy = np.sin(yaw) * gx + np.cos(yaw) * gy
        return cv2.remap(floor, (300 - wy / 0.01).astype(np.float32), (300 - wx / 0.01).astype(np.float32), cv2.INTER_LINEAR)
    gs = GroundSpeed(res=0.01); gs.set_geometry(2.2 - 0.005, 0.5 - 0.005)
    out = None
    for k in range(8):
        out = gs.update(view(0.02 * k), 0.07 * k, 0.02 * k) or out
    assert abs(out[0]) < 0.02 and out[2] > 0.3


def test_short_slip_is_not_learned_into_motor_gain():
    f = SpeedFusion(k=1.0)                       # 30 % slip for 8 s: followed by s, but k stays the calibrated gain
    _drive(f, [(0.4, 0.4, 5.0), (0.4, 0.28, 8.0), (0.4, 0.4, 5.0)], vo_fn=lambda v: (v, 0.9))
    assert abs(f.k - 1.0) < 0.02


def test_camera_ignored_when_not_level():
    f = SpeedFusion(k=1.0, hist_s=20.0)          # on a slope the camera (here 20 % high) is not used
    for i in range(550):
        f.set_pitch(0.2, i * 0.02)
    _drive(f, [(0.4, 0.4, 10.0)], vo_fn=lambda v: (1.2 * v, 0.9))
    assert abs(f.s - 1.0) < 0.01
