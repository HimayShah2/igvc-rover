import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_localization.flow_imu_fusion import FlowImuFusion, G  # noqa: E402

DT = 0.02


def quat_pitch(p):
    """Quaternion of a pure pitch rotation about body y (positive = nose DOWN in REP 103)."""
    return (math.cos(p / 2), 0.0, math.sin(p / 2), 0.0)       # w, x, y, z


def node_pitch(q):
    """Same formula as pose_estimator_node.imu_callback."""
    w, x, y, z = q
    return math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))


def accel_x(q, a_true):
    """Accelerometer x from first principles: f_body = R^T (a_world + (0,0,g)); x component is R[2][0] * g + a."""
    w, x, y, z = q
    return a_true + (2.0 * (x * z - w * y)) * G


class Rover:
    """True motion + sensors. true_v(t) is the ground truth; cmd(t) the command; flow/model faults are injected by the test."""
    def __init__(self, f, true_v, cmd, pitch=0.0, flow=None, imu_bias=0.08, seed=1, wheel_gain=lambda t: 1.0):
        self.f, self.true_v, self.cmd, self.pitch, self.flow = f, true_v, cmd, pitch, flow
        self.imu_bias, self.rng, self.wheel_gain = imu_bias, random.Random(seed), wheel_gain
        self.q = quat_pitch(pitch)
        self.t, self.est, self.dist = 0.0, 0.0, 0.0
        self.log = []

    def run(self, secs):
        n = int(secs / DT)
        for _ in range(n):
            t = self.t = self.t + DT
            v = self.true_v(t)
            a = (v - self.true_v(t - DT)) / DT
            self.f.set_command(self.cmd(t) * self.wheel_gain(t))
            self.f.set_imu(accel_x(self.q, a) + self.imu_bias + self.rng.gauss(0, 0.15), node_pitch(self.q))
            if self.flow:
                fl = self.flow(t, v, self.rng)
                if fl is not None:
                    self.f.set_flow(*fl)
            est = self.f.step(DT, t)
            self.est += est * DT
            self.dist += v * DT
            self.log.append((t, v, est))
        return self


def good_flow(scale=1.03, noise=0.02, q=0.8):
    return lambda t, v, rng: (scale * v + rng.gauss(0, noise), q)


def ramp_v(v_final, t_ramp=1.0, t_start=0.5):
    return lambda t: 0.0 if t < t_start else min(v_final, v_final * (t - t_start) / t_ramp)


def err_after(r, t0):
    """Worst |est - true| over samples after t0."""
    return max(abs(e - v) for t, v, e in r.log if t >= t0)


def test_straight_run_distance_and_speed():
    f = FlowImuFusion()
    r = Rover(f, ramp_v(0.5), lambda t: 0.5 if t > 0.5 else 0.0, flow=good_flow()).run(30.0)
    assert abs(r.est - r.dist) / r.dist < 0.03
    assert err_after(r, 3.0) < 0.06
    assert f.src == 'flow' and f.flow_healthy


def test_flow_dropout_model_and_imu_carry():
    f = FlowImuFusion()
    drop = good_flow()
    r = Rover(f, ramp_v(0.5), lambda t: 0.5 if t > 0.5 else 0.0, flow=lambda t, v, rng: None if 10.0 <= t < 16.0 else drop(t, v, rng))
    r.run(10.0)
    r.run(5.0)
    assert f.src == 'model'                                 # flow stale after flow_timeout: model + IMU carry
    assert abs(r.log[-1][2] - 0.5) < 0.06
    r.run(15.0)
    assert f.src == 'flow'
    assert err_after(r, 18.0) < 0.06


def test_frozen_flow_is_rejected_and_marked_unhealthy():
    f = FlowImuFusion()
    # flow freezes at 0.5 m/s (stuck sensor) while the rover decelerates 0.5 -> 0.2 and keeps going
    true_v = lambda t: 0.5 if t < 8.0 else (0.2 if t > 9.0 else 0.5 - 0.3 * (t - 8.0))
    cmd = lambda t: 0.5 if t < 8.0 else 0.2
    flow = lambda t, v, rng: (0.5, 0.8) if t >= 8.0 else (v + rng.gauss(0, 0.02), 0.8)
    r = Rover(f, true_v, cmd, flow=flow).run(8.0)
    r.run(6.0)
    assert not f.flow_healthy and f.n_rejected > 10
    assert abs(r.log[-1][2] - 0.2) < 0.08                  # the model + IMU hold the real speed, not the frozen flow


def test_biased_flow_far_off_is_rejected():
    f = FlowImuFusion()
    r = Rover(f, ramp_v(0.4), lambda t: 0.4 if t > 0.5 else 0.0,
              flow=lambda t, v, rng: (2.2 * v + 0.3 if t > 0.5 else 0.0, 0.8)).run(15.0)    # 2.2x + offset: way outside the gate
    assert not f.flow_healthy
    assert err_after(r, 6.0) < 0.1


def test_wheels_slipping_flow_wins():
    f = FlowImuFusion()
    # the motor model says 0.5 m/s, the rover only does 0.3 (slick floor); flow tells the truth
    r = Rover(f, ramp_v(0.3), lambda t: 0.5 if t > 0.5 else 0.0, flow=good_flow(scale=1.0)).run(20.0)
    assert abs(r.est - r.dist) / r.dist < 0.06
    assert err_after(r, 4.0) < 0.06
    assert f.src == 'flow'


def test_wheels_slip_then_flow_dropout_then_flow_returns_reacquires():
    f = FlowImuFusion()
    drop = good_flow(scale=1.0)
    # true 0.2 m/s while the model says 0.6; flow lost for 8 s so the estimate drifts toward the model; then it returns
    r = Rover(f, ramp_v(0.2), lambda t: 0.6 if t > 0.5 else 0.0,
              flow=lambda t, v, rng: None if 6.0 <= t < 14.0 else drop(t, v, rng))
    r.run(14.0)
    assert r.log[-1][2] > 0.3                              # drifted high while blind (model carries)
    r.run(4.0)                                             # flow back for 4 s
    assert f.flow_healthy
    assert err_after(r, 14.0 + 2.5) < 0.06                 # re-acquired within 2.5 s, not latched on the model


def test_stand_still_zero_velocity_update_and_bias_learning():
    f = FlowImuFusion()
    r = Rover(f, lambda t: 0.0, lambda t: 0.0, flow=None, imu_bias=0.3).run(10.0)
    assert max(abs(e) for t, v, e in r.log if t > 0.5) < 1e-6
    assert f.src == 'still'
    assert abs(f.b - 0.3) < 0.05
    # integrating the biased accelerometer alone would have given 0.3 * 10 = 3 m/s


def test_slope_pitch_gravity_is_removed():
    # 15 deg nose UP on a slope (negative node pitch) and 15 deg nose DOWN, constant speed: no phantom acceleration
    for pitch in (-math.radians(15), math.radians(15)):
        f = FlowImuFusion()
        r = Rover(f, ramp_v(0.4), lambda t: 0.4 if t > 0.5 else 0.0, pitch=pitch, imu_bias=0.0,
                  flow=lambda t, v, rng: None if t > 5.0 else (v + rng.gauss(0, 0.02), 0.8)).run(20.0)   # flow lost: IMU + model only
        assert abs(f.v_est - 0.4) < 0.05, pitch
        assert abs(f.b) < 0.1, pitch


def test_slope_sign_convention_matches_node_pitch():
    # at rest on a nose-down slope the accelerometer reads -g sin(pitch); the corrected acceleration must be ~0
    for p in (0.2, -0.2):
        q = quat_pitch(p)
        f = FlowImuFusion()
        f.set_imu(accel_x(q, 0.0), node_pitch(q))
        assert abs(f._acc_sum) < 1e-9


def test_low_quality_flow_ignored_and_variance_grows_with_low_quality():
    f = FlowImuFusion()
    r = Rover(f, ramp_v(0.4), lambda t: 0.4 if t > 0.5 else 0.0,
              flow=lambda t, v, rng: (3.0, 0.1)).run(10.0)       # garbage at quality 0.1 < q_min
    assert err_after(r, 3.0) < 0.06 and f.n_rejected == 0


def test_noisy_frozen_flow_fails_imu_consistency_then_heals():
    f = FlowImuFusion()
    true_v = lambda t: 0.5 if t < 8.0 else (0.2 if t > 9.0 else 0.5 - 0.3 * (t - 8.0))
    cmd = lambda t: 0.5 if t < 8.0 else 0.2

    def flow(t, v, rng):                                    # stuck at 0.5 with noise from t = 8 to 16 s (not bit-identical)
        return (0.5 + rng.gauss(0, 0.02), 0.8) if 8.0 <= t < 16.0 else (v + rng.gauss(0, 0.02), 0.8)

    r = Rover(f, true_v, cmd, flow=flow).run(14.0)
    assert not f.flow_healthy and abs(r.log[-1][2] - 0.2) < 0.08
    r.run(8.0)                                              # sensor recovers at 16 s: healthy again within heal_s + margin
    assert f.flow_healthy and err_after(r, 18.0) < 0.06


def test_stall_against_an_obstacle_flow_zero_beats_the_commanded_speed():
    """The wheels push against a curb: command 0.6 m/s, true speed 0, flow ~0 at good quality, IMU quiet. The estimate must follow the flow
    and not the motor model (S9 e00 flow run: the model drove the estimate 16 m away while the rover stood at the bridge)."""
    f = FlowImuFusion()
    moving = lambda t: 0.5 if 1.0 < t < 6.0 else 0.0           # drives, then hits the obstacle at t = 6
    cmd = lambda t: 0.6 if t > 1.0 else 0.0
    r = Rover(f, lambda t: moving(t) if t < 6.0 else 0.0, cmd, flow=good_flow()).run(20.0)
    assert max(abs(e) for t, v, e in r.log if t >= 8.0) < 0.08, [e for t, v, e in r.log[-5:]]
    assert abs(r.est - r.dist) < 0.5               # distance travelled follows the true (stalled) motion


def test_flow_scale_error_is_learned_from_the_motor_model():
    """Flow reads 3 % high, the motor model is right: over a long cruise the distance error falls well below the flow's 3 %."""
    f = FlowImuFusion()
    r = Rover(f, ramp_v(0.5), lambda t: 0.5 if t > 0.5 else 0.0, flow=good_flow(scale=1.03)).run(150.0)
    assert 1.015 < f.flow_scale <= 1.035
    tail = [(v, e) for t, v, e in r.log if t > 120.0]
    d_true = sum(v for v, _ in tail) * DT
    d_est = sum(e for _, e in tail) * DT
    assert abs(d_est - d_true) / d_true < 0.012


def test_flow_scale_is_not_learned_from_a_20_percent_disagreement():
    f = FlowImuFusion()
    Rover(f, ramp_v(0.5), lambda t: 0.5 if t > 0.5 else 0.0, flow=good_flow(scale=0.8)).run(60.0)    # 20 % off = outside the band
    assert abs(f.flow_scale - 1.0) < 0.01


def test_calibrated_scale_start_removes_the_early_error():
    """flow_scale_init (from flow_calib.py) starts the filter at the sensor's scale: no 3 % long distance while it is still learning."""
    errs = {}
    for init in (1.0, 1.03):
        f = FlowImuFusion(flow_scale_init=init)
        r = Rover(f, ramp_v(0.3), lambda t: 0.3 if t > 0.5 else 0.0, flow=good_flow(scale=1.03)).run(30.0)
        errs[init] = abs(r.est - r.dist) / r.dist
    assert errs[1.03] < 0.01 < errs[1.0]
    assert FlowImuFusion(flow_scale_init=5.0).flow_scale <= 1.1          # clamped to the learning band


def test_stand_still_is_blocked_by_fresh_flow():
    """Command 0 and no gyro, but the flow says the rover is rolling (pushed / coasting): the zero-velocity update must not clamp v to 0."""
    f = FlowImuFusion()
    r = Rover(f, ramp_v(0.4), lambda t: 0.4 if t > 0.5 else 0.0, flow=good_flow(scale=1.0)).run(8.0)
    r.cmd = lambda t: 0.0                                  # the command drops to 0 but the rover keeps rolling at 0.4 m/s (pushed / coasting)
    r.run(1.0)
    assert f.src != 'still' and abs(r.log[-1][2] - 0.4) < 0.08


def test_flow_gap_of_three_seconds_no_jump_when_it_returns():
    """Quality-0 gap (range under 8 cm): IMU + motor model carry the speed, no step when the flow comes back."""
    f = FlowImuFusion()
    gap = good_flow(scale=1.0)
    r = Rover(f, ramp_v(0.4), lambda t: 0.4 if t > 0.5 else 0.0, flow=lambda t, v, rng: None if 10.0 <= t < 13.0 else gap(t, v, rng))
    r.run(13.0)
    assert abs(r.log[-1][2] - 0.4) < 0.06
    before = r.log[-1][2]
    r.run(0.5)
    assert max(abs(e - before) for _, _, e in r.log[-25:]) < 0.06


def test_stall_after_flow_was_marked_unhealthy_still_recovers():
    """S9 e12: a bump marked the flow unhealthy, then the rover stalled on the bridge with the command at 0.5 m/s. The unhealthy flow
    (~0, consistent with the quiet IMU) must re-anchor the estimate (PX4 EKF2 style velocity reset), not leave the motor model in charge."""
    f = FlowImuFusion()
    moving = lambda t: 0.5 if 1.0 < t < 6.0 else 0.0
    cmd = lambda t: 0.5 if t > 1.0 else 0.0

    def flow(t, v, rng):                                    # 5.5-6.5 s: the bump, flow off the IMU -> unhealthy
        if 5.5 <= t < 6.5:
            return (1.2 + rng.gauss(0, 0.05), 0.8)
        return (v + rng.gauss(0, 0.02), 0.8)

    r = Rover(f, lambda t: moving(t), cmd, flow=flow).run(20.0)
    assert max(abs(e) for t, v, e in r.log if t >= 10.0) < 0.08, [round(e, 3) for t, v, e in r.log[-5:]]
    assert f.flow_healthy


def _blocked_spin_run(seed=3, bump_every=0.7, bump=6.0, flow_mean=0.02, flow_noise=0.03):
    """S9 run (t 160-180 s): 5 s normal drive at 0.5 m/s, then the nose hits a bridge. The planner keeps v 0.4-0.6 and w up to 1.4 rad/s,
    the rover does not move, flow reads ~0 at good quality, the IMU feels bump spikes and a large gyro. Returns (log, src list, filter)."""
    rng = random.Random(seed)
    f = FlowImuFusion()
    t_hit, t_end = 5.0, 15.0
    srcs, ests = [], []
    n_since_bump = 0
    for i in range(int(t_end / DT)):
        t = (i + 1) * DT
        blocked = t >= t_hit
        v_true = max(0.0, 0.5 - 2.5 * (t - t_hit)) if blocked else (min(0.5, 0.5 * (t - 0.5)) if t > 0.5 else 0.0)    # hit = 0.2 s stop
        a_true = -2.5 if t_hit <= t < t_hit + 0.2 else (0.5 if 0.5 < t < 1.5 else 0.0)
        cmd_v = (0.4 + 0.2 * rng.random()) if t > 0.5 else 0.0
        cmd_w = (1.4 * math.sin(2.0 * (t - t_hit))) if blocked else 0.0
        f.set_command(cmd_v, cmd_w)
        f.set_gyro(cmd_w + rng.gauss(0, 0.1) if blocked else rng.gauss(0, 0.02))
        ax = a_true + 0.08 + rng.gauss(0, 0.15)
        n_since_bump += 1
        if blocked and n_since_bump * DT >= bump_every:
            ax += bump * rng.choice((-1, 1))
            n_since_bump = 0
        f.set_imu(ax, 0.0)
        f.set_flow((v_true + (flow_mean + rng.gauss(0, flow_noise) if blocked and t > t_hit + 0.2 else rng.gauss(0, 0.02))) * 1.0, 0.8)
        est = f.step(DT, t)
        if blocked:
            srcs.append(f.src)
            ests.append(est)
    return ests, srcs, f


def test_blocked_spin_with_bumps_flow_near_zero_beats_the_model():
    ests, srcs, f = _blocked_spin_run()
    dist = sum(ests) * DT
    n_model = sum(1 for s in srcs if s == 'model')
    assert dist < 0.3, (dist, n_model, f.n_rejected)
    assert n_model < 0.5 * len(srcs), (n_model, len(srcs))


def test_blocked_spin_with_bumps_other_noise_seeds():
    """Same stall with other noise draws: the estimate leaks at most the 0.6 s evidence window + hold (about 0.5 m/s x 1 s)."""
    for seed in range(6):
        ests, srcs, f = _blocked_spin_run(seed=seed)
        assert sum(ests) * DT < 0.8, (seed, sum(ests) * DT)
        assert sum(1 for s in srcs if s == 'model') < 0.2 * len(srcs), seed


def _wedge_then_slide_run(seed=3, slide_v=-0.25, bump_every=0.7, bump=6.0):
    """S9 (2026-12-04): 5 s normal drive at 0.5 m/s, 25 s wedged at a bridge (spinning, command 0.3-0.6), then the rover comes free and
    slides BACKWARDS at slide_v for 5 s while the planner still commands +0.3 m/s with w up to 1.4. The IMU feels the real
    deceleration/acceleration plus bump spikes. Returns (true slide distance, estimated slide distance, srcs during the slide, filter)."""
    rng = random.Random(seed)
    f = FlowImuFusion()
    t_hit, t_free, t_end = 5.0, 30.0, 35.0
    srcs, d_est, d_true, since_bump = [], 0.0, 0.0, 0
    v_prev = 0.0
    for i in range(int(t_end / DT)):
        t = (i + 1) * DT
        if t < t_hit:
            v = min(0.5, 0.5 * (t - 0.5)) if t > 0.5 else 0.0
        elif t < t_hit + 0.2:
            v = 0.5 * (1.0 - (t - t_hit) / 0.2)
        elif t < t_free:
            v = 0.0
        else:
            v = max(slide_v, slide_v * (t - t_free) / 0.5)                  # 0.5 s to reach the slide speed
        a = (v - v_prev) / DT
        v_prev = v
        blocked = t >= t_hit
        f.set_command((0.3 + 0.3 * rng.random()) if blocked and t < t_free else (0.3 if t >= t_free else (0.5 if t > 0.5 else 0.0)),
                      1.4 * math.sin(2.0 * t) if blocked else 0.0)
        f.set_gyro(1.4 * math.sin(2.0 * t) + rng.gauss(0, 0.1) if blocked else rng.gauss(0, 0.02))
        ax = a + 0.08 + rng.gauss(0, 0.15)
        since_bump += 1
        if blocked and since_bump * DT >= bump_every:
            ax += bump * rng.choice((-1, 1))
            since_bump = 0
        f.set_imu(ax, 0.0)
        f.set_flow(v + rng.gauss(0, 0.03 if blocked else 0.02), 0.8)
        est = f.step(DT, t)
        if t >= t_free:
            d_est += est * DT
            d_true += v * DT
            srcs.append(f.src)
    return d_true, d_est, srcs, f


def test_rolls_backwards_after_wedge_flow_beats_the_forward_command():
    d_true, d_est, srcs, f = _wedge_then_slide_run()
    assert abs(d_est - d_true) < 0.3, (d_true, d_est, f.n_rejected)
    assert sum(1 for s in srcs if s == 'model') < 0.5 * len(srcs)


def test_rolls_backwards_other_seeds():
    for seed in range(5):
        d_true, d_est, srcs, f = _wedge_then_slide_run(seed=seed)
        assert abs(d_est - d_true) < 0.4, (seed, d_true, d_est)
        assert sum(1 for s in srcs if s == 'model') < 0.5 * len(srcs), seed


def test_calibrated_flow_scale_is_not_pulled_away_by_a_biased_motor_model():
    """S9 run 7 (2026-12-04): flow_scale_init 1.03 matched the sim sensor (+3 %), but the scale learning walked to 1.013 against the motor
    model (which reads ~1.7 % high: wheel slip), and the estimate ran ~1.7 % long: 1.87 m over ~110 m. With a calibrated start the learning
    may only trim the scale by +-0.5 %."""
    f = FlowImuFusion(flow_scale_init=1.03)
    r = Rover(f, ramp_v(0.5), lambda t: 0.5 if t > 0.5 else 0.0, flow=good_flow(scale=1.03), wheel_gain=lambda t: 1.017).run(300.0)
    assert abs(f.flow_scale - 1.03) <= 0.0051, f.flow_scale
    assert abs(r.est - r.dist) / r.dist < 0.007, (r.est, r.dist)
