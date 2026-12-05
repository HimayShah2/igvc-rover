"""Forward-speed estimate from a downward optical-flow + ToF sensor fused with the IMU (pure Python, no ROS imports).

1-D Kalman filter, state x = [v, b]: v forward ground speed (m/s), b accelerometer bias along the body x axis (m/s^2).
  predict  v += (a_x + g*sin(pitch) - b) * dt, b random walk. a_x is the accelerometer reading (specific force, gravity
           included). pitch is the node's REP 103 pitch, asin(2(wy - zx)) from the IMU quaternion: positive = nose DOWN,
           where the accelerometer reads f_x = a - g*sin(pitch) on a slope, so a = f_x + g*sin(pitch). With
           `accel_has_gravity` False (a BNO085 linear-acceleration report, gravity already removed) the term is dropped.
  flow     z = v_flow with variance (flow_sigma / quality)^2, used when quality >= q_min. A chi-square gate on the innovation
           rejects outliers. gate_s seconds of continuous rejections mark the flow unhealthy; it is used again after
           heal_s seconds in which every sample agrees with the (model + IMU) estimate. A flow that does not follow the IMU
           (change of flow speed over dv_win s vs integrated bias-corrected acceleration, off by more than dv_gate) or repeats a
           bit-identical value n_repeat times (stuck sensor) is marked unhealthy at once. After a dropout longer than
           flow_timeout the speed variance is inflated by the gap (stale_growth), so a flow that comes back re-acquires.
  model    z = v_model with variance model_sigma^2 (default 0.12: flow at quality 0.8 has sigma 0.0375, so flow carries
           about 10x the weight). v_model is the motor model of speed_fusion.SpeedFusion (cmd_vel x battery voltage x turn
           loss through a first-order lag); that class is reused as is, never fed a camera sample. While the flow is healthy
           and fresh, a model value more than ~1 sigma (model_gate, chi-square) from the estimate (wheels slipping) is skipped. When the flow is unhealthy or older than
           flow_timeout the model and the IMU carry the estimate.
  still    command ~0 and |gyro| < still_gyro for still_s: v = 0 (a hard zero-velocity update; it also lets b converge).
Output: v and `src` in {'flow', 'model', 'still'}. Heading is NOT estimated here (the IMU yaw is the only heading authority).
"""
import math

from igvc_localization.speed_fusion import SpeedFusion

G = 9.80665


class FlowImuFusion:
    def __init__(self, k=1.0, v_nom=12.0, tau=0.25, turn_k=0.0, q_min=0.3, flow_sigma=0.03, model_sigma=0.12,
                 accel_sigma=0.3, bias_walk=0.02, chi2_gate=9.0, gate_s=1.0, heal_s=1.0, flow_timeout=0.3,
                 still_s=0.3, still_gyro=0.1, max_bias=1.0, accel_has_gravity=True, max_accel=20.0,
                 stale_growth=0.2, stale_cap=1.0, model_gate=1.0,
                 dv_gate=0.2, dv_win=1.0, n_repeat=6,
                 scale_tau=20.0, scale_band=0.1, scale_steady_s=1.5, scale_min_v=0.15, flow_scale_init=1.0,
                 still_flow=0.08, scale_trim=0.005):
        self.model = SpeedFusion(k=k, v_nom=v_nom, tau=tau, turn_k=turn_k, still_s=still_s, still_gyro=still_gyro)
        self.q_min, self.flow_sigma, self.model_sigma = float(q_min), float(flow_sigma), float(model_sigma)
        self.accel_sigma, self.bias_walk, self.chi2_gate = float(accel_sigma), float(bias_walk), float(chi2_gate)
        self.gate_s, self.heal_s, self.flow_timeout = float(gate_s), float(heal_s), float(flow_timeout)
        self.still_s, self.still_gyro, self.max_bias = float(still_s), float(still_gyro), float(max_bias)
        self.accel_has_gravity, self.max_accel = bool(accel_has_gravity), float(max_accel)
        self.stale_growth, self.stale_cap = float(stale_growth), float(stale_cap)
        self.model_gate = float(model_gate)
        self.dv_gate, self.dv_win, self.n_repeat = float(dv_gate), float(dv_win), int(n_repeat)
        # Flow scale (a downward flow sensor has a scale error, e.g. +3 % in the sim sensor): a slow average of raw flow / motor-model
        # speed over steady straight cruising, clamped to +-scale_band. The flow speed is divided by it, so the long-run distance is
        # shared between the flow and the motor model (wheel slip beyond the band is not learned) instead of taking the flow scale 1:1.
        self.scale_tau, self.scale_band = float(scale_tau), float(scale_band)
        self.scale_steady_s, self.scale_min_v = float(scale_steady_s), float(scale_min_v)
        self.flow_scale = max(1.0 - self.scale_band, min(1.0 + self.scale_band, float(flow_scale_init)))   # calibrated start (flow_calib.py)
        # A calibrated start (flow_scale_init != 1) is a measurement against the floor; the motor model is NOT (wheel slip makes it read
        # high). S9 run 7 (2026-12-04): the learning walked 1.03 -> 1.013 toward the model and the estimate ran 1.7 % long (1.87 m in 110 m).
        # So the learning may only trim a calibrated scale by +-scale_trim; an uncalibrated start (1.0) still learns inside scale_band.
        self._scale_lo, self._scale_hi = ((self.flow_scale - scale_trim, self.flow_scale + scale_trim)
                                          if abs(self.flow_scale - 1.0) > 1e-9 else (1.0 - self.scale_band, 1.0 + self.scale_band))
        self.still_flow = float(still_flow)             # m/s: fresh flow above this blocks the stand-still update
        self._z_last = None                             # last usable (scaled) flow speed
        self._steady_t, self._cmd_prev = 0.0, (0.0, 0.0)
        self._raw = None                                # (t, raw flow v) of the last usable sample
        self._cum_a = 0.0                               # integral of (a - b) dt, for the flow-vs-IMU consistency check
        self._cum_raw = 0.0                             # integral of a dt (no bias term): the stall check must not depend on b (see _stalled)
        self._hist = []                                 # (t, flow v, _cum_a) of arrived flow samples
        self._repeat, self._last_z = 0, None
        self._run = []                                  # (t, z) of the last 0.6 s of arrived usable flow samples
        self._run_ok = []                               # (t, IMU-consistent) of the same samples
        self._agree_lost = None                         # start of the current gap in the stall evidence (grace, see _stalled)
        self._follow_t = None                           # last time the flow CHANGED and the raw IMU integral agreed (live-sensor proof)
        self._agree_since = None                        # start of the current run of IMU-consistent, self-agreeing flow samples
        self.v, self.b = 0.0, 0.0
        self.P = [[0.05, 0.0], [0.0, 0.05]]            # [[Pvv, Pvb], [Pvb, Pbb]]
        self.flow_healthy = True
        self.n_rejected = 0
        self.src = 'model'
        self.v_est = 0.0
        self._acc_sum, self._acc_n = 0.0, 0
        self._flow = []                                 # queued (v, quality)
        self._last_flow_t = None                        # last time a flow sample was ACCEPTED into the filter
        self._last_seen_t = None                        # last time a usable-quality flow sample ARRIVED (accepted or not)
        self._bad_since, self._good_since = None, None
        self._cmd = (0.0, 0.0)
        self._gyro = 0.0
        self._still_t = 0.0

    # ---- inputs -----------------------------------------------------------------------------------------------
    def set_command(self, v_cmd, w_cmd=0.0):
        self._cmd = (float(v_cmd), float(w_cmd))
        self.model.set_command(v_cmd, w_cmd)

    def set_battery(self, volts):
        self.model.set_battery(volts)

    def set_gyro(self, wz):
        self._gyro = float(wz)
        self.model.set_gyro(wz)

    def set_imu(self, ax, pitch):
        """Accelerometer x (m/s^2, body frame) and IMU pitch (rad). Averaged until the next step()."""
        a = float(ax) + (G * math.sin(float(pitch)) if self.accel_has_gravity else 0.0)
        self._acc_sum += max(-self.max_accel, min(self.max_accel, a))
        self._acc_n += 1

    def set_flow(self, v, quality):
        self._flow.append((float(v), float(quality)))

    # ---- filter -----------------------------------------------------------------------------------------------
    def _predict(self, dt):
        a = (self._acc_sum / self._acc_n) if self._acc_n else None
        self._acc_sum, self._acc_n = 0.0, 0
        if a is not None:
            self.v += (a - self.b) * dt
            self._cum_a += (a - self.b) * dt
            self._cum_raw += a * dt
        (pvv, pvb), (_, pbb) = self.P
        # F = [[1, -dt], [0, 1]]; Q = diag(accel_sigma^2 dt^2, bias_walk^2 dt)
        npvv = pvv - 2.0 * dt * pvb + dt * dt * pbb + (self.accel_sigma * dt) ** 2
        npvb = pvb - dt * pbb
        npbb = pbb + self.bias_walk ** 2 * dt
        self.P = [[npvv, npvb], [npvb, npbb]]

    def _innovation_ok(self, z, r, gate=None):
        s = self.P[0][0] + r
        y = z - self.v
        return (y * y / s) <= (self.chi2_gate if gate is None else gate)

    def _update(self, z, r):
        s = self.P[0][0] + r
        k0, k1 = self.P[0][0] / s, self.P[0][1] / s
        y = z - self.v
        self.v += k0 * y
        self.b = max(-self.max_bias, min(self.max_bias, self.b + k1 * y))
        (pvv, pvb), (_, pbb) = self.P
        self.P = [[(1 - k0) * pvv, (1 - k0) * pvb], [(1 - k0) * pvb, pbb - k1 * pvb]]

    def _imu_consistent(self, t, z):
        """A stuck flow sensor (bit-identical value repeated, or a value that does not follow the IMU's acceleration) fails here.
        The change of the flow speed over dv_win seconds must match the integrated bias-corrected acceleration within dv_gate."""
        self._repeat = self._repeat + 1 if (self._last_z is not None and z == self._last_z and abs(z) > 0.05) else 0
        self._last_z = z
        self._hist.append((t, z, self._cum_a, self._cum_raw))
        while len(self._hist) > 1 and self._hist[1][0] <= t - self.dv_win:
            self._hist.pop(0)
        if self._repeat >= self.n_repeat:
            return False
        t0, z0, c0, _ = self._hist[0]
        if t - t0 < 0.8 * self.dv_win:
            return True
        return abs((z - z0) - (self._cum_a - c0)) <= self.dv_gate

    def _raw_consistent(self, t, z):
        """Looser, bias-free flow-vs-IMU check for the stall evidence: change of flow over the window vs the integral of the RAW
        acceleration, within 2 x dv_gate. While the motor model fights a blocked rover the learned bias b absorbs the disagreement
        and makes the strict check fail for seconds (S9 e00); the raw integral still tells a real acceleration (a rover that really
        speeds up changes the integral by about its speed change) from bumps and a small constant offset."""
        t0, z0, _, r0 = self._hist[0]
        dz, dr = z - z0, self._cum_raw - r0
        if abs(dz) > 0.15 and abs(dz - dr) <= self.dv_gate and t - t0 >= 0.8 * self.dv_win:
            self._follow_t = t                           # the flow changed by what the IMU integrated: not a frozen sensor
        return abs(dz - dr) <= 2.0 * self.dv_gate

    def _window_full(self, t):
        """The flow-vs-IMU consistency window (dv_win) is filled: a flow frozen at a constant is not mistaken for a stall."""
        return len(self._hist) > 1 and t - self._hist[0][0] >= 0.8 * self.dv_win

    def _run_agrees(self):
        """>= 4 usable samples in the last 0.6 s that agree with each other within 0.06 m/s (and the IMU consistency check passed)."""
        if len(self._run) < 4:
            return False
        zs = [z for _, z in self._run]
        m = sum(zs) / len(zs)
        return max(abs(z - m) for z in zs) < 0.06

    def _stalled(self):
        """Stall evidence: the last 0.6 s of usable flow is calm (std < 0.05; a spinning, blocked rover leaks a little rotation into
        the flow, so the strict max-deviation test of _run_agrees is too tight) and mostly IMU-consistent (>= 60 % of the samples pass the
        bias-free _raw_consistent check; the strict check, which uses b, fails for seconds while b is wrong). The ESTIMATE is then wrong,
        whatever the flow's value. Near zero (|mean| < still_flow, blocked) that is enough. A moving value (S9, 2026-12-04: the freed
        rover rolled 1.1 m BACKWARDS while the planner commanded +0.3 m/s; the model drove the estimate 2 m off) also needs proof that
        the sensor is alive: within the last 2 x dv_win the flow changed and the raw IMU integral agreed (_follow_t). A sensor frozen
        at a cruise speed never shows that, and bit-identical repeats are refused outright."""
        if len(self._run) < 4 or not self._run_ok or not self._window_full(self._run[-1][0]) or self._repeat >= self.n_repeat:
            return False
        zs = [z for _, z in self._run]
        m = sum(zs) / len(zs)
        if math.sqrt(sum((z - m) ** 2 for z in zs) / len(zs)) >= 0.05:
            return False
        if abs(m) >= self.still_flow and (self._follow_t is None or self._run[-1][0] - self._follow_t > 2.0 * self.dv_win):
            return False
        return sum(1 for _, ok in self._run_ok if ok) >= 0.6 * len(self._run_ok)

    def _flow_step(self, t):
        for z, q in self._flow:
            if q < self.q_min:
                continue
            # After a real dropout (no usable sample for > flow_timeout) the model + IMU estimate may have drifted (slip), so the
            # gate widens with the gap and the first returning samples re-acquire. Samples that ARRIVE but disagree (frozen or
            # biased flow) never widen it.
            gap = 0.0 if self._last_seen_t is None else max(0.0, t - self._last_seen_t - self.flow_timeout)
            if gap > 0.0:
                self.P[0][0] += min(self.stale_cap, self.stale_growth * gap) ** 2     # blind: the speed uncertainty grew
                self._bad_since = self._good_since = None
                self._hist, self._repeat = [], 0
            self._last_seen_t = t
            self._raw = (t, z)
            z = z / self.flow_scale
            self._z_last = z
            self._run.append((t, z))
            while self._run and self._run[0][0] < t - 0.6:
                self._run.pop(0)
            r = (self.flow_sigma / max(q, 1e-3)) ** 2
            consistent = self._imu_consistent(t, z)
            self._run_ok.append((t, self._raw_consistent(t, z)))
            while self._run_ok and self._run_ok[0][0] < t - 0.6:
                self._run_ok.pop(0)
            self._z_last_ok = consistent              # only an IMU-consistent sample may say 'moving' (audit 2026-12-04)
            # PX4 EKF2 pattern: flow that keeps failing the innovation gate but agrees with itself and the IMU resets the velocity to the flow.
            # Without it an unhealthy flow could heal only by agreeing with the model-driven estimate: during a stall it never did (S9 e12: 18 m).
            # Only a NEAR-ZERO run (a stall) may do this while unhealthy: a sensor frozen at a cruise speed also agrees with itself.
            # S9 e00 (2026-12-04): a rover blocked by a bridge, spinning with the planner commanding 0.5 m/s, never re-anchored: bump
            # spikes broke the strict per-sample IMU check and the 0.06 max-deviation test, and either one reset the heal timer, so the
            # motor model drove the estimate 2.7 m ahead. The stall evidence (_stalled) is debounced instead: it may lapse for 0.3 s.
            stalled = self._stalled()
            if stalled:
                if self.flow_healthy and self._follow_t is not None:
                    self._follow_t = t                  # a steady slide has no flow change to show: stay 'alive' while healthy + calm
                self._agree_lost = None
                if self._agree_since is None:
                    self._agree_since = t
            elif self._agree_since is not None:
                if self._agree_lost is None:
                    self._agree_lost = t
                if t - self._agree_lost > 0.3:
                    self._agree_since, self._agree_lost = None, None
            if not consistent and not stalled:          # frozen / not following the IMU: strong evidence, no debounce
                self.flow_healthy = False
            if consistent and self._innovation_ok(z, r):
                self._bad_since = None
                if self._good_since is None:
                    self._good_since = t
                if not self.flow_healthy and t - self._good_since < self.heal_s:
                    continue                            # agreeing again, not trusted yet
                self.flow_healthy = True
                self._update(z, r)
                self._last_flow_t = t
            elif (consistent and self._window_full(t) and self._run_agrees() and (
                    self.flow_healthy or (self._agree_since is not None and t - self._agree_since >= self.heal_s))) or (
                    stalled and (self.flow_healthy or (self._agree_since is not None and t - self._agree_since >= 0.1 * self.heal_s))):
                # (the stall evidence already spans a 0.6 s window, so a tenth of the heal time on top is enough)
                # A run of consistent flow samples that the gate rejects means the ESTIMATE is wrong, not the flow (the motor model drove it away
                # while the wheels pushed against an obstacle: stall). Consistent flow wins: re-anchor on it.
                zr = sum(zz for _, zz in self._run) / len(self._run)
                self.v = zr
                self.P[0][0] = max(self.P[0][0], r)
                self._update(zr, r)
                self.flow_healthy = True
                self._bad_since, self._last_flow_t = None, t
            else:
                self.n_rejected += 1
                self._good_since = None
                if self._bad_since is None:
                    self._bad_since = t
                if t - self._bad_since >= self.gate_s:
                    self.flow_healthy = False
        self._flow = []

    def _learn_scale(self, dt, t):
        c, p = self._cmd, self._cmd_prev
        self._cmd_prev = c
        steady = abs(c[0]) >= self.scale_min_v and abs(c[1]) < 0.1 and abs(c[0] - p[0]) < 0.02
        self._steady_t = self._steady_t + dt if steady else 0.0
        if self._steady_t < self.scale_steady_s or self._raw is None or t - self._raw[0] > 0.1 or not self.flow_healthy:
            return
        vm = self.model.v_model
        if vm < self.scale_min_v:
            return
        r = self._raw[1] / vm
        if abs(r - 1.0) <= self.scale_band:
            self.flow_scale += min(1.0, dt / self.scale_tau) * (r - self.flow_scale)
            self.flow_scale = max(self._scale_lo, min(self._scale_hi, self.flow_scale))

    def step(self, dt, t):
        dt = max(0.0, min(0.2, float(dt)))
        self.model.step(dt, t)
        self._predict(dt)
        self._flow_step(t)
        self._learn_scale(dt, t)
        fresh = self.flow_healthy and self._last_flow_t is not None and t - self._last_flow_t <= self.flow_timeout
        r_m = self.model_sigma ** 2
        alive = self.flow_healthy and self._last_seen_t is not None and t - self._last_seen_t <= self.flow_timeout    # flow arrives (accepted or not)
        if not alive or self._innovation_ok(self.model.v_model, r_m, gate=self.model_gate):
            self._update(self.model.v_model, r_m)       # model at low weight; skipped only while a fresh flow contradicts it
        self.src = 'flow' if fresh else 'model'
        # stand-still update only while no fresh flow says the rover moves (pushed / coasting with a zero command)
        # Any freshly ARRIVED flow sample counts, healthy or not (2026-12-03, S3 'crosses close to start'): a brake right after a
        # start flagged the flow unhealthy, the zero command then forced v = 0 while the rover was still rolling, every later flow
        # sample disagreed with that 0 and was rejected, and the flow never healed (75 rejections, 0.5 m along-track error).
        arrived = self._last_seen_t is not None and t - self._last_seen_t <= self.flow_timeout
        flow_moving = (arrived and self._z_last is not None and getattr(self, '_z_last_ok', False)
                       and abs(self._z_last) > self.still_flow)
        if abs(self._cmd[0]) < 0.01 and abs(self._cmd[1]) < 0.01:
            self._still_t += dt
        else:
            self._still_t = 0.0
        v = self.v
        if self._still_t >= self.still_s and abs(self._gyro) < self.still_gyro and not flow_moving:
            self._update(0.0, 1e-6)                     # also teaches the bias while standing
            self.v = v = 0.0
            self.src = 'still'
        self.v_est = v
        return v
