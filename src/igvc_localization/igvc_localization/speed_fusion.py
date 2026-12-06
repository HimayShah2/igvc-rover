"""Encoder-less forward-speed estimate (pure Python, no ROS imports, unit-testable).

    v = s * n(t)
n(t)  nominal motor model: v_cmd * (V_batt / V_nom) * turn(w_cmd), through a first-order lag tau (drive + inertia).
      turn(w) = 1 / (1 + turn_k * |w_cmd|) is the forward speed lost to skid-steer scrub in a turn (to be calibrated on the real floor, not done yet;
      in the Gazebo plant it is fitted from tools/validation/robust/vo_probe.py arcs).
s     speed scale. Without a camera s = k_cal (motor gain, the `motor_gain` parameter, learned slowly while the camera is good).
      Each accepted camera sample gives r = v_vo / n(t_sample), where t_sample is the middle of the camera's frame interval
      (the /vo_speed stamp), so camera latency never enters the speed: the camera corrects only the scale, the model keeps
      the dynamics (starts, stops). s follows r with time constant tau_cam; when the camera is stale s relaxes back to k_cal.
Camera protection (a bad camera can never take over):
  - samples with quality < q_min, or while the model speed is below v_min, are ignored;
  - a sample whose speed disagrees with k_cal * n by more than gate_rel (relative) AND gate_abs (m/s) is rejected;
  - if rejections last gate_s seconds, the camera is marked unhealthy and ignored until it agrees again for heal_s seconds.
  - samples are used only while the model is steady (no start / stop / speed change around the sample) and the IMU pitch
    is level (camera plane assumption), and the motor gain k is learned only from deviations below k_learn_band.
  The gate cannot tell a biased camera from a true change of the motor gain smaller than gate_rel (no other speed sensor);
  that part is caught only by the floor calibration (archive/2026-12-06/docs/PLAN_NEXT_PHASE.md section 5).
Stand-still (zero-velocity update): commanded ~0 and |gyro| < still_gyro (0.1 rad/s: a turn that was just stopped
still settles at 0.05-0.1 rad/s for a few tenths of a second) for `still_s` forces v = 0.
Slope: horizontal distance = ground distance * cos(pitch), applied by the caller.
"""
import bisect


class SpeedFusion:
    def __init__(self, k=1.0, v_nom=12.0, tau=0.25, q_min=0.3, vo_timeout=0.5, still_s=0.3,
                 k_min=0.6, k_max=1.4, tau_k=20.0, tau_cam=0.8, tau_relax=2.0, s_min=0.0, s_max=1.6,
                 v_min=0.08, gate_rel=0.5, gate_abs=0.10, gate_s=1.5, heal_s=1.0, turn_k=0.0, hist_s=3.0, still_gyro=0.1, k_learn_band=0.12, k_learn_persist=15.0, max_pitch=0.05, pitch_win=0.7,
                 g_max=None, learn_q=None, learn_v=None, k_rate=None):
        # g_max / learn_q / learn_v / k_rate: accepted for backward compatibility, unused
        self.k, self.v_nom, self.tau = float(k), float(v_nom), float(tau)
        self.q_min, self.vo_timeout, self.still_s = float(q_min), float(vo_timeout), float(still_s)
        self.k_min, self.k_max, self.tau_k = float(k_min), float(k_max), float(tau_k)
        self.tau_cam, self.tau_relax, self.s_min, self.s_max = float(tau_cam), float(tau_relax), float(s_min), float(s_max)
        self.v_min, self.gate_rel, self.gate_abs, self.gate_s, self.heal_s = float(v_min), float(gate_rel), float(gate_abs), float(gate_s), float(heal_s)
        self.turn_k, self.hist_s, self.still_gyro = float(turn_k), float(hist_s), float(still_gyro)
        self.k_learn_band, self.max_pitch, self.pitch_win = float(k_learn_band), float(max_pitch), float(pitch_win)
        self.pitch_hist = []        # (t, pitch) from the IMU
        self.k_learn_persist = float(k_learn_persist)
        self.dev_t = 0.0            # how long s has been more than k_learn_band away from k
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.v_batt = float(v_nom)
        self.n = 0.0                # lagged nominal model speed
        self.s = self.k             # current speed scale
        self.v_model = 0.0          # k_cal * n (what the estimate would be without the camera), for diagnostics / slip
        self.v_est = 0.0
        self.hist_t, self.hist_n, self.hist_u = [], [], []   # time, lagged model, model target (steady test)
        self.vo_queue = []          # (v, quality, stamp, arrival)
        self.last_vo_arrival = None
        self.last_good_stamp = None
        self.cam_healthy = True
        self.bad_since = None
        self.good_since = None
        self.n_rejected = 0
        self.still_t = 0.0
        self.gyro = 0.0
        self.src = 'model'

    # ---- inputs -------------------------------------------------------------------------------------------------
    def set_command(self, v_cmd, w_cmd=0.0):
        self.v_cmd = float(v_cmd)
        self.w_cmd = float(w_cmd)

    def set_battery(self, volts):
        if volts > 4.0:
            self.v_batt = float(volts)

    def set_gyro(self, wz):
        self.gyro = float(wz)

    def set_pitch(self, pitch, t):
        self.pitch_hist.append((float(t), float(pitch)))
        while self.pitch_hist and self.pitch_hist[0][0] < float(t) - self.hist_s:
            self.pitch_hist.pop(0)

    def _level_at(self, t):
        """True when the IMU pitch stayed within max_pitch from t - pitch_win to t + pitch_win. The bird's-eye scale assumes
        the floor seen ahead is the plane under the wheels; on a slope, at its toe or crest that is not reliable, so the
        camera is not used there (the motor model and the pitch correction carry the distance)."""
        if not self.pitch_hist:
            return True
        return all(abs(p) <= self.max_pitch for tp, p in self.pitch_hist if t - self.pitch_win <= tp <= t + self.pitch_win)

    def set_vo(self, v, quality, t, arrival=None):
        """t: the sample's stamp (middle of the camera frame interval); arrival: receipt time (default t)."""
        self.vo_queue.append((float(v), float(quality), float(t), float(t if arrival is None else arrival)))

    # ---- model ----------------------------------------------------------------------------------------------------
    def _nominal_target(self):
        return self.v_cmd * (self.v_batt / self.v_nom) / (1.0 + self.turn_k * abs(self.w_cmd))

    def _n_at(self, t):
        if not self.hist_t:
            return None
        i = bisect.bisect_left(self.hist_t, t)
        if i == 0:
            return self.hist_n[0] if t >= self.hist_t[0] - 0.05 else None
        if i >= len(self.hist_t):
            return self.hist_n[-1] if t - self.hist_t[-1] < 0.1 else None
        t0, t1 = self.hist_t[i - 1], self.hist_t[i]
        a = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        return self.hist_n[i - 1] + a * (self.hist_n[i] - self.hist_n[i - 1])

    def _steady_at(self, t, span=0.3):
        """True when the model was settled (lagged speed within 10 % of its target) from t - span to t + span: a camera
        sample is an average over its frame interval, so during a start, stop or speed change it cannot be compared with
        the model at one instant (and the model lag itself is only approximate there)."""
        i0, i1 = bisect.bisect_left(self.hist_t, t - span), bisect.bisect_right(self.hist_t, t + span)
        if i1 <= i0:
            return False
        return all(abs(self.hist_n[j] - self.hist_u[j]) <= 0.1 * abs(self.hist_u[j]) + 0.02 for j in range(i0, i1))

    def _camera(self, t):
        """Consume queued camera samples; returns True when at least one sample was used."""
        used = False
        keep = []
        for vv, q, ts, arr in self.vo_queue:
            if ts > (self.hist_t[-1] if self.hist_t else t) + 1e-6:
                keep.append((vv, q, ts, arr)); continue          # newer than the model history: wait one step
            self.last_vo_arrival = arr
            n = self._n_at(ts)
            if q < self.q_min or n is None or abs(n) < self.v_min or not self._steady_at(ts) or not self._level_at(ts):
                continue
            ref = self.k * n
            agree = abs(vv - ref) <= max(self.gate_abs, self.gate_rel * abs(ref))
            if not agree:
                self.n_rejected += 1
                self.good_since = None
                if self.bad_since is None:
                    self.bad_since = ts
                if ts - self.bad_since >= self.gate_s:
                    self.cam_healthy = False
                continue
            self.bad_since = None
            if self.good_since is None:
                self.good_since = ts
            if not self.cam_healthy:
                if ts - self.good_since < self.heal_s:
                    continue
                self.cam_healthy = True
            r = max(self.s_min, min(self.s_max, vv / n))
            gap = ts - self.last_good_stamp if self.last_good_stamp is not None else 0.1
            a = min(1.0, min(0.2, max(0.0, gap)) / self.tau_cam) * min(1.0, q / 0.8)   # capped: one sample never resets s
            self.s += a * (r - self.s)
            self.last_good_stamp = ts
            used = True
        self.vo_queue = keep
        return used

    def step(self, dt, t):
        dt = max(0.0, min(0.2, float(dt)))
        a = dt / (self.tau + dt)
        u = self._nominal_target()
        self.n += a * (u - self.n)
        self.hist_t.append(float(t)); self.hist_n.append(self.n); self.hist_u.append(u)
        while self.hist_t and self.hist_t[0] < t - self.hist_s:
            self.hist_t.pop(0); self.hist_n.pop(0); self.hist_u.pop(0)
        self._camera(t)
        fresh = (self.cam_healthy and self.last_good_stamp is not None and self.last_vo_arrival is not None
                 and t - self.last_vo_arrival <= self.vo_timeout and t - self.last_good_stamp <= self.vo_timeout + 0.5)
        moving = abs(self.n) > self.v_min
        if fresh:
            self.src = 'fused'
            # slow floor calibration of the motor gain from the trusted camera scale; a large short-term deviation (wheel
            # slip on a slick patch, a stall) is followed by s but is learned into the motor gain only if it persists k_learn_persist s
            self.dev_t = self.dev_t + dt if abs(self.s - self.k) > self.k_learn_band else 0.0
            if moving and (abs(self.s - self.k) <= self.k_learn_band or self.dev_t >= self.k_learn_persist):
                self.k = max(self.k_min, min(self.k_max, self.k + (dt / self.tau_k) * (self.s - self.k)))
        else:
            self.src = 'model'
            self.s += min(1.0, dt / self.tau_relax) * (self.k - self.s)
        v = self.s * self.n
        self.v_model = self.k * self.n
        # zero-velocity update: commanded still for still_s, and not turning now (a pushed / sliding rover rotates)
        if abs(self.v_cmd) < 0.01 and abs(self.w_cmd) < 0.01:
            self.still_t += dt
        else:
            self.still_t = 0.0
        if self.still_t >= self.still_s and abs(self.gyro) < self.still_gyro:
            v = 0.0
            self.n = 0.0
            self.v_model = 0.0
            self.src = 'zupt'
        self.v_est = v
        return v
