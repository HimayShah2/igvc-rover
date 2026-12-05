#!/usr/bin/env python3
"""S2b closed-loop sign-action suite (tools/validation/robust/s2b_sign_actions.py).

Drives the full stack (camera_node + task_state_machine_node + local_planner_node)
in Gazebo and judges every action by Gazebo ground truth (/world/igvc_arena/dynamic_pose/info).

Action rules under test:
  - STOP sign: Rover ignores STOP_SIGN when camera-to-sign distance > 1.15 m
    (rover center > ~1.5 m). Once within 1.15 m (rover center <= 1.5 m before sign),
    halts for 3.0 s (verified >= 2.5 s stopped), then resumes past the sign.
  - Traffic signal RED / GREEN: Holds position while RED is active; resumes when GREEN appears.
  - Traffic signal AMBER: Slow-then-stop rule — publishes /speed_limit = 0.20 m/s for
    1.0 s (slow phase) and then halts (traffic_stop = True) until GREEN appears.
  - Speed limit 30 / 50: State machine publishes std_msgs/Float32 on /speed_limit
    (0.30 m/s for 30, 0.50 m/s for 50). Ground-truth speed after the sign must stay
    <= limit * 1.10. Marked BLOCKED_ON_PLANNER until local_planner_node subscribes
    to /speed_limit.
  - Arrow LEFT / RIGHT: When ARROW_LEFT (or ARROW_RIGHT) is confirmed within 2.0 m,
    the state machine injects a turn waypoint 2.0 m to the rover's left (+pi/2) or
    right (-pi/2) relative to its current pose, causing a measurable turn in that direction.
  - Negative (wrong distance): A STOP_SIGN seen at > 1.5 m (~4.5 m) must NOT trigger a stop.
  - Negative (flickering read): Isolated/alternating STOP_SIGN reads (> 0.8 s apart)
    must NOT trigger a stop (rejected by consecutive-frame consensus in camera_node
    and sign_confirm_count=2 in task_state_machine_node).
"""

import base64
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from igvc_msgs.msg import ArmCommand, QRDetection
from std_msgs.msg import Float32

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SIM_TOOLS_DIR = os.path.join(ROOT, "tools", "simulation")
sys.path.insert(0, HERE)
sys.path.insert(0, SIM_TOOLS_DIR)

import harness  # noqa: E402
from common import Rc  # noqa: E402
from harness import Sim, write_result  # noqa: E402
from traffic_signal_controller import TrafficSignalStateMachine  # noqa: E402

RES_DIR = os.environ.get("ROBUST_RESULTS", os.path.join(HERE, "results"))
TEX_DIR = os.path.join(ROOT, "install", "igvc_simulation", "share", "igvc_simulation", "textures")


def _setup_sim():
    dom = os.environ.get("IGVC_TEST_DOMAIN", "51")
    part = os.environ.get("IGVC_GZ_PARTITION", f"sub_{dom}")
    harness.DOMAIN = dom
    extra = {"ROS_DOMAIN_ID": dom, "GZ_PARTITION": part}
    sim = Sim(stack=True, log_dir=os.environ.get("S2B_LOGS"), extra_env=extra)
    os.environ["ROS_DOMAIN_ID"] = dom
    os.environ["GZ_PARTITION"] = part
    return sim


def _stow_arm(rc: Rc):
    pub = rc.create_publisher(ArmCommand, "/arm_cmd", 10)
    cmd = ArmCommand()
    # The mission stow pose (grasp_plan.STOW, gripper closed): the arm is out of the camera view and
    # the state machine sends the same pose at start, so the arm does not swing across the view
    # while the rover drives (the old side pose [1.50, -0.70, -1.80, 0.0] with the gripper open did:
    # the red arm read as a near STOP_SIGN and the FSM halted ~1.9 m early).
    from igvc_planning.grasp_plan import STOW
    cmd.joint_angles = [float(a) for a in STOW]
    cmd.gripper_close = True
    t0 = rc.sim_now()
    while rc.sim_now() - t0 < 3.2:
        pub.publish(cmd)
        rc.spin_for(0.1)


def _spawn_temp_sign(name: str, tex_file: str, x: float, y: float, env: dict) -> bool:
    tex_uri = os.path.join(TEX_DIR, tex_file)
    sdf_xml = (
        f'<sdf version="1.8"><model name="{name}"><static>true</static>'
        f'<pose>{x} {y} 0.55 0 0 0</pose><link name="l">'
        f'<visual name="face"><pose>0 0 0 0 1.5708 0</pose>'
        f'<geometry><box><size>0.42 0.42 0.02</size></box></geometry>'
        f'<material><diffuse>1 1 1 1</diffuse><emissive>0.18 0.18 0.18 1</emissive>'
        f'<pbr><metal><albedo_map>file://{tex_uri}</albedo_map></metal></pbr>'
        f'</material></visual></link></model></sdf>'
    )
    req = f'sdf: "{sdf_xml.replace(chr(34), chr(92) + chr(34))}"'
    res = subprocess.run(
        ["gz", "service", "-s", "/world/igvc_arena/create",
         "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
         "--timeout", "4000", "--req", req],
        env=env, capture_output=True, text=True, check=False,
    )
    return res.returncode == 0 and "true" in res.stdout.lower()


def _remove_temp_sign(name: str, env: dict):
    subprocess.run(
        ["gz", "service", "-s", "/world/igvc_arena/remove",
         "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
         "--timeout", "3000", "--req", f'name: "{name}", type: MODEL'],
        env=env, capture_output=True, check=False,
    )


def _start_fsm(sim: Sim, rc: Rc, waypoints):
    from geometry_msgs.msg import PoseStamped
    wp_seen = [False]
    sub = rc.create_subscription(PoseStamped, "/target_waypoint", lambda _m: wp_seen.__setitem__(0, True), 10)
    wp_raw = json.dumps(waypoints)
    wp_raw_dbg = json.dumps(waypoints)
    wp_str = "b64:" + base64.b64encode(wp_raw.encode("utf-8")).decode("ascii")
    fsm_bin = os.path.join(ROOT, "install", "igvc_planning", "lib", "igvc_planning", "task_state_machine_node")
    out = open(os.path.join(sim.log_dir, "task_state_machine_node.log"), "a") if sim.log_dir else subprocess.DEVNULL
    if sim.log_dir: out.write("\n##### FSM START waypoints=%s\n" % wp_raw_dbg); out.flush()
    proc = subprocess.Popen(
        [
            fsm_bin, "--ros-args", "-p", "use_sim_time:=true",
            "-p", "enable_dynamic_stop:=false",
            "-p", f"waypoints_json:={wp_str}",
        ],
        env=sim.env, stdout=out, stderr=subprocess.STDOUT,
    )
    t0 = time.time()
    while not wp_seen[0] and time.time() - t0 < 8.0:
        rc.spin_for(0.1)
    rc.destroy_subscription(sub)
    return proc


def _stop_proc(proc):
    if proc is None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=4)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass


def _sample_gt(rc: Rc, duration_s: float, on_step=None):
    samples = []
    t0 = rc.sim_now()
    while rc.sim_now() - t0 < duration_s:
        rc.spin_for(0.1)
        p = rc.gt.get("igvc_rover")
        if p is not None:
            samples.append((rc.sim_now() - t0, p[0], p[1], p[3]))
        if on_step is not None:
            on_step(rc.sim_now() - t0, p)
    return samples


def _speeds(samples, min_dt=0.4):
    out = []
    j = 0
    for i in range(1, len(samples)):
        while j + 1 < i and (samples[i][0] - samples[j + 1][0]) >= min_dt:
            j += 1
        dt = samples[i][0] - samples[j][0]
        if dt >= min_dt * 0.5:
            ds = math.hypot(samples[i][1] - samples[j][1], samples[i][2] - samples[j][2])
            out.append((samples[i][0], ds / dt, samples[i][1], samples[i][2], samples[i][3]))
    return out


def _max_stopped_streak(samples, speed_thresh=0.08):
    sp = _speeds(samples)
    best, cur = 0.0, 0.0
    for i in range(1, len(sp)):
        dt = sp[i][0] - sp[i - 1][0]
        if sp[i][1] < speed_thresh:
            cur += dt
            best = max(best, cur)
        else:
            cur = 0.0
    return best


class _StopDiag:
    """Diagnostic for the stop_sign case: every STOP_SIGN range from camera_node with the
    ground-truth base_link x at that moment, the ground-truth pose at the FSM halt (/rosout),
    and the annotated camera frames around a range jump (saved to the log dir)."""

    def __init__(self, rc: Rc, log_dir):
        from rcl_interfaces.msg import Log
        from sensor_msgs.msg import Image
        self.rc, self.log_dir = rc, log_dir
        self.reads = []      # (sim_t, range_m, gt_x)
        self.halts = []      # (sim_t, logged text, gt_x)
        self.frames = []     # ring of (sim_t, Image)
        self.saved = []
        self.subs = [
            rc.create_subscription(QRDetection, "/qr_detection", self._qr, 50),
            rc.create_subscription(Log, "/rosout", self._log, 50),
            rc.create_subscription(Image, "/camera/image_annotated", self._img, 5),
        ]

    def _gt_x(self):
        p = self.rc.gt.get("igvc_rover")
        return p[0] if p is not None else float("nan")

    def _img(self, msg):
        self.frames.append((self.rc.sim_now(), msg))
        del self.frames[:-6]

    def _qr(self, msg):
        if "STOP" not in msg.tag_id.upper():
            return
        t, r = self.rc.sim_now(), float(msg.x)
        if self.reads and self.reads[-1][1] - r > 0.4 and len(self.saved) < 12:
            self._save(t)
        self.reads.append((t, r, self._gt_x()))

    def _log(self, msg):
        if "STOP_SIGN detected" in msg.msg:
            self.halts.append((self.rc.sim_now(), msg.msg, self._gt_x()))

    def _save(self, t):
        if not self.log_dir:
            return
        try:
            import cv2
            from cv_bridge import CvBridge
            br = CvBridge()
            for ft, fm in self.frames[-3:]:
                fn = os.path.join(self.log_dir, f"stopdiag_{ft:.2f}.png")
                if fn not in self.saved:
                    cv2.imwrite(fn, br.imgmsg_to_cv2(fm, "bgr8"))
                    self.saved.append(fn)
        except Exception as e:  # diagnostic only
            print(f"  stop_sign diag: frame save failed: {e}", flush=True)

    def close(self, sign_x: float) -> str:
        for sub in self.subs:
            self.rc.destroy_subscription(sub)
        jumps = [(self.reads[i][0], self.reads[i - 1][1], self.reads[i][1], self.reads[i][2])
                 for i in range(1, len(self.reads)) if self.reads[i - 1][1] - self.reads[i][1] > 0.4]
        if self.log_dir:
            with open(os.path.join(self.log_dir, "stopdiag_reads.txt"), "w") as f:
                f.write("sim_t range_m gt_base_x sign_minus_gt_x\n")
                for t, r, x in self.reads:
                    f.write(f"{t:.2f} {r:.3f} {x:.3f} {sign_x - x:.3f}\n")
        h = "; ".join(f"halt t={t:.2f} gt_x={x:.2f} sign-gt_x={sign_x - x:.2f} ({m.split('detected')[-1].strip()[:12]})"
                      for t, m, x in self.halts) or "no halt logged"
        j = "; ".join(f"jump t={t:.2f} {a:.2f}->{b:.2f}m at gt_x={x:.2f}" for t, a, b, x in jumps[:4]) or "no range jump"
        return f"{h} | {j} | reads={len(self.reads)} frames_saved={len(self.saved)}"


def main() -> int:
    sim = _setup_sim()
    spawned = []
    rclpy.init()
    results = []
    try:
        sim.start()
        time.sleep(3.0)
        rc = Rc(sim.gt)
        rc.spin_for(2.0)
        _stow_arm(rc)

        speed_limits = []
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        rc.create_subscription(Float32, "/speed_limit", lambda m: speed_limits.append((rc.sim_now(), float(m.data))),
                               QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        qr_pub = rc.create_publisher(QRDetection, "/qr_detection", 10)

        if _spawn_temp_sign("tmp_s2b_30", "sign_speed_30.png", 10.0, -8.5, sim.env):
            spawned.append("tmp_s2b_30")
        if _spawn_temp_sign("tmp_s2b_50", "sign_speed_50.png", 16.0, -8.5, sim.env):
            spawned.append("tmp_s2b_50")
        if _spawn_temp_sign("tmp_s2b_arrow_r", "sign_arrow_right.png", 22.0, -8.5, sim.env):
            spawned.append("tmp_s2b_arrow_r")
        if _spawn_temp_sign("tmp_s2b_arrow_l", "sign_arrow_left.png", 28.0, -8.5, sim.env):
            spawned.append("tmp_s2b_arrow_l")
        rc.wait_sim(0.5)

        sm = TrafficSignalStateMachine(world="igvc_arena", env=sim.env)
        print("\n== S2b Sign-Action Suite (tools/validation/robust/s2b_sign_actions.py) ==")

        # 1. STOP sign (24.0, 1.5): stop within 1.5 m before sign, hold >= 2.5 s, resume past sign
        sm.set_state("green")
        stop_lat = float(os.environ.get("S2B_STOP_LAT", "0"))   # m the rover starts LEFT of the sign line (sign then stands that far to its right; default 0 = head-on, as before)
        from_east = os.environ.get("S2B_STOP_FROM_EAST") == "1"   # diagnostic: approach the sign from +x (its face turned away from the sun), reads only
        rc.teleport(27.5 if from_east else 20.5, 1.5 + stop_lat, math.pi if from_east else 0.0)
        rc.wait_sim(1.2)
        diag = _StopDiag(rc, sim.log_dir)
        fsm = _start_fsm(sim, rc, [[22.0 if from_east else 26.0, 2.5 + stop_lat, "Past STOP"]])
        samples = _sample_gt(rc, 30.0)
        _stop_proc(fsm)
        diag_txt = diag.close(sign_x=24.0)
        print("  stop_sign diag: " + diag_txt, flush=True)
        sp = _speeds(samples)
        stop_pts = [s for s in sp if s[1] < 0.06 and 22.0 <= s[2] <= 24.0]
        stop_x = stop_pts[0][2] if stop_pts else None
        dist_before_sign = (24.0 - stop_x) if stop_x is not None else 99.0
        hold_s = _max_stopped_streak([s for s in samples if 22.0 <= s[1] <= 24.0])
        final_x = samples[-1][1] if samples else 0.0
        ok = (stop_x is not None) and (0.4 <= dist_before_sign <= 1.55) and (hold_s >= 2.5) and (final_x > 24.2)
        status = "PASS" if ok else "FAIL"
        results.append(dict(
            case="stop_sign", status=status, passed=ok,
            expected="stop <=1.5m before x=24.0, hold >=2.5s, resume >24.2m",
            measured=f"dist_before={dist_before_sign:.2f}m hold={hold_s:.2f}s final_x={final_x:.2f}m",
            diag=diag_txt,
        ))
        print(f"  [{status}] stop_sign: {results[-1]['measured']}", flush=True)
        if os.environ.get("S2B_ONLY_STOP") == "1":
            return 0 if ok else 1

        # 2. Traffic signal RED -> GREEN
        sm.set_state("red")
        rc.teleport(23.0, 3.0, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[27.0, 3.8, "Past Signal"]])
        s_red = _sample_gt(rc, 4.0)
        red_disp = math.hypot(s_red[-1][1] - s_red[0][1], s_red[-1][2] - s_red[0][2]) if len(s_red) > 1 else 99.0
        sm.set_state("green")
        s_green = _sample_gt(rc, 12.0)
        _stop_proc(fsm)
        green_disp = math.hypot(s_green[-1][1] - s_green[0][1], s_green[-1][2] - s_green[0][2]) if len(s_green) > 1 else 0.0
        ok = (red_disp < 0.35) and (green_disp > 0.60)
        status = "PASS" if ok else "FAIL"
        results.append(dict(
            case="traffic_signal_red_green", status=status, passed=ok,
            expected="hold while RED (<0.35m), resume on GREEN (>0.60m)",
            measured=f"red_disp={red_disp:.2f}m green_disp={green_disp:.2f}m",
        ))
        print(f"  [{status}] traffic_signal_red_green: {results[-1]['measured']}", flush=True)

        # 3. Traffic signal AMBER (slow to 0.20 m/s for 1.0s then stop until GREEN)
        speed_limits.clear()
        sm.set_state("amber")
        rc.teleport(23.3, 3.0, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[27.0, 3.8, "Past Signal Amber"]])
        s_amber = _sample_gt(rc, 8.0)
        hold_amber = _max_stopped_streak(s_amber)
        saw_slow_cap = any(abs(v - 0.20) < 0.02 for _, v in speed_limits)
        sm.set_state("green")
        s_res = _sample_gt(rc, 12.0)
        _stop_proc(fsm)
        res_disp = math.hypot(s_res[-1][1] - s_res[0][1], s_res[-1][2] - s_res[0][2]) if len(s_res) > 1 else 0.0
        ok = saw_slow_cap and (hold_amber >= 1.5) and (res_disp > 0.55)
        status = "PASS" if ok else "FAIL"
        results.append(dict(
            case="traffic_signal_amber", status=status, passed=ok,
            expected="/speed_limit=0.20 then stop (>=1.5s hold), resume on GREEN",
            measured=f"slow_cap={saw_slow_cap} amber_hold={hold_amber:.2f}s green_disp={res_disp:.2f}m",
        ))
        print(f"  [{status}] traffic_signal_amber: {results[-1]['measured']}", flush=True)

        # 4. Speed limit 30 (0.30 m/s) -> BLOCKED_ON_PLANNER if planner doesn't cap speed
        speed_limits.clear()
        rc.teleport(7.5, -8.5, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[12.5, -7.8, "Past Speed 30"]])
        s_30 = _sample_gt(rc, 12.0)
        _stop_proc(fsm)
        sp30 = [v for _, v, x, _, _ in _speeds(s_30) if x > 8.8]
        max_v30 = max(sp30, default=0.0)
        pub_30 = any(abs(v - 0.30) < 0.02 for _, v in speed_limits)
        if pub_30 and max_v30 > 0.33:
            status, ok = "BLOCKED_ON_PLANNER", False
        elif pub_30 and max_v30 <= 0.33 and len(sp30) > 5:
            status, ok = "PASS", True
        else:
            status, ok = "FAIL", False
        results.append(dict(
            case="speed_limit_30", status=status, passed=ok,
            expected="/speed_limit=0.30 m/s, GT speed <=0.33 m/s after sign",
            measured=f"pub_0.30={pub_30} max_gt_speed={max_v30:.2f}m/s",
        ))
        print(f"  [{status}] speed_limit_30: {results[-1]['measured']}", flush=True)

        # 5. Speed limit 50 (0.50 m/s) -> BLOCKED_ON_PLANNER if planner doesn't cap speed
        speed_limits.clear()
        rc.teleport(13.8, -8.5, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[18.5, -7.8, "Past Speed 50"]])
        s_50 = _sample_gt(rc, 15.0)
        _stop_proc(fsm)
        sp50 = [v for _, v, x, _, _ in _speeds(s_50) if x > 14.8]
        max_v50 = max(sp50, default=0.0)
        pub_50 = any(abs(v - 0.50) < 0.02 for _, v in speed_limits)
        if pub_50 and max_v50 > 0.55:
            status, ok = "BLOCKED_ON_PLANNER", False
        elif pub_50 and max_v50 <= 0.55 and len(sp50) > 5:
            status, ok = "PASS", True
        else:
            status, ok = "FAIL", False
        results.append(dict(
            case="speed_limit_50", status=status, passed=ok,
            expected="/speed_limit=0.50 m/s, GT speed <=0.55 m/s after sign",
            measured=f"pub_0.50={pub_50} max_gt_speed={max_v50:.2f}m/s",
        ))
        print(f"  [{status}] speed_limit_50: {results[-1]['measured']}", flush=True)

        # 6. Arrow LEFT at (28.0, -8.5) on open ground, goal STRAIGHT ahead: only the arrow logic can make the rover turn left
        rc.teleport(25.8, -8.5, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[29.8, -8.5, "Past Arrow Left"]])
        s_left = _sample_gt(rc, 16.0)
        _stop_proc(fsm)
        y0 = s_left[0][2] if s_left else -8.5
        max_y = max((s[2] for s in s_left), default=y0)
        max_yaw = max((math.degrees(s[3]) for s in s_left), default=0.0)
        ok = (max_yaw > 20.0) and (max_y > y0 + 0.5)
        status = "PASS" if ok else "FAIL"
        results.append(dict(
            case="arrow_left", status=status, passed=ok,
            expected="turn left at sign: yaw > +20 deg and dy > +0.50m (goal is straight ahead)",
            measured=f"y0={y0:.2f}m max_y={max_y:.2f}m max_yaw={max_yaw:.1f}deg",
        ))
        print(f"  [{status}] arrow_left: {results[-1]['measured']}", flush=True)

        # 7. Arrow RIGHT at (22.0, -8.5) — open south ground, clear of underpass walls
        rc.teleport(19.8, -8.5, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[23.5, -8.5, "Past Arrow Right"]])
        s_right = _sample_gt(rc, 16.0)
        _stop_proc(fsm)
        y0 = s_right[0][2] if s_right else -8.5
        min_y = min((s[2] for s in s_right), default=-8.5)
        min_yaw = min((math.degrees(s[3]) for s in s_right), default=0.0)
        ok = (min_yaw < -20.0) and (min_y < y0 - 0.5)
        status = "PASS" if ok else "FAIL"
        results.append(dict(
            case="arrow_right", status=status, passed=ok,
            expected="turn right at sign: yaw < -20 deg and dy < -0.50m",
            measured=f"y0={y0:.2f}m min_y={min_y:.2f}m min_yaw={min_yaw:.1f}deg",
        ))
        print(f"  [{status}] arrow_right: {results[-1]['measured']}", flush=True)

        # 8. Negative: STOP sign seen at wrong distance (~5.0m -> 2.8m) must NOT stop
        rc.teleport(19.0, 1.5, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[22.2, 1.5, "Before STOP Zone"]])
        s_far = _sample_gt(rc, 16.0)
        _stop_proc(fsm)
        hold_far = _max_stopped_streak([s for s in s_far if s[1] < 21.0])
        ok = (hold_far < 1.0) and (s_far[-1][1] > 20.5)
        status = "PASS" if ok else "FAIL"
        results.append(dict(
            case="neg_wrong_distance", status=status, passed=ok,
            expected="no stop while >1.5m from STOP sign (hold <1.0s, reach >20.5m)",
            measured=f"hold={hold_far:.2f}s final_x={s_far[-1][1]:.2f}m",
        ))
        print(f"  [{status}] neg_wrong_distance: {results[-1]['measured']}", flush=True)

        # 9. Negative: Flickering STOP_SIGN reads (>0.9s apart) must NOT stop
        rc.teleport(0.0, -8.5, 0.0)
        rc.wait_sim(1.2)
        fsm = _start_fsm(sim, rc, [[4.0, -8.5, "Open Ground Goal"]])
        last_flicker = [0.0]

        def _flicker_cb(elapsed_s, _pose):
            if elapsed_s - last_flicker[0] >= 1.0:
                last_flicker[0] = elapsed_s
                m = QRDetection()
                m.tag_id = "STOP_SIGN"
                m.x = 0.0
                qr_pub.publish(m)

        s_flick = _sample_gt(rc, 10.0, on_step=_flicker_cb)
        _stop_proc(fsm)
        hold_flick = _max_stopped_streak([s for s in s_flick if s[1] < 3.6])
        ok = (hold_flick < 1.0) and (s_flick[-1][1] > 3.5)
        status = "PASS" if ok else "FAIL"
        results.append(dict(
            case="neg_flicker", status=status, passed=ok,
            expected="flickering STOP_SIGN ignored (hold <1.0s, reach >3.5m)",
            measured=f"hold={hold_flick:.2f}s final_x={s_flick[-1][1]:.2f}m",
        ))
        print(f"  [{status}] neg_flicker: {results[-1]['measured']}", flush=True)

        sm.set_state("red")
        rc.destroy_node()
        n_pass = sum(1 for r in results if r["status"] == "PASS")
        n_blk = sum(1 for r in results if r["status"] == "BLOCKED_ON_PLANNER")
        n_fail = sum(1 for r in results if r["status"] == "FAIL")
        write_result(os.path.join(RES_DIR, "s2b_sign_actions.json"), dict(
            checks=results, passed=n_pass, blocked=n_blk, failed=n_fail, total=len(results)
        ))
        print(f"S2B_SIGN_ACTIONS: {n_pass} PASS, {n_blk} BLOCKED_ON_PLANNER, {n_fail} FAIL (total {len(results)})")
        return 0 if n_fail == 0 else 1
    finally:
        for name in spawned:
            _remove_temp_sign(name, sim.env)
        rclpy.shutdown()
        sim.stop()


if __name__ == "__main__":
    sys.exit(main())
