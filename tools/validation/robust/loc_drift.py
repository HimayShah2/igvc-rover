#!/usr/bin/env python3
"""Localization drift & checkpoint correction suite (tools/validation/robust/loc_drift.py).

Measures /pose vs Gazebo ground truth (/world/igvc_arena/dynamic_pose/info) across:
  1. Straight 10 m open-ground leg
  2. 90 deg turn (IMU sole heading authority vs wheel-only yaw)
  3. Slow (0.20 m/s) vs Fast (0.55 m/s) 3 m runs
  4. Slick-tile zone (mu = 0.30 at (29.8, -5.0))
  5. Checkpoint correction OFF vs ON at IGVC_CP_01 (5.0, 0.0) honoring max_gate_m = 0.5 m
"""

import math
import os
import subprocess
import sys
import time
from typing import Dict, List, Tuple

import rclpy
from geometry_msgs.msg import Twist
from igvc_msgs.msg import CheckpointCorrection, QRDetection

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import harness  # noqa: E402
from common import Rc  # noqa: E402
from harness import Sim, write_result  # noqa: E402

RES_DIR = os.environ.get("ROBUST_RESULTS", os.path.join(HERE, "results"))


def _wrap(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _setup_sim():
    part = os.environ.get("IGVC_GZ_PARTITION")
    dom = os.environ.get("IGVC_TEST_DOMAIN")
    if dom:
        harness.DOMAIN = dom
    extra = {}
    if part:
        extra["GZ_PARTITION"] = part
    if dom:
        extra["ROS_DOMAIN_ID"] = dom
    sim = Sim(stack=False, log_dir=os.environ.get("LOC_LOGS"), extra_env=extra or None)
    if part:
        os.environ["GZ_PARTITION"] = part
    if dom:
        os.environ["ROS_DOMAIN_ID"] = dom
    return sim


def _sync_pose(rc: Rc, x: float, y: float):
    cp = CheckpointCorrection()
    cp.checkpoint_id = 99
    cp.x = float(x)
    cp.y = float(y)
    t0 = time.time()
    while time.time() - t0 < 2.0:
        rc.cp_pub.publish(cp)
        rc.spin_for(0.05)
        if rc.est is not None and math.hypot(rc.est.pose.position.x - x, rc.est.pose.position.y - y) < 0.08:
            break


def _run_leg(
    rc: Rc,
    name: str,
    start: Tuple[float, float, float],
    cmd_fn,
    stop_cond,
    max_sim_s: float,
) -> Dict:
    sx, sy, syaw = start
    rc.teleport(sx, sy, syaw, sync=True)
    _sync_pose(rc, sx, sy)
    rc.spin_for(0.3)

    pos_errs: List[float] = []
    yaw_errs_deg: List[float] = []
    gt_pts: List[Tuple[float, float]] = []
    est_pts: List[Tuple[float, float]] = []
    t0 = rc.sim_now()
    t_prev = t0
    wheel_yaw = syaw
    wheel_yaw_errs: List[float] = []

    while rc.sim_now() - t0 < max_sim_s:
        elapsed = rc.sim_now() - t0
        v, w = cmd_fn(elapsed, rc)
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        rc.cmd_pub.publish(tw)
        rc.spin_for(0.04)

        gt = rc.rover()
        now_s = rc.sim_now()
        dt = max(0.0, now_s - t_prev)
        t_prev = now_s
        if gt is None or rc.est is None:
            continue

        gx, gy, gyaw = gt[0], gt[1], gt[3]
        ex, ey = rc.est.pose.position.x, rc.est.pose.position.y
        eyaw = _yaw(rc.est.pose.orientation)
        wheel_yaw = _wrap(wheel_yaw + w * dt)

        gt_pts.append((gx, gy))
        est_pts.append((ex, ey))
        pos_errs.append(math.hypot(ex - gx, ey - gy))
        yaw_errs_deg.append(abs(math.degrees(_wrap(eyaw - gyaw))))
        wheel_yaw_errs.append(abs(math.degrees(_wrap(wheel_yaw - gyaw))))

        if stop_cond(elapsed, (gx, gy, gyaw)):
            break

    rc.cmd_pub.publish(Twist())
    rc.wait_sim(0.8)
    gt = rc.rover()
    if gt is not None and rc.est is not None:
        final_err = math.hypot(rc.est.pose.position.x - gt[0], rc.est.pose.position.y - gt[1])
        final_yaw_err = abs(math.degrees(_wrap(_yaw(rc.est.pose.orientation) - gt[3])))
    else:
        final_err, final_yaw_err = 999.0, 999.0

    def plen(pts):
        return sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]) for i in range(1, len(pts)))

    gt_len = plen(gt_pts)
    est_len = plen(est_pts)
    return dict(
        case=name,
        samples=len(pos_errs),
        gt_dist_m=round(gt_len, 3),
        est_dist_m=round(est_len, 3),
        dist_err_m=round(abs(est_len - gt_len), 3),
        rmse_m=round(math.sqrt(sum(e * e for e in pos_errs) / max(1, len(pos_errs))), 4),
        max_err_m=round(max(pos_errs) if pos_errs else 999.0, 4),
        final_err_m=round(final_err, 4),
        yaw_max_deg=round(max(yaw_errs_deg) if yaw_errs_deg else 999.0, 2),
        final_yaw_err_deg=round(final_yaw_err, 2),
        wheel_only_yaw_max_deg=round(max(wheel_yaw_errs) if wheel_yaw_errs else 0.0, 2),
    )


def main() -> int:
    realistic = "--realistic-noise" in sys.argv
    sim = _setup_sim()
    extra_procs = []
    rclpy.init()
    try:
        sim.start()
        if realistic:
            subprocess.run(
                [
                    "ros2", "param", "set", "/simulated_esp32_bridge",
                    "enable_realistic_noise", "true",
                ],
                env=sim.env, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            for pname, pval in [
                ("imu_yaw_bias_drift_deg_per_min", "0.5"),
                ("wheel_scale_factor", "1.02"),
                ("slick_slip_gain", "0.25"),
            ]:
                subprocess.run(
                    ["ros2", "param", "set", "/simulated_esp32_bridge", pname, pval],
                    env=sim.env, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                )
        extra_procs.append(
            sim._spawn(
                ["ros2", "run", "igvc_localization", "pose_estimator_node", "--ros-args", "-p", "use_sim_time:=true", "-p", "test_mode:=true"],
                "pose_estimator_node",
            )
        )
        time.sleep(2.0)
        rc = Rc(sim.gt)
        qr_pub = rc.create_publisher(QRDetection, "/qr_detection", 10)
        rc.spin_for(2.0)

        results = []
        print("\n== Localization Drift Suite (tools/validation/robust/loc_drift.py) ==")

        # 1. Straight 10 m on clear south ground (y = -8.5)
        m1 = _run_leg(
            rc,
            "straight_10m",
            (-8.0, -8.5, 0.0),
            lambda _t, _rc: (0.55, 0.0),
            lambda _t, p: math.hypot(p[0] - (-8.0), p[1] - (-8.5)) >= 10.0,
            26.0,
        )
        m1["passed"] = m1["gt_dist_m"] >= 9.5 and m1["final_err_m"] <= 0.35 and m1["yaw_max_deg"] <= 5.0
        results.append(m1)

        # 2. 90 deg turn
        m2 = _run_leg(
            rc,
            "turn_90deg",
            (-6.0, -8.5, 0.0),
            lambda _t, _rc: (0.0, 0.85),
            lambda _t, p: abs(_wrap(p[2] - 0.0)) >= math.radians(88.0),
            8.0,
        )
        m2["passed"] = m2["yaw_max_deg"] <= 5.0 and m2["final_err_m"] <= 0.35
        results.append(m2)

        # 3a. Slow speed (0.20 m/s for 3 m)
        m3 = _run_leg(
            rc,
            "slow_0.20ms_3m",
            (-6.0, -8.5, 0.0),
            lambda _t, _rc: (0.20, 0.0),
            lambda _t, p: math.hypot(p[0] - (-6.0), p[1] - (-8.5)) >= 3.0,
            22.0,
        )
        m3["passed"] = m3["gt_dist_m"] >= 2.8 and m3["final_err_m"] <= 0.25
        results.append(m3)

        # 3b. Fast speed (0.55 m/s for 3 m)
        m4 = _run_leg(
            rc,
            "fast_0.55ms_3m",
            (-6.0, -8.5, 0.0),
            lambda _t, _rc: (0.55, 0.0),
            lambda _t, p: math.hypot(p[0] - (-6.0), p[1] - (-8.5)) >= 3.0,
            10.0,
        )
        m4["passed"] = m4["gt_dist_m"] >= 2.8 and m4["final_err_m"] <= 0.25
        results.append(m4)

        # 4. Slick-tile zone (mu = 0.30, (29.8, -5.0) -> (33.0, -5.0))
        m5 = _run_leg(
            rc,
            "slick_tile_mu03",
            (29.8, -5.0, 0.0),
            lambda _t, _rc: (0.55, 0.0),
            lambda _t, p: p[0] >= 32.8,
            12.0,
        )
        # Note: DiffDrive reports wheel rotation (may slightly diverge from GT on low mu); still measure & report honestly
        slick_tol = 1.20 if realistic else 0.60
        m5["passed"] = m5["gt_dist_m"] >= 2.5 and m5["final_err_m"] <= slick_tol and m5["yaw_max_deg"] <= 5.0
        results.append(m5)

        for r in results:
            print(
                f"  [{'PASS' if r['passed'] else 'FAIL'}] {r['case']:<18} | gt={r['gt_dist_m']:.2f}m "
                f"est={r['est_dist_m']:.2f}m | rmse={r['rmse_m']:.3f}m final_err={r['final_err_m']:.3f}m "
                f"| yaw_max={r['yaw_max_deg']:.2f}deg (cmd_yaw_err={r['wheel_only_yaw_max_deg']:.1f}deg)",
                flush=True,
            )

        # 5. Checkpoint correction OFF vs ON at IGVC_CP_01 (5.0, 0.0), max_gate_m = 0.5
        cp_results = []
        # 5a. Checkpoint correction OFF (no checkpoint_correction_node): biased +0.35 m estimate stays biased on QR
        rc.teleport(4.95, 0.0, 0.0, sync=True)
        _sync_pose(rc, 4.60, 0.35)  # inject 0.49m drift from CP_01 (5.0, 0.0)
        rc.cp_log.clear()
        qr_msg = QRDetection()
        qr_msg.tag_id = "IGVC_CP_01"
        for _ in range(5):
            qr_pub.publish(qr_msg)
            rc.spin_for(0.08)
        err_off = math.hypot(rc.est.pose.position.x - 4.95, rc.est.pose.position.y - 0.0)
        off_ok = len(rc.cp_log) == 0 and err_off > 0.30
        cp_results.append(dict(case="cp_correction_off", passed=off_ok, pose_err_m=round(err_off, 3), emitted=len(rc.cp_log)))
        print(f"  [{'PASS' if off_ok else 'FAIL'}] cp_correction_off   | err_kept={err_off:.3f}m emitted={len(rc.cp_log)}", flush=True)

        # Launch checkpoint_correction_node for 5b (outside gate) and 5c (inside 0.5m gate)
        cp_proc = sim._spawn(
            ["ros2", "run", "igvc_localization", "checkpoint_correction_node", "--ros-args", "-p", "use_sim_time:=true"],
            "checkpoint_correction_node",
        )
        extra_procs.append(cp_proc)
        time.sleep(2.0)

        # 5b. Outside gate (gap ~1.2m > 0.5m): correction MUST be rejected
        rc.teleport(3.8, 0.0, 0.0, sync=True)
        _sync_pose(rc, 3.8, 0.0)
        rc.cp_log.clear()
        for _ in range(5):
            qr_pub.publish(qr_msg)
            rc.spin_for(0.1)
        outside_ok = len(rc.cp_log) == 0 and math.hypot(rc.est.pose.position.x - 3.8, rc.est.pose.position.y) < 0.15
        cp_results.append(dict(case="cp_outside_gate_rejected", passed=outside_ok, emitted=len(rc.cp_log)))
        print(f"  [{'PASS' if outside_ok else 'FAIL'}] cp_outside_gate     | emitted={len(rc.cp_log)} (expected 0)", flush=True)

        # 5c. Inside 0.5 m gate (pose seeded at (4.70, 0.25) -> gap=0.39m <= 0.5m): snaps to (5.0, 0.0) and preserves yaw!
        rc.teleport(4.98, 0.02, 0.35, sync=True)
        _sync_pose(rc, 4.70, 0.25)
        rc.cp_log.clear()
        for _ in range(6):
            qr_pub.publish(qr_msg)
            rc.spin_for(0.1)
        err_on = math.hypot(rc.est.pose.position.x - 5.0, rc.est.pose.position.y - 0.0)
        yaw_kept = abs(_wrap(_yaw(rc.est.pose.orientation) - 0.35)) < math.radians(5.0)
        on_ok = len(rc.cp_log) >= 1 and err_on < 0.08 and yaw_kept
        cp_results.append(dict(case="cp_inside_gate_snaps", passed=on_ok, post_snap_err_m=round(err_on, 4), yaw_preserved=yaw_kept))
        print(f"  [{'PASS' if on_ok else 'FAIL'}] cp_inside_gate_on   | err_after={err_on:.4f}m yaw_preserved={yaw_kept}", flush=True)

        results.extend(cp_results)
        rc.destroy_node()

        passed = sum(1 for r in results if r["passed"])
        out = dict(checks=results, passed=passed, total=len(results))
        write_result(os.path.join(RES_DIR, "loc_drift.json"), out)
        print(f"LOC_DRIFT: {passed}/{len(results)} passed")
        return 0 if passed == len(results) else 1
    finally:
        for p in extra_procs:
            try:
                p.terminate()
            except Exception:
                pass
        rclpy.shutdown()
        sim.stop()


if __name__ == "__main__":
    sys.exit(main())
