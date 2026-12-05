#!/usr/bin/env python3
"""S4 friction-grasp validation suite (tools/validation/robust/s4_grasp.py).

Tests 4-DOF arm pickup using arm_ik_solver_node + arm_manipulator_node and
Gazebo finger-friction grasping (DetachableJoint removed). Reads payload/servo/limit
specs from tools/validation/robust/s4_params.yaml.
"""

import math
import os
import subprocess
import sys
os.environ.setdefault('IGVC_ARM', '1')   # arm test: the arm is fitted (default for the PoC suite is 0)
import time
import yaml

sys.path.insert(0, os.path.dirname(__file__))
import harness
if "IGVC_TEST_DOMAIN" in os.environ:
    harness.DOMAIN = os.environ["IGVC_TEST_DOMAIN"]

import rclpy
from geometry_msgs.msg import Point
from igvc_msgs.msg import ArmCommand, ArmFeedback
from std_msgs.msg import String
from std_srvs.srv import Trigger

from common import Rc
from harness import Sim, write_result

PARAMS_PATH = os.path.join(os.path.dirname(__file__), "s4_params.yaml")
ARM_BASE_X_IN_ROVER = 0.275  # chassis_length/2 - 0.10 = 0.375 - 0.10 = 0.275 m
ARM_BASE_Z_IN_ROVER = 0.350  # chassis_height + wheel_radius
PEDESTAL_XY = (35.0, 0.0)


def _load_params():
    with open(PARAMS_PATH, "r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def _set_entity_pose(name: str, x: float, y: float, z: float, yaw: float = 0.0) -> bool:
    req = (
        f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
        f'orientation: {{z: {math.sin(yaw / 2.0)}, w: {math.cos(yaw / 2.0)}}}'
    )
    for _ in range(4):
        r = subprocess.run(
            [
                "gz", "service", "-s", "/world/igvc_arena/set_pose",
                "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000", "--req", req,
            ],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=False,
        )
        if b"true" in r.stdout:
            return True
        time.sleep(0.2)
    return False


def _fk_max_z(joints, L1=0.15, L2=0.14, L3=0.08, h0=0.12):
    _, j2, j3, j4 = joints[:4]
    z0 = ARM_BASE_Z_IN_ROVER + h0
    z_elbow = z0 + L1 * math.sin(j2)
    z_wrist = z_elbow + L2 * math.sin(j2 + j3)
    z_tip = z_wrist + L3 * math.sin(j2 + j3 + j4)
    return max(z0, z_elbow, z_wrist, z_tip)


def main() -> int:
    cfg = _load_params()
    payload_z0 = float(cfg["payload"]["pedestal_top_z_m"]) + float(cfg["payload"]["length_m"]) / 2.0
    min_lift_m = float(cfg["limits"]["min_lift_m"])
    stow_limit_m = float(cfg["limits"]["stow_height_rule_m"])
    jmin = cfg["limits"]["joint_min"]
    jmax = cfg["limits"]["joint_max"]

    # (case_name, dx, dy, dz, expect_refusal)
    cases = [
        ("nominal",              0.25,  0.00, 0.04, False),
        ("offset_left",          0.25,  0.05, 0.04, False),
        ("offset_right",         0.25, -0.05, 0.04, False),
        ("closer",               0.225, 0.00, 0.04, False),
        ("farther",              0.28,  0.00, 0.04, False),
        ("edge_of_reach",        0.30,  0.00, 0.04, False),
        ("out_of_reach_refusal", 0.48,  0.00, 0.04, True),
    ]

    gz_part = os.environ.get("IGVC_GZ_PARTITION", "robust_tests")
    sim = Sim(stack=False, extra_env={"GZ_PARTITION": gz_part}, log_dir=os.environ.get("S4_LOGS"))
    os.environ["GZ_PARTITION"] = gz_part
    extra = []
    rclpy.init()
    results = []
    try:
        sim.start()
        for pkg, exe in (
            ("igvc_localization", "pose_estimator_node"),
            ("igvc_control", "arm_ik_solver_node"),
            ("igvc_control", "arm_manipulator_node"),
        ):
            extra.append(
                sim._spawn(
                    ["ros2", "run", pkg, exe, "--ros-args", "-p", "use_sim_time:=true"],
                    exe,
                )
            )
        time.sleep(2.5)

        n = Rc(sim.gt)
        fb_log = []
        cmd_log = []
        status_log = []
        n.create_subscription(ArmFeedback, "/arm_feedback", lambda m: fb_log.append(m), 10)
        n.create_subscription(ArmCommand, "/arm_cmd", lambda m: cmd_log.append(m), 10)
        n.create_subscription(String, "/arm/status", lambda m: status_log.append(m.data), 10)
        target_pub = n.create_publisher(Point, "/arm/target_pose", 10)
        pickup_cli = n.create_client(Trigger, "/arm/execute_pickup")
        stow_cli = n.create_client(Trigger, "/arm/stow")

        pickup_cli.wait_for_service(timeout_sec=10.0)
        stow_cli.wait_for_service(timeout_sec=10.0)
        n.spin_for(1.0)

        print("\n== S4 Arm Grasp Suite (tools/validation/robust/s4_grasp.py) ==")
        for name, dx, dy, dz, expect_refusal in cases:
            # Reset rover relative to pedestal & reset payload onto pedestal
            rx = PEDESTAL_XY[0] - ARM_BASE_X_IN_ROVER - dx
            ry = PEDESTAL_XY[1] - dy
            fut_stow = stow_cli.call_async(Trigger.Request())
            t_wait = time.time()
            while not fut_stow.done() and time.time() - t_wait < 3.0:
                rclpy.spin_once(n, timeout_sec=0.05)
            n.spin_for(1.5)

            n.teleport(rx, ry, 0.0, sync=False)
            _set_entity_pose("payload_object", PEDESTAL_XY[0], PEDESTAL_XY[1], payload_z0, 0.0)
            n.spin_for(0.6)
            _set_entity_pose("payload_object", PEDESTAL_XY[0], PEDESTAL_XY[1], payload_z0, 0.0)
            n.spin_for(0.6)

            fb_log.clear()
            cmd_log.clear()
            status_log.clear()

            pt = Point(x=float(dx), y=float(dy), z=float(dz))
            for _ in range(3):
                target_pub.publish(pt)
                n.spin_for(0.05)

            fut = pickup_cli.call_async(Trigger.Request())
            t0 = time.time()
            while not fut.done() and time.time() - t0 < 3.0:
                rclpy.spin_once(n, timeout_sec=0.05)

            # Track payload height and arm state across sequence (~14s sim time max)
            max_payload_z = payload_z0
            t_sim0 = n.sim_now()
            while n.sim_now() - t_sim0 < 15.0:
                rclpy.spin_once(n, timeout_sec=0.05)
                p = sim.gt.get("payload_object")
                if p is not None and p[2] > max_payload_z:
                    max_payload_z = p[2]
                if any(s.startswith("REFUSED") or s == "SUCCEEDED" for s in status_log):
                    n.wait_sim(0.8)
                    p = sim.gt.get("payload_object")
                    if p is not None and p[2] > max_payload_z:
                        max_payload_z = p[2]
                    break

            lift_m = max_payload_z - payload_z0
            joints_ok = all(
                jmin[i] - 0.02 <= q <= jmax[i] + 0.02
                for m in fb_log
                for i, q in enumerate(m.joint_positions[:4])
            )
            reached_pre_grasp = any(not m.gripper_close for m in cmd_log)
            closed_gripper = any(m.gripper_close for m in cmd_log)
            final_joints = list(fb_log[-1].joint_positions[:4]) if fb_log else [0.0] * 4
            returned_stow = all(abs(final_joints[i] - qh) < 0.15 for i, qh in enumerate([0.0, 1.309, -1.92, 0.611]))
            stow_z_m = _fk_max_z(final_joints)
            stow_within_rule = stow_z_m <= stow_limit_m
            refused_cleanly = any(s.startswith("REFUSED") for s in status_log)

            if expect_refusal:
                p_end = sim.gt.get("payload_object")
                disp = math.hypot(p_end[0] - PEDESTAL_XY[0], p_end[1] - PEDESTAL_XY[1]) if p_end else 0.0
                ok = refused_cleanly and joints_ok and disp < 0.03
                detail = f"refused={refused_cleanly} disp={disp:.3f}m joints_ok={joints_ok}"
            else:
                ok = (
                    reached_pre_grasp
                    and closed_gripper
                    and lift_m >= min_lift_m
                    and returned_stow
                    and joints_ok
                )
                detail = (
                    f"lift={lift_m:.3f}m(>={min_lift_m}) stow={returned_stow} "
                    f"stow_z={stow_z_m:.3f}m(rule<={stow_limit_m}) joints_ok={joints_ok}"
                )

            rec = dict(
                case=name, passed=bool(ok), expect_refusal=expect_refusal,
                lift_m=round(lift_m, 4), stow_z_m=round(stow_z_m, 4),
                stow_within_rule=bool(stow_within_rule), joints_ok=bool(joints_ok),
                refused=bool(refused_cleanly),
            )
            results.append(rec)
            print(f"  [{'PASS' if ok else 'FAIL'}] {name:<22} | {detail}", flush=True)

        n.destroy_node()
    finally:
        for p in extra:
            try:
                p.terminate()
            except Exception:
                pass
        rclpy.shutdown()
        sim.stop()

    out_dir = os.environ.get("ROBUST_RESULTS", os.path.join(os.path.dirname(__file__), "results"))
    write_result(os.path.join(out_dir, "s4_grasp.json"), results)
    passed = sum(1 for r in results if r["passed"])
    print(f"S4_GRASP: {passed}/{len(results)} passed")
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
