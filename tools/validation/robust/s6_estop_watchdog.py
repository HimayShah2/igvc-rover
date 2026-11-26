#!/usr/bin/env python3
"""S6 emergency-stop and 500 ms watchdog suite (tools/validation/robust/s6_estop_watchdog.py).

Verifies:
  1. Strict firmware + UART static check (`validate_workspace.py --strict-firmware`).
  2. /cmd_vel 500 ms timeout stops the motors cleanly in Gazebo.
  3. /estop True latches: stops motors under active /cmd_vel, zeroes encoder ticks, freezes /pose,
     and keeps motors locked across a stop-then-restart /cmd_vel burst until cleared.
  4. Motion resumes only after explicit /estop False clear.
"""

import math
import os
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from igvc_msgs.msg import EncoderState
from std_msgs.msg import Bool

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, HERE)

import harness  # noqa: E402
from common import Rc  # noqa: E402
from harness import Sim, write_result  # noqa: E402

RES_DIR = os.environ.get("ROBUST_RESULTS", os.path.join(HERE, "results"))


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
    sim = Sim(stack=False, log_dir=os.environ.get("S6_LOGS"), extra_env=extra or None)
    if part:
        os.environ["GZ_PARTITION"] = part
    if dom:
        os.environ["ROS_DOMAIN_ID"] = dom
    return sim


class SafetyClient(Rc):
    def __init__(self, gt):
        super().__init__(gt)
        self.enc = None
        self.estop_pub = self.create_publisher(Bool, "/estop", 10)
        self.create_subscription(EncoderState, "/encoder_state", lambda m: setattr(self, "enc", m), 10)


def _gt_speed(rc: Rc, wall_s: float = 0.25) -> float:
    p0 = rc.rover()
    t0 = rc.sim_now()
    rc.spin_for(wall_s)
    p1 = rc.rover()
    t1 = rc.sim_now()
    if p0 is None or p1 is None or t1 <= t0:
        return 0.0
    return math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / (t1 - t0)


def main() -> int:
    checks = []

    def chk(name: str, ok: bool, detail: str):
        checks.append(dict(case=name, passed=bool(ok), detail=detail))
        print(f"  [{'PASS' if ok else 'FAIL'}] {name:<36} | {detail}", flush=True)

    vw = subprocess.run(
        ["python3", os.path.join(ROOT, "tools", "validation", "validate_workspace.py"), "--strict-firmware"],
        capture_output=True,
        text=True,
        check=False,
    )
    chk("Strict firmware & UART static check", vw.returncode == 0, f"exit={vw.returncode}")

    sim = _setup_sim()
    pose_proc = None
    rclpy.init()
    try:
        sim.start()
        pose_proc = sim._spawn(
            ["ros2", "run", "igvc_localization", "pose_estimator_node", "--ros-args", "-p", "use_sim_time:=true"],
            "pose_estimator_node",
        )
        time.sleep(2.0)

        w = SafetyClient(sim.gt)
        w.spin_for(2.0)
        print("\n== S6 E-Stop & Watchdog Suite (tools/validation/robust/s6_estop_watchdog.py) ==")

        # 1. 500 ms /cmd_vel watchdog stops motors when stream ceases
        w.teleport(-6.0, -8.5, 0.0, sync=True)
        cmd = Twist()
        cmd.linear.x = 0.50
        t0 = w.sim_now()
        while w.sim_now() - t0 < 1.5:
            w.cmd_pub.publish(cmd)
            w.spin_for(0.05)
        v_move = _gt_speed(w, 0.25)
        w.wait_sim(0.9)  # exceed 500 ms watchdog
        v_timeout = _gt_speed(w, 0.35)
        chk("500 ms /cmd_vel watchdog brake", v_move > 0.30 and v_timeout < 0.04, f"v_move={v_move:.3f} -> v_timeout={v_timeout:.3f} m/s")

        # 2. E-stop latches under active command and across idle->restart burst
        w.teleport(-6.0, -8.5, 0.0, sync=True)
        t1 = w.sim_now()
        while w.sim_now() - t1 < 1.4:
            w.cmd_pub.publish(cmd)
            w.spin_for(0.05)
        v_pre = _gt_speed(w, 0.25)

        w.estop_pub.publish(Bool(data=True))
        t2 = w.sim_now()
        while w.sim_now() - t2 < 1.0:
            w.cmd_pub.publish(cmd)
            w.spin_for(0.05)
        v_estop1 = _gt_speed(w, 0.30)

        # Pause cmd_vel, then send a fresh cmd_vel burst WITHOUT clearing /estop -> must stay latched!
        w.wait_sim(0.4)
        t_re = w.sim_now()
        while w.sim_now() - t_re < 1.0:
            w.cmd_pub.publish(cmd)
            w.spin_for(0.05)
        v_latched = _gt_speed(w, 0.30)
        enc_flag = bool(w.enc is not None and w.enc.estop)
        enc_zero = bool(w.enc is not None and all(t == 0 for t in w.enc.ticks))

        p0 = (w.est.pose.position.x, w.est.pose.position.y) if w.est else (0.0, 0.0)
        w.spin_for(0.4)
        p1 = (w.est.pose.position.x, w.est.pose.position.y) if w.est else (99.0, 99.0)
        pose_frozen = math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-4

        chk(
            "E-stop latches & blocks fresh /cmd_vel",
            v_pre > 0.30 and v_estop1 < 0.04 and v_latched < 0.04 and enc_flag and enc_zero and pose_frozen,
            f"v_pre={v_pre:.2f}, v_estop={v_estop1:.2f}, v_latched={v_latched:.2f}, estop={enc_flag}, frozen={pose_frozen}",
        )

        # 3. Resume ONLY after explicit clear
        w.estop_pub.publish(Bool(data=False))
        w.spin_for(0.5)
        cmd.linear.x = 0.45
        t3 = w.sim_now()
        while w.sim_now() - t3 < 2.4:
            w.cmd_pub.publish(cmd)
            w.spin_for(0.05)
        v_res = _gt_speed(w, 0.30)
        w.cmd_pub.publish(Twist())
        w.wait_sim(0.7)
        chk("Resume only after explicit clear", v_res > 0.25 and (w.enc is not None and not w.enc.estop), f"v_resumed={v_res:.3f} m/s, estop={w.enc.estop if w.enc else None}")

        w.destroy_node()
    finally:
        if pose_proc is not None:
            try:
                pose_proc.terminate()
            except Exception:
                pass
        rclpy.shutdown()
        sim.stop()

    passed = sum(1 for c in checks if c["passed"])
    write_result(os.path.join(RES_DIR, "s6_estop_watchdog.json"), dict(checks=checks, passed=passed, total=len(checks)))
    print(f"S6_ESTOP_WATCHDOG: {passed}/{len(checks)} passed")
    return 0 if passed == len(checks) else 1


if __name__ == "__main__":
    sys.exit(main())
