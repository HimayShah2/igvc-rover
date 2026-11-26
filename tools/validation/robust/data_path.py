#!/usr/bin/env python3
"""Encoder & IMU data-path verification (tools/validation/robust/data_path.py).

Verifies simulated_esp32_bridge (/encoder_state @ 50 Hz, 39,524 CPR) + Gazebo/derived /imu/data (@ 100 Hz):
  - Publish rates (50 Hz encoder, 100 Hz IMU, plus 100 Hz derived-from-odometry IMU mode)
  - 39,524 CPR integer quantization and non-drifting phase integration
  - Non-zero encoder & IMU noise variance during motion
  - Sign conventions: forward, reverse, spin left (+w), spin right (-w)
  - E-stop latching on EncoderState.estop and zero tick output
"""

import math
import os
import statistics
import sys
import time
from typing import List

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from igvc_msgs.msg import EncoderState
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import harness  # noqa: E402
from common import Rc  # noqa: E402
from harness import Sim, write_result  # noqa: E402

RES_DIR = os.environ.get("ROBUST_RESULTS", os.path.join(HERE, "results"))
TICKS_PER_METER = 39524.0 / (2.0 * math.pi * 0.10)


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
    sim = Sim(stack=False, log_dir=os.environ.get("DATAPATH_LOGS"), extra_env=extra or None)
    if part:
        os.environ["GZ_PARTITION"] = part
    if dom:
        os.environ["ROS_DOMAIN_ID"] = dom
    return sim


class DataPathProbe(Rc):
    def __init__(self, gt):
        super().__init__(gt)
        self.enc_msgs: List[EncoderState] = []
        self.imu_msgs: List[Imu] = []
        self.derived_imu_msgs: List[Imu] = []
        self.enc_times: List[float] = []
        self.imu_times: List[float] = []
        self.estop_pub = self.create_publisher(Bool, "/estop", 10)
        self.create_subscription(EncoderState, "/encoder_state", self._enc_cb, 20)
        self.create_subscription(Imu, "/imu/data", self._imu_cb, qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/derived_check", lambda m: self.derived_imu_msgs.append(m), qos_profile_sensor_data)

    def _enc_cb(self, m: EncoderState):
        self.enc_msgs.append(m)
        self.enc_times.append(self.sim_now())

    def _imu_cb(self, m: Imu):
        self.imu_msgs.append(m)
        t_imu = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.imu_times.append(t_imu if t_imu > 0.0 else self.sim_now())

    def clear_streams(self):
        self.enc_msgs.clear()
        self.imu_msgs.clear()
        self.derived_imu_msgs.clear()
        self.enc_times.clear()
        self.imu_times.clear()


def _drive_sample(p: DataPathProbe, vx: float, wz: float, dur_s: float):
    p.clear_streams()
    tw = Twist()
    tw.linear.x = float(vx)
    tw.angular.z = float(wz)
    t0 = p.sim_now()
    while p.sim_now() - t0 < dur_s:
        p.cmd_pub.publish(tw)
        p.spin_for(0.04)
    p.cmd_pub.publish(Twist())
    p.wait_sim(0.6)


def main() -> int:
    sim = _setup_sim()
    derived_proc = None
    rclpy.init()
    try:
        sim.start()
        derived_proc = sim._spawn(
            [
                "ros2",
                "run",
                "igvc_simulation",
                "simulated_esp32_bridge",
                "--ros-args",
                "-r",
                "__node:=derived_imu_probe",
                "-r",
                "/encoder_state:=/encoder_state_unused",
                "-r",
                "/arm_feedback:=/arm_feedback_unused",
                "-p",
                "publish_derived_imu:=true",
                "-p",
                "imu_topic:=/imu/derived_check",
                "-p",
                "use_sim_time:=true",
            ],
            "derived_imu_probe",
        )
        time.sleep(2.5)
        p = DataPathProbe(sim.gt)
        p.spin_for(2.0)

        checks = []

        def chk(name: str, ok: bool, detail: str):
            checks.append(dict(case=name, passed=bool(ok), detail=detail))
            print(f"  [{'PASS' if ok else 'FAIL'}] {name:<32} | {detail}", flush=True)

        print("\n== Encoder / IMU Data-Path Suite (tools/validation/robust/data_path.py) ==")

        # 1. Rate checks (nominal 50 Hz /encoder_state, 100 Hz /imu/data, ~100 Hz derived IMU in sim time)
        p.clear_streams()
        p.wait_sim(2.5)
        enc_hz = (len(p.enc_times) - 1) / max(1e-6, p.enc_times[-1] - p.enc_times[0]) if len(p.enc_times) > 2 else 0.0
        imu_hz = (len(p.imu_times) - 1) / max(1e-6, p.imu_times[-1] - p.imu_times[0]) if len(p.imu_times) > 2 else 0.0
        chk("Rate: /encoder_state (~50 Hz)", 40.0 <= enc_hz <= 60.0, f"{enc_hz:.1f} sim-Hz ({len(p.enc_msgs)} msgs)")
        chk("Rate: /imu/data (~100 Hz)", 75.0 <= imu_hz <= 125.0, f"{imu_hz:.1f} sim-Hz ({len(p.imu_msgs)} msgs)")
        chk("Derived IMU publisher active", len(p.derived_imu_msgs) >= 100, f"{len(p.derived_imu_msgs)} msgs in 2.5 sim-s")

        # 2. Forward drive: quantization, CPR scale, inter-wheel noise & positive signs
        p.teleport(-6.0, -8.5, 0.0, sync=False)
        p.spin_for(0.5)
        gt0 = p.rover()
        _drive_sample(p, 0.50, 0.0, 3.0)
        gt1 = p.rover()
        gt_dist = math.hypot(gt1[0] - gt0[0], gt1[1] - gt0[1])
        enc_dist = sum(sum(int(t) for t in m.ticks) / 6.0 for m in p.enc_msgs) / TICKS_PER_METER
        all_ints = bool(p.enc_msgs) and all(
            np.issubdtype(np.asarray(m.ticks).dtype, np.integer) and len(m.ticks) == 6
            for m in p.enc_msgs
        )
        left_spreads = [max(m.ticks[:3]) - min(m.ticks[:3]) for m in p.enc_msgs if abs(sum(m.ticks[:3])) > 30]
        imu_ax_std = statistics.pstdev([m.linear_acceleration.x for m in p.imu_msgs]) if len(p.imu_msgs) > 5 else 0.0
        mean_l = statistics.mean(sum(m.ticks[:3]) / 3.0 for m in p.enc_msgs)
        mean_r = statistics.mean(sum(m.ticks[3:]) / 3.0 for m in p.enc_msgs)

        chk("39,524 CPR scale & int quantization", all_ints and abs(enc_dist - gt_dist) <= 0.12, f"enc={enc_dist:.3f}m vs gt={gt_dist:.3f}m (ints={all_ints})")
        chk("Noise present on encoders & IMU", (max(left_spreads) > 0 if left_spreads else False) and imu_ax_std > 1e-3, f"max_wheel_spread={max(left_spreads) if left_spreads else 0}, imu_ax_std={imu_ax_std:.4f}")
        chk("Sign forward (+vx -> L>0, R>0)", mean_l > 5.0 and mean_r > 5.0, f"L_avg={mean_l:.1f}, R_avg={mean_r:.1f} ticks/step")

        # 3. Reverse sign convention
        p.teleport(-6.0, -8.5, 0.0, sync=False)
        _drive_sample(p, -0.35, 0.0, 2.0)
        rev_l = statistics.mean(sum(m.ticks[:3]) / 3.0 for m in p.enc_msgs)
        rev_r = statistics.mean(sum(m.ticks[3:]) / 3.0 for m in p.enc_msgs)
        chk("Sign reverse (-vx -> L<0, R<0)", rev_l < -5.0 and rev_r < -5.0, f"L_avg={rev_l:.1f}, R_avg={rev_r:.1f} ticks/step")

        # 4. Spin LEFT (+wz) & Spin RIGHT (-wz) sign conventions on encoders + IMU wz
        p.teleport(-6.0, -8.5, 0.0, sync=False)
        _drive_sample(p, 0.0, 0.9, 2.0)
        sp_l = statistics.mean(sum(m.ticks[:3]) / 3.0 for m in p.enc_msgs)
        sp_r = statistics.mean(sum(m.ticks[3:]) / 3.0 for m in p.enc_msgs)
        wz_left = statistics.mean(m.angular_velocity.z for m in p.imu_msgs)
        chk("Sign spin left (+wz -> L<0, R>0, wz>0)", sp_l < -5.0 and sp_r > 5.0 and wz_left > 0.2, f"L={sp_l:.1f}, R={sp_r:.1f}, imu_wz={wz_left:+.2f}")

        _drive_sample(p, 0.0, -0.9, 2.0)
        sr_l = statistics.mean(sum(m.ticks[:3]) / 3.0 for m in p.enc_msgs)
        sr_r = statistics.mean(sum(m.ticks[3:]) / 3.0 for m in p.enc_msgs)
        wz_right = statistics.mean(m.angular_velocity.z for m in p.imu_msgs)
        chk("Sign spin right (-wz -> L>0, R<0, wz<0)", sr_l > 5.0 and sr_r < -5.0 and wz_right < -0.2, f"L={sr_l:.1f}, R={sr_r:.1f}, imu_wz={wz_right:+.2f}")

        # 5. E-stop handling in EncoderState
        p.estop_pub.publish(Bool(data=True))
        _drive_sample(p, 0.5, 0.0, 1.0)
        estop_true = any(m.estop for m in p.enc_msgs) and all(t == 0 for m in p.enc_msgs[-5:] for t in m.ticks)
        p.estop_pub.publish(Bool(data=False))
        p.spin_for(0.4)
        estop_cleared = not p.enc_msgs[-1].estop
        chk("E-stop latches estop=True & zeros ticks", estop_true and estop_cleared, f"estop_held={estop_true}, cleared={estop_cleared}")

        p.destroy_node()
        passed = sum(1 for c in checks if c["passed"])
        write_result(os.path.join(RES_DIR, "data_path.json"), dict(checks=checks, passed=passed, total=len(checks)))
        print(f"DATA_PATH: {passed}/{len(checks)} passed")
        return 0 if passed == len(checks) else 1
    finally:
        if derived_proc is not None:
            try:
                derived_proc.terminate()
            except Exception:
                pass
        rclpy.shutdown()
        sim.stop()


if __name__ == "__main__":
    sys.exit(main())
