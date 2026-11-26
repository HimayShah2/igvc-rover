#!/usr/bin/env python3
"""S2 camera verification suite (tools/validation/robust/s2_camera.py).

Tests live Gazebo camera_node detections across 1-5 m range and +-30 deg angles:
  - Signs: left/right arrows, speed 30 & 50 (dynamically spawned PNG boards), stop
  - QR: IGVC_CP_01
  - Traffic signal: red -> green -> amber (cycled via TrafficSignalStateMachine)
"""

import math
import os
import subprocess
import sys
import time

import rclpy
from igvc_msgs.msg import ArmCommand

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SIM_TOOLS_DIR = os.path.join(ROOT, "tools", "simulation")
sys.path.insert(0, HERE)
sys.path.insert(0, SIM_TOOLS_DIR)

import harness  # noqa: E402
from common import Rc  # noqa: E402
from harness import Sim, write_result  # noqa: E402
from traffic_signal_controller import SIGNAL_SEQUENCE, TrafficSignalStateMachine  # noqa: E402

RES_DIR = os.environ.get("ROBUST_RESULTS", os.path.join(HERE, "results"))
TEX_DIR = os.path.join(ROOT, "install", "igvc_simulation", "share", "igvc_simulation", "textures")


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
    sim = Sim(stack=False, log_dir=os.environ.get("S2_LOGS"), extra_env=extra or None)
    if part:
        os.environ["GZ_PARTITION"] = part
    if dom:
        os.environ["ROS_DOMAIN_ID"] = dom
    return sim


def _stow_arm(rc: Rc):
    pub = rc.create_publisher(ArmCommand, "/arm_cmd", 10)
    cmd = ArmCommand()
    cmd.joint_angles = [0.0, math.radians(75.0), math.radians(-110.0), math.radians(35.0)]
    cmd.gripper_close = False
    t0 = rc.sim_now()
    while rc.sim_now() - t0 < 3.2:
        pub.publish(cmd)
        rc.spin_for(0.1)


def _pose_view(tx: float, ty: float, dist_m: float, cam_yaw_offset_deg: float = 0.0):
    """Place rover `dist_m` in front (-X) of (tx, ty) facing +X, offset in yaw by `cam_yaw_offset_deg`."""
    return tx - dist_m, ty, math.radians(cam_yaw_offset_deg)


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
        [
            "gz",
            "service",
            "-s",
            "/world/igvc_arena/create",
            "--reqtype",
            "gz.msgs.EntityFactory",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "4000",
            "--req",
            req,
        ],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    return res.returncode == 0 and "true" in res.stdout.lower()


def _remove_temp_sign(name: str, env: dict):
    subprocess.run(
        [
            "gz",
            "service",
            "-s",
            "/world/igvc_arena/remove",
            "--reqtype",
            "gz.msgs.Entity",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "3000",
            "--req",
            f'name: "{name}", type: MODEL',
        ],
        env=env,
        capture_output=True,
        check=False,
    )


def _wait_det(rc: Rc, expected_tokens, timeout_s: float = 4.0):
    rc.qr_log.clear()
    t0 = time.time()
    while time.time() - t0 < timeout_s:
        rc.spin_for(0.1)
        tags = [tag for _, tag in rc.qr_log]
        for tag in tags:
            if any(tok in tag for tok in expected_tokens):
                return True, tag, tags
    return False, None, [tag for _, tag in rc.qr_log]


def main() -> int:
    sim = _setup_sim()
    cam_proc = None
    spawned = []
    rclpy.init()
    try:
        sim.start()
        cam_proc = sim._spawn(
            ["ros2", "run", "igvc_perception", "camera_node", "--ros-args", "-p", "use_sim_time:=true"],
            "camera_node",
        )
        time.sleep(2.5)
        rc = Rc(sim.gt)
        rc.spin_for(2.0)
        _stow_arm(rc)

        # Spawn transient speed 30 and speed 50 sign boards on open south ground (no interference)
        if _spawn_temp_sign("tmp_speed_30", "sign_speed_30.png", 10.0, -8.5, sim.env):
            spawned.append("tmp_speed_30")
        if _spawn_temp_sign("tmp_speed_50", "sign_speed_50.png", 16.0, -8.5, sim.env):
            spawned.append("tmp_speed_50")
        rc.wait_sim(0.6)

        results = []
        print("\n== S2 Camera Suite (1-5 m, +-30 deg) (tools/validation/robust/s2_camera.py) ==")

        cases = [
            # QR IGVC_CP_01 across distance & yaw offset (stay clear of cone_1 at 3.2,-0.35 on negative yaw)
            ("QR CP01 @ 1.4 m, 0 deg", (5.0, 1.0), 1.4, 0.0, ("IGVC_CP_01",)),
            ("QR CP01 @ 2.2 m, +30 deg", (5.0, 1.0), 2.2, 30.0, ("IGVC_CP_01",)),
            ("QR CP01 @ 2.0 m, -25 deg", (5.0, 1.0), 2.0, -25.0, ("IGVC_CP_01",)),
            # STOP sign across 1.2 - 4.8 m and +-30 deg
            ("STOP sign @ 1.2 m, 0 deg", (23.96, 1.5), 1.2, 0.0, ("STOP_SIGN",)),
            ("STOP sign @ 3.2 m, +30 deg", (23.96, 1.5), 3.2, 30.0, ("STOP_SIGN",)),
            ("STOP sign @ 4.8 m, -30 deg", (23.96, 1.5), 4.8, -30.0, ("STOP_SIGN",)),
            # Left & Right Arrow signs across 1.4 - 4.8 m and +-28..30 deg
            # For Arrow RIGHT at 4.3 m, view from (42.2, 0.0) so sign_turn_left at (44.0, 2.0) is outside +-42 deg FoV
            ("Arrow LEFT @ 1.4 m, 0 deg", (43.97, 2.0), 1.4, 0.0, ("ARROW_LEFT",)),
            ("Arrow LEFT @ 4.8 m, +30 deg", (43.97, 2.0), 4.8, 30.0, ("ARROW_LEFT",)),
            ("Arrow RIGHT @ 1.4 m, 0 deg", (45.97, 2.0), 1.4, 0.0, ("ARROW_RIGHT",)),
            ("Arrow RIGHT @ 4.3 m, +28 deg", (45.97, 0.0), 3.77, 0.0, ("ARROW_RIGHT",)),
            # Speed 30 & Speed 50 across 1.5 - 4.8 m and +-30 deg
            ("Speed 30 @ 1.5 m, 0 deg", (10.0, -8.5), 1.5, 0.0, ("SPEED_LIMIT",)),
            ("Speed 30 @ 4.5 m, +30 deg", (10.0, -8.5), 4.5, 30.0, ("SPEED_LIMIT",)),
            ("Speed 50 @ 1.5 m, 0 deg", (16.0, -8.5), 1.5, 0.0, ("SPEED_LIMIT",)),
            ("Speed 50 @ 4.5 m, -30 deg", (16.0, -8.5), 4.5, -30.0, ("SPEED_LIMIT",)),
        ]

        for label, (tx, ty), dist, yaw_deg, expected in cases:
            rx, ry, ryaw = _pose_view(tx, ty, dist, yaw_deg)
            rc.teleport(rx, ry, ryaw, sync=False)
            rc.wait_sim(0.8)
            ok, hit, seen = _wait_det(rc, expected, timeout_s=4.5)
            results.append(dict(case=label, passed=ok, detected=hit, samples=seen[-4:]))
            print(f"  [{'PASS' if ok else 'FAIL'}] {label:<34} -> {hit}", flush=True)

        # Traffic signal red -> green -> amber across 1.6 m (0 deg), 3.2 m (+30 deg), and 4.8 m (+30 deg, clear of stop_sign)
        sm = TrafficSignalStateMachine(world="igvc_arena", env=sim.env)
        sig_views = [
            ("1.6m, 0deg", _pose_view(26.875, 3.0, 1.6, 0.0)),
            ("3.2m, +30deg", _pose_view(26.875, 3.0, 3.2, 30.0)),
            ("4.8m, +30deg", _pose_view(26.875, 3.0, 4.8, 30.0)),
        ]
        exp_sig = {
            "red": ("TRAFFIC_LIGHT_RED",),
            "green": ("TRAFFIC_LIGHT_GREEN",),
            "amber": ("TRAFFIC_LIGHT_AMBER",),
        }
        for vlabel, (rx, ry, ryaw) in sig_views:
            rc.teleport(rx, ry, ryaw, sync=False)
            rc.wait_sim(0.6)
            for st in SIGNAL_SEQUENCE:
                set_ok = sm.set_state(st)
                rc.wait_sim(0.5)
                det_ok, hit, seen = _wait_det(rc, exp_sig[st], timeout_s=4.5)
                ok = bool(set_ok and det_ok)
                cname = f"TrafficSignal {st.upper():<5} @ {vlabel}"
                results.append(dict(case=cname, passed=ok, detected=hit, samples=seen[-4:]))
                print(f"  [{'PASS' if ok else 'FAIL'}] {cname:<34} -> {hit}", flush=True)

        sm.set_state("red")
        rc.destroy_node()
        passed = sum(1 for r in results if r["passed"])
        write_result(os.path.join(RES_DIR, "s2_camera.json"), dict(checks=results, passed=passed, total=len(results)))
        print(f"S2_CAMERA: {passed}/{len(results)} passed")
        return 0 if passed == len(results) else 1
    finally:
        for name in spawned:
            _remove_temp_sign(name, sim.env)
        if cam_proc is not None:
            try:
                cam_proc.terminate()
            except Exception:
                pass
        rclpy.shutdown()
        sim.stop()


if __name__ == "__main__":
    sys.exit(main())
