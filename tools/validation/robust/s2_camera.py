#!/usr/bin/env python3
"""S2 camera verification suite (tools/validation/robust/s2_camera.py).

Tests live Gazebo camera_node detections across 1-5 m range and +-30 deg angles:
  - Signs: left/right arrows, speed 30 & 50 (dynamically spawned PNG boards), stop
  - QR: BRANCH_LEFT (decision signpost)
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
    cmd.gripper_close = True
    t0 = rc.sim_now()
    while rc.sim_now() - t0 < 3.2:
        pub.publish(cmd)
        rc.spin_for(0.1)


def _camera_model():
    """Camera intrinsics and mount from robot_geometry.yaml (the installed copy): fx, width, height, cam_x, cam_z, pitch."""
    from igvc_description.geometry import geo
    return dict(fx=float(geo("camera_focal_px", 350.5)), w=int(geo("camera_width_px", 640)), h=int(geo("camera_height_px", 480)),
                cx=float(geo("camera_x", 0.325)), cz=float(geo("camera_z", 0.40)), pitch=float(geo("camera_pitch", 0.08)))


def _fully_in_view(cam, tx, ty, zs, size, rx, ry, ryaw, margin_px=4.0):
    """True when a square target (side `size`, centre heights `zs`) centred at (tx, ty) lies completely inside the image from base pose
    (rx, ry, ryaw). Pinhole, same maths as igvc_perception.arm_view.project_base_point."""
    cxw, cyw = rx + cam["cx"] * math.cos(ryaw), ry + cam["cx"] * math.sin(ryaw)
    dx, dy = tx - cxw, ty - cyw
    f, left = dx * math.cos(ryaw) + dy * math.sin(ryaw), -dx * math.sin(ryaw) + dy * math.cos(ryaw)
    cp, sp = math.cos(cam["pitch"]), math.sin(cam["pitch"])
    for z in zs:
        for dz in (-size / 2.0, size / 2.0):
            up = z + dz - cam["cz"]
            depth = f * cp - up * sp
            if depth < 0.1:
                return False
            u = cam["w"] / 2.0 - cam["fx"] * (left + size / 2.0) / depth
            u2 = cam["w"] / 2.0 - cam["fx"] * (left - size / 2.0) / depth
            v = cam["h"] / 2.0 - cam["fx"] * (f * sp + up * cp) / depth
            if min(u, u2) < margin_px or max(u, u2) > cam["w"] - margin_px or v < margin_px or v > cam["h"] - margin_px:
                return False
    return True


def _fit_view(cam, label, tx, ty, zs, size, dist, yaw_deg):
    """Scenario placement only. A case whose target is NOT completely inside the image at this FOV cannot be detected by any camera logic,
    so it is moved: the bearing is reduced and/or the distance increased (<= 5.5 m), smallest change first. A case that already fits is
    returned unchanged (at the old 85 deg camera nothing moves). Returns (dist, yaw_deg, moved_note or None)."""
    def fits(d, y):
        rx, ry, ryaw = _pose_view(tx, ty, d, y)
        return _fully_in_view(cam, tx, ty, zs, size, rx, ry, ryaw)
    if fits(dist, yaw_deg):
        return dist, yaw_deg, None
    best = None
    sgn = 1.0 if yaw_deg >= 0 else -1.0
    for k in range(0, int(abs(yaw_deg)) + 1):
        y = yaw_deg - sgn * k
        for j in range(0, 56):
            d = dist + 0.1 * j
            if fits(d, y):
                cost = k / 30.0 + (d - dist) / 5.0
                if best is None or cost < best[0]:
                    best = (cost, d, y)
                break
    if best is None:
        return dist, yaw_deg, "NOT FITTABLE"
    return round(best[1], 2), best[2], f"moved from {dist} m, {yaw_deg:+.0f} deg to {best[1]:.1f} m, {best[2]:+.0f} deg (target outside the image at this FOV)"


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
            # Route QR on the decision signpost (BRANCH_LEFT, face 0.05 m in front of the post at x 28.0) across distance & yaw offset; QR is route selection only
            ("QR route @ 1.4 m, 0 deg", (27.95, 4.1), 1.4, 0.0, ("BRANCH_LEFT",)),
            ("QR route @ 2.2 m, +30 deg", (27.95, 4.1), 2.2, 30.0, ("BRANCH_LEFT",)),
            ("QR route @ 2.0 m, -25 deg", (27.95, 4.1), 2.0, -25.0, ("BRANCH_LEFT",)),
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

        cam_m = _camera_model()
        meta = {"QR": ((0.7,), 0.35), "STOP": ((0.33,), 0.45), "Arrow": ((0.6,), 0.35), "Speed": ((0.55,), 0.42)}
        moved = []
        for label, (tx, ty), dist, yaw_deg, expected in cases:
            zs, size = meta[label.split()[0]]
            dist, yaw_deg, note = _fit_view(cam_m, label, tx, ty, zs, size, dist, yaw_deg)
            if note:
                moved.append(f"{label}: {note}")
                print(f"  [MOVED] {label}: {note}", flush=True)
            rx, ry, ryaw = _pose_view(tx, ty, dist, yaw_deg)
            rc.teleport(rx, ry, ryaw, sync=False)
            rc.wait_sim(0.8)
            ok, hit, seen = _wait_det(rc, expected, timeout_s=4.5)
            results.append(dict(case=label, passed=ok, detected=hit, samples=seen[-4:]))
            print(f"  [{'PASS' if ok else 'FAIL'}] {label:<34} -> {hit}", flush=True)

        # Traffic signal red -> green -> amber across 1.6 m (0 deg), 3.2 m (+30 deg), and 4.8 m (+30 deg, clear of stop_sign)
        sm = TrafficSignalStateMachine(world="igvc_arena", env=sim.env)
        sig_views = [
            ("1.6m, 0deg", _pose_view(25.375, 3.0, 1.6, 0.0)),
            ("3.2m, +30deg", _pose_view(25.375, 3.0, 3.2, 30.0)),
            ("4.8m, +30deg", _pose_view(25.375, 3.0, 4.8, 30.0)),
        ]
        exp_sig = {
            "red": ("TRAFFIC_LIGHT_RED",),
            "green": ("TRAFFIC_LIGHT_GREEN",),
            "amber": ("TRAFFIC_LIGHT_AMBER",),
        }
        sig_fit = []
        for (vlabel, (rx, ry, ryaw)), (sd, sy) in zip(sig_views, ((1.6, 0.0), (3.2, 30.0), (4.8, 30.0))):
            nd, ny, note = _fit_view(cam_m, "signal " + vlabel, 25.375, 3.0, (0.84, 0.68, 0.52), 0.15, sd, sy)
            if note:
                moved.append(f"TrafficSignal @ {vlabel}: {note}")
                print(f"  [MOVED] TrafficSignal @ {vlabel}: {note}", flush=True)
                rx, ry, ryaw = _pose_view(25.375, 3.0, nd, ny)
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
        write_result(os.path.join(RES_DIR, "s2_camera.json"), dict(checks=results, passed=passed, total=len(results), moved_cases=moved))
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
