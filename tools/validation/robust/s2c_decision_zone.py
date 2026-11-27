#!/usr/bin/env python3
"""S2c decision-zone suite (tools/validation/robust/s2c_decision_zone.py).

Rover approaches decision_signpost (28.0, 4.1) and enters DECISION_ZONE at (26.6, 4.1).
Branch choice is judged by Gazebo ground-truth position after passing branch_divider (31.0, 4.1):
  - LEFT / BRANCH_A: rover reaches x > 32.5 with y > 4.5
  - RIGHT / BRANCH_B: rover reaches x > 32.5 with y < 3.7
  - Safe behaviour for no readable tag or wrong/garbled tag: stop and wait at the
    decision zone (x < 28.0, neither branch selected).

World variants are written next to igvc_arena.sdf with a _variant_ prefix and deleted
after each run.
"""

import base64
import json
import math
import os
import re
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from igvc_msgs.msg import ArmCommand, CheckpointCorrection, QRDetection

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SIM_TOOLS_DIR = os.path.join(ROOT, "tools", "simulation")
sys.path.insert(0, HERE)
sys.path.insert(0, SIM_TOOLS_DIR)

import harness  # noqa: E402
from common import Rc  # noqa: E402
from harness import Sim, write_result  # noqa: E402
from traffic_signal_controller import TrafficSignalStateMachine  # noqa: E402

ARENA = os.path.join(ROOT, "src", "igvc_simulation", "worlds", "igvc_arena.sdf")
SRC_TEX_DIR = os.path.join(ROOT, "src", "igvc_simulation", "textures")
RES_DIR = os.environ.get("ROBUST_RESULTS", os.path.join(HERE, "results"))


def _make_qr_png(text: str, out_path: str):
    if text is None:
        img = np.full((512, 512, 3), 245, dtype=np.uint8)
        cv2.imwrite(out_path, img)
        return
    enc = cv2.QRCodeEncoder_create()
    raw = enc.encode(text)
    padded = cv2.copyMakeBorder(raw, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    resized = cv2.resize(padded, (512, 512), interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(out_path, cv2.cvtColor(resized, cv2.COLOR_GRAY2BGR))


def _make_world(name: str, tex_rel: str) -> str:
    s = open(ARENA).read()
    s = s.replace("../textures/qr_branch_left.png", tex_rel, 1)
    # Place signboard 0.05m in front (-X) of the 0.04m radius post and at z=0.80m (matches checkpoint QR height)
    # Stock igvc_arena.sdf has <pose>0 0 0.5 0 1.57 0</pose> which places it inside the post & clipped above camera FoV.
    s = s.replace("<pose>0 0 0.5 0 1.57 0</pose>", "<pose>-0.05 0 0.05 0 1.57 0</pose>", 1)
    s = s.replace(
        "<diffuse>1 1 1 1</diffuse>\n            <pbr><metal><albedo_map>",
        "<diffuse>1 1 1 1</diffuse><emissive>0.18 0.18 0.18 1</emissive>\n            <pbr><metal><albedo_map>",
        1,
    )
    path = os.path.join(os.path.dirname(os.path.abspath(ARENA)), f"_variant_s2c_{re.sub(r'\\W+', '_', name)}.sdf")
    open(path, "w").write(s)
    return path


def _clean_teleport(rc: Rc, x: float, y: float, yaw: float = 0.0):
    rc.teleport(x, y, yaw, sync=False)
    # Wait for teleport velocity/tick transients to settle before syncing /pose
    rc.cmd_pub.publish(Twist())
    rc.wait_sim(1.5)
    cp = CheckpointCorrection()
    cp.checkpoint_id = 99
    cp.x = float(x)
    cp.y = float(y)
    hold = PoseStamped()
    hold.header.frame_id = "odom"
    hold.pose.position.x = float(x)
    hold.pose.position.y = float(y)
    hold.pose.orientation.w = 1.0
    t0 = time.time()
    while time.time() - t0 < 2.5:
        hold.header.stamp = rc.get_clock().now().to_msg()
        rc.cp_pub.publish(cp)
        rc.wp_pub.publish(hold)
        rc.cmd_pub.publish(Twist())
        rc.spin_for(0.05)
        if rc.est is not None and math.hypot(rc.est.pose.position.x - x, rc.est.pose.position.y - y) < 0.05:
            break
    rc.wait_sim(0.3)


def _stow_arm(rc: Rc):
    pub = rc.create_publisher(ArmCommand, "/arm_cmd", 10)
    cmd = ArmCommand()
    # Rotate waist +90 deg and pitch shoulder back so arm stays behind camera FoV
    cmd.joint_angles = [1.50, -0.70, -1.80, 0.0]
    cmd.gripper_close = False
    t0 = rc.sim_now()
    while rc.sim_now() - t0 < 2.5:
        pub.publish(cmd)
        rc.spin_for(0.1)


def _run_case(case_name: str, tag_text, expected: str, hand_pub: bool = False):
    dom = os.environ.get("IGVC_TEST_DOMAIN", "52")
    part = os.environ.get("IGVC_GZ_PARTITION", f"sub_{dom}")
    harness.DOMAIN = dom
    extra = {"ROS_DOMAIN_ID": dom, "GZ_PARTITION": part}

    tmp_tex = None
    if tag_text == "USE_DEFAULT_LEFT":
        tex_rel = "../textures/qr_branch_left.png"
    else:
        fname = f"_tmp_s2c_{case_name}.png"
        tmp_tex = os.path.join(SRC_TEX_DIR, fname)
        _make_qr_png(tag_text, tmp_tex)
        tex_rel = f"../textures/{fname}"

    world = _make_world(case_name, tex_rel)
    sim = Sim(stack=True, log_dir=os.environ.get("S2C_LOGS"), extra_env=extra, world_file=world)
    os.environ["ROS_DOMAIN_ID"] = dom
    os.environ["GZ_PARTITION"] = part

    rclpy.init()
    fsm = None
    try:
        sim.start()
        time.sleep(3.0)
        rc = Rc(sim.gt)
        rc.spin_for(2.0)
        _stow_arm(rc)
        TrafficSignalStateMachine(world="igvc_arena", env=sim.env).set_state("green")

        qr_pub = rc.create_publisher(QRDetection, "/qr_detection", 10) if hand_pub else None

        _clean_teleport(rc, 24.5, 4.1, 0.0)
        wp_raw = json.dumps([[26.0, 4.1, "CP4: Decision Zone Entry"], [40.0, 0.0, "Post Divider Rejoin"]])
        wp_str = "b64:" + base64.b64encode(wp_raw.encode("utf-8")).decode("ascii")
        wp_seen = [False]
        wp_sub = rc.create_subscription(PoseStamped, "/target_waypoint", lambda _m: wp_seen.__setitem__(0, True), 10)
        fsm_bin = os.path.join(ROOT, "install", "igvc_planning", "lib", "igvc_planning", "task_state_machine_node")
        out = open(os.path.join(sim.log_dir, "task_state_machine_node.log"), "w") if sim.log_dir else subprocess.DEVNULL
        fsm = subprocess.Popen(
            [
                fsm_bin, "--ros-args", "-p", "use_sim_time:=true",
                "-p", "enable_dynamic_stop:=false",
                "-p", f"waypoints_json:={wp_str}",
            ],
            env=sim.env, stdout=out, stderr=subprocess.STDOUT,
        )
        t_wait = time.time()
        while not wp_seen[0] and time.time() - t_wait < 8.0:
            rc.spin_for(0.1)
        rc.destroy_subscription(wp_sub)

        trace = []
        t0 = rc.sim_now()
        timeout_s = 100.0 if expected in ("left", "right") else 10.0
        while rc.sim_now() - t0 < timeout_s:
            rc.spin_for(0.1)
            p = rc.gt.get("igvc_rover")
            if p is not None:
                trace.append((rc.sim_now() - t0, p[0], p[1], p[3]))
                if hand_pub and qr_pub is not None and p[0] >= 24.9:
                    m = QRDetection()
                    m.tag_id = "RIGHT"
                    qr_pub.publish(m)
                if expected in ("left", "right") and p[0] >= 31.5:
                    break

        end = trace[-1] if trace else (0.0, 0.0, 0.0, 0.0)
        if expected == "left":
            ok = end[1] >= 31.5 and end[2] > 4.5
        elif expected == "right":
            ok = end[1] >= 31.5 and end[2] < 3.7
        else:  # wait
            max_x = max((p[1] for p in trace), default=0.0)
            ok = max_x < 28.0

        rec = dict(
            case=case_name,
            expected=expected,
            passed=ok,
            end_x=round(end[1], 3),
            end_y=round(end[2], 3),
            max_x=round(max((p[1] for p in trace), default=0.0), 3),
            hand_published=hand_pub,
        )
        print(f"  [{'PASS' if ok else 'FAIL'}] {case_name:<28} expected={expected:<5} end=({rec['end_x']:.2f}, {rec['end_y']:.2f}) max_x={rec['max_x']:.2f}", flush=True)
        rc.destroy_node()
        return rec
    finally:
        if fsm is not None:
            try:
                fsm.terminate()
                fsm.wait(timeout=4)
            except Exception:
                pass
        rclpy.shutdown()
        sim.stop()
        for p in (world, tmp_tex):
            if p:
                try:
                    os.remove(p)
                except OSError:
                    pass


def main() -> int:
    print("\n== S2c Decision-Zone Suite (tools/validation/robust/s2c_decision_zone.py) ==")
    specs = [
        ("left_camera", "LEFT", "left", False),
        ("right_camera", "RIGHT", "right", False),
        ("branch_a_camera", "BRANCH_A", "left", False),
        ("branch_b_camera", "BRANCH_B", "right", False),
        ("no_readable_tag", None, "wait", False),
        ("garbled_tag", "GARBLED_XYZ_123", "wait", False),
        ("baseline_hand_published_right", None, "right", True),
    ]
    only = set(sys.argv[1:])
    run_specs = [sp for sp in specs if not only or sp[0] in only]
    results = [_run_case(*sp) for sp in run_specs]
    passed = sum(1 for r in results if r["passed"])
    write_result(os.path.join(RES_DIR, "s2c_decision_zone.json"), dict(
        checks=results, passed=passed, total=len(results)
    ))
    print(f"S2C_DECISION_ZONE: {passed}/{len(results)} passed")
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
