#!/usr/bin/env python3
"""Verify that CameraPerceptionNode detects RED -> GREEN -> AMBER from Gazebo Harmonic."""

import math
import os
import signal
import subprocess
import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image

from igvc_perception.camera_node import CameraPerceptionNode

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "simulation"))
from traffic_signal_controller import SIGNAL_SEQUENCE, TrafficSignalStateMachine  # noqa: E402


EXPECTED_TAG = {
    "red": "TRAFFIC_LIGHT_RED",
    "green": "TRAFFIC_LIGHT_GREEN",
    "amber": "TRAFFIC_LIGHT_AMBER",
}


class SignalCameraWatcher(Node):
    """Receives /camera/image_raw frames and evaluates CameraPerceptionNode output."""

    def __init__(self):
        super().__init__("signal_camera_watcher")
        self.bridge = CvBridge()
        self.latest_bgr = None
        self.frame_seq = 0
        self.create_subscription(Image, "/camera/image_raw", self._cb, 10)

    def _cb(self, msg: Image):
        self.latest_bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        self.frame_seq += 1


def main() -> int:
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "46"
    os.environ["ROS_DOMAIN_ID"] = "46"
    env["GALLIUM_DRIVER"] = "llvmpipe"
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["MESA_GL_VERSION_OVERRIDE"] = "3.3"

    sim_proc = subprocess.Popen(
        [
            "ros2",
            "launch",
            "igvc_simulation",
            "simulation.launch.py",
            "gui:=false",
            "start_stack:=false",
        ],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )

    rclpy.init()
    watcher = SignalCameraWatcher()
    cam_node = CameraPerceptionNode()
    sm = TrafficSignalStateMachine(world="igvc_arena", env=env)
    results = {}

    try:
        t0 = time.time()
        while (time.time() - t0 < 20.0) and watcher.latest_bgr is None:
            rclpy.spin_once(watcher, timeout_sec=0.1)

        if watcher.latest_bgr is None:
            print("❌ Timed out waiting for /camera/image_raw")
            return 1

        # Park rover at (25.2, 2.40) facing +X so traffic_signal (27.0, 3.0) sits clear of center arm occlusion
        yaw = 0.0
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)
        for _ in range(3):
            res = subprocess.run(
                [
                    "gz",
                    "service",
                    "-s",
                    "/world/igvc_arena/set_pose",
                    "--reqtype",
                    "gz.msgs.Pose",
                    "--reptype",
                    "gz.msgs.Boolean",
                    "--timeout",
                    "4000",
                    "--req",
                    f'name: "igvc_rover", position: {{x: 25.2, y: 2.40, z: 0.15}}, orientation: {{z: {qz:.6f}, w: {qw:.6f}}}',
                ],
                env=env,
                capture_output=True,
                text=True,
                check=False,
            )
            if "true" in res.stdout.lower():
                break
            time.sleep(0.3)

        # Wait briefly for Gazebo sensors to settle at new pose
        t_settle = time.time()
        while time.time() - t_settle < 1.5:
            rclpy.spin_once(watcher, timeout_sec=0.05)

        for state in SIGNAL_SEQUENCE:
            ok_set = sm.set_state(state)
            cam_node.consensus_buffer.clear()
            start_seq = watcher.frame_seq

            detected = []
            consensus_hit = None
            t_state = time.time()
            while time.time() - t_state < 6.0:
                rclpy.spin_once(watcher, timeout_sec=0.05)
                if watcher.frame_seq <= start_seq + 1 or watcher.latest_bgr is None:
                    continue
                bgr = watcher.latest_bgr
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                tag, _, _ = cam_node.detect_traffic_features_and_signs(bgr, gray)
                detected.append(tag)
                cons = cam_node.filter_sign_consensus(tag)
                if cons == EXPECTED_TAG[state]:
                    consensus_hit = cons
                    break
                start_seq = watcher.frame_seq

            passed = ok_set and (consensus_hit == EXPECTED_TAG[state])
            results[state] = passed
            status = "✅ PASS" if passed else "❌ FAIL"
            print(
                f"  [{status}] state={state.upper():<5} -> consensus={consensus_hit} "
                f"(raw samples={detected[-5:]})"
            )

    finally:
        try:
            os.killpg(os.getpgid(sim_proc.pid), signal.SIGTERM)
            sim_proc.wait(timeout=5)
        except Exception:
            try:
                os.killpg(os.getpgid(sim_proc.pid), signal.SIGKILL)
            except Exception:
                pass
        cam_node.destroy_node()
        watcher.destroy_node()
        rclpy.shutdown()

    passed_n = sum(1 for v in results.values() if v)
    print(f"\nTraffic signal camera test: {passed_n}/{len(SIGNAL_SEQUENCE)} states verified")
    return 0 if passed_n == len(SIGNAL_SEQUENCE) else 1


if __name__ == "__main__":
    sys.exit(main())
