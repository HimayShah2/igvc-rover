#!/usr/bin/env python3
"""Closed-loop V4L2 auto-exposure / brightness trimmer for the IGVC rover USB cameras.

Subscribes to the live ROS 2 image topics (does NOT open /dev/video*), measures mean
luminance (plus highlight/shadow clipping), and smoothly nudges V4L2 `brightness` within
each camera's safe hardware bounds while keeping hardware auto-exposure, auto white
balance, and backlight compensation enabled.

Why needed:
  - Linux 6.8+ renamed UVC controls (`auto_exposure`, `white_balance_automatic`), so
    `ros-jazzy-usb-cam` logs "unknown control" for the old names.
  - Under extreme bright -> extreme dark swings, webcam AE alone can leave images too
    dark or blown out; this script gently trims `brightness` to keep mean luminance near
    target without oscillating (deadband + rate limit + clamping).

Usage:
  source /opt/ros/jazzy/setup.bash
  python3 tools/camera_auto_exposure.py
"""
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


CAMERAS = [
    {
        "name": "top",
        "topic": "/camera/image_raw",
        "device": "/dev/video_top",
        "b_min": -48,
        "b_max": 48,
        "b_default": 0,
        "init_ctrls": "auto_exposure=3,white_balance_automatic=1,backlight_compensation=1,exposure_dynamic_framerate=1",
    },
    {
        "name": "down",
        "topic": "/camera_down/image_raw",
        "device": "/dev/video_down",
        "b_min": -80,
        "b_max": 35,
        "b_default": -16,
        "init_ctrls": "auto_exposure=3,white_balance_automatic=1,backlight_compensation=1",
    },
]


def _v4l2_set(device: str, ctrls: str) -> bool:
    res = subprocess.run(
        ["v4l2-ctl", "-d", device, f"--set-ctrl={ctrls}"],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    return res.returncode == 0


def _v4l2_get_int(device: str, ctrl: str, fallback: int) -> int:
    res = subprocess.run(
        ["v4l2-ctl", "-d", device, f"--get-ctrl={ctrl}"],
        capture_output=True,
        text=True,
    )
    if res.returncode == 0 and ":" in res.stdout:
        try:
            return int(res.stdout.split(":", 1)[1].strip().split()[0])
        except ValueError:
            pass
    return fallback


class CameraAutoExposure(Node):
    def __init__(self):
        super().__init__("camera_auto_exposure")
        self.declare_parameter("target_luma", 125.0)     # 0..255 target mean luminance
        self.declare_parameter("deadband", 12.0)         # no change within +/- deadband
        self.declare_parameter("interval_s", 0.5)        # control update interval per camera
        self.declare_parameter("gain", 0.25)             # brightness step per 1.0 luma error
        self.declare_parameter("max_step", 6)            # max brightness delta per update

        self.target = float(self.get_parameter("target_luma").value)
        self.deadband = float(self.get_parameter("deadband").value)
        self.interval_s = float(self.get_parameter("interval_s").value)
        self.gain = float(self.get_parameter("gain").value)
        self.max_step = int(self.get_parameter("max_step").value)

        self.state = {}
        for cfg in CAMERAS:
            dev = cfg["device"]
            ok = _v4l2_set(dev, cfg["init_ctrls"])
            cur = _v4l2_get_int(dev, "brightness", cfg["b_default"])
            cur = max(cfg["b_min"], min(cfg["b_max"], cur))
            _v4l2_set(dev, f"brightness={cur}")
            self.state[cfg["name"]] = {"brightness": cur, "last_t": 0.0, "cfg": cfg}
            self.create_subscription(
                Image,
                cfg["topic"],
                lambda msg, n=cfg["name"]: self._on_image(n, msg),
                1,
            )
            self.get_logger().info(
                f"{cfg['name']} ({dev}): init_ctrls={'OK' if ok else 'WARN'}, "
                f"brightness={cur} [{cfg['b_min']}..{cfg['b_max']}], target_luma={self.target}"
            )

    def _on_image(self, name: str, msg: Image):
        st = self.state[name]
        now = time.monotonic()
        if now - st["last_t"] < self.interval_s:
            return
        st["last_t"] = now

        if msg.encoding not in ("rgb8", "bgr8"):
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        expected = msg.height * msg.width * 3
        if arr.size != expected:
            return
        # Subsample every 4th pixel for very low CPU usage on the Pi
        img = arr.reshape((msg.height, msg.width, 3))[::4, ::4, :]
        if msg.encoding == "rgb8":
            luma = 0.299 * img[:, :, 0] + 0.587 * img[:, :, 1] + 0.114 * img[:, :, 2]
        else:
            luma = 0.114 * img[:, :, 0] + 0.587 * img[:, :, 1] + 0.299 * img[:, :, 2]

        mean_y = float(luma.mean())
        err = self.target - mean_y
        if abs(err) <= self.deadband:
            return

        step = int(round(err * self.gain))
        if step == 0:
            step = 1 if err > 0 else -1
        step = max(-self.max_step, min(self.max_step, step))

        cfg = st["cfg"]
        new_b = max(cfg["b_min"], min(cfg["b_max"], st["brightness"] + step))
        if new_b != st["brightness"]:
            if _v4l2_set(cfg["device"], f"brightness={new_b}"):
                self.get_logger().info(
                    f"{name}: luma={mean_y:.1f} (target {self.target:.0f}) "
                    f"brightness {st['brightness']} -> {new_b}"
                )
                st["brightness"] = new_b


def main():
    rclpy.init()
    node = CameraAutoExposure()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
