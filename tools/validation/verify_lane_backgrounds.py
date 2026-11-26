#!/usr/bin/env python3
"""
Verify CameraPerceptionNode lane/path boundary tracking across diverse
background color combinations:
  - Same inside & outside background color (grass, white concrete, yellow sand,
    dark asphalt, red clay, blue tarp) with various tape colors.
  - Different inside & outside background colors (carpet on grass, concrete on dirt,
    turf on concrete) both with tapes and without tapes (pure contrast boundary).
  - Empty uniform ground (must NOT false-trigger LANE: TRACKED).
"""

import sys
import numpy as np
import cv2
import rclpy

from igvc_perception.camera_node import CameraPerceptionNode


def make_synthetic_road(
    inside_bgr,
    outside_bgr,
    left_tape_bgr=None,
    right_tape_bgr=None,
    offset_px=0,
    turn_top_dx=0,
    width=640,
    height=480,
):
    img = np.zeros((height, width, 3), dtype=np.uint8)
    # Sky in top 40%
    img[: int(height * 0.40), :] = (230, 190, 140)
    # Outside ground in bottom 60%
    img[int(height * 0.40) :, :] = outside_bgr

    # Perspective trapezoid for the path in bottom 60%
    y_top = int(height * 0.42)
    y_bot = height - 1
    cx_top = width // 2 + offset_px // 2 + turn_top_dx
    cx_bot = width // 2 + offset_px
    hw_top = 85
    hw_bot = 230

    poly = np.array(
        [
            [cx_top - hw_top, y_top],
            [cx_top + hw_top, y_top],
            [cx_bot + hw_bot, y_bot],
            [cx_bot - hw_bot, y_bot],
        ],
        dtype=np.int32,
    )
    cv2.fillPoly(img, [poly], inside_bgr)

    if left_tape_bgr is not None:
        cv2.line(img, (cx_top - hw_top, y_top), (cx_bot - hw_bot, y_bot), left_tape_bgr, 12)
    if right_tape_bgr is not None:
        cv2.line(img, (cx_top + hw_top, y_top), (cx_bot + hw_bot, y_bot), right_tape_bgr, 12)

    return img


def main():
    rclpy.init()
    cam = CameraPerceptionNode()

    # BGR colors
    GRASS = (80, 170, 80)
    DARK_ASPHALT = (40, 40, 45)
    WHITE_CONCRETE = (235, 235, 235)
    YELLOW_SAND = (100, 215, 235)
    RED_CLAY = (65, 75, 195)
    BROWN_DIRT = (55, 95, 135)
    GREY_CONCRETE = (155, 155, 155)
    BLUE_TURF = (200, 110, 40)

    TAPE_WHITE = (245, 245, 245)
    TAPE_YELLOW = (30, 225, 240)
    TAPE_BLUE = (225, 120, 30)
    TAPE_RED = (40, 40, 230)

    cases = [
        ("1. Same In/Out: Green Grass + White/Yellow Tapes", GRASS, GRASS, TAPE_WHITE, TAPE_YELLOW, 0, 0, True),
        ("2. Same In/Out: Green Grass + Blue/Red Tapes", GRASS, GRASS, TAPE_BLUE, TAPE_RED, 0, 0, True),
        ("3. Same In/Out: White Concrete + Yellow/Red Tapes", WHITE_CONCRETE, WHITE_CONCRETE, TAPE_YELLOW, TAPE_RED, 0, 0, True),
        ("4. Same In/Out: Yellow Sand + White/Blue Tapes", YELLOW_SAND, YELLOW_SAND, TAPE_WHITE, TAPE_BLUE, 0, 0, True),
        ("5. Same In/Out: Dark Asphalt + White/Yellow Tapes", DARK_ASPHALT, DARK_ASPHALT, TAPE_WHITE, TAPE_YELLOW, 0, 0, True),
        ("6. Same In/Out: Red Clay + White/Blue Tapes", RED_CLAY, RED_CLAY, TAPE_WHITE, TAPE_BLUE, 0, 0, True),
        ("7. Diff In/Out: Dark Carpet on Grass + Yellow/White Tapes", DARK_ASPHALT, GRASS, TAPE_YELLOW, TAPE_WHITE, 0, 0, True),
        ("8. Diff In/Out: Grey Concrete on Brown Dirt (NO Tapes)", GREY_CONCRETE, BROWN_DIRT, None, None, 0, 0, True),
        ("9. Diff In/Out: Blue Turf on White Concrete (NO Tapes)", BLUE_TURF, WHITE_CONCRETE, None, None, 0, 0, True),
        ("10. Diff In/Out: Dark Asphalt on Yellow Sand (NO Tapes)", DARK_ASPHALT, YELLOW_SAND, None, None, 0, 0, True),
        ("11. Offset +80px Right (White Concrete + Red/Blue Tapes)", WHITE_CONCRETE, WHITE_CONCRETE, TAPE_RED, TAPE_BLUE, 80, 0, True),
        ("12. Empty Uniform Grass (Should NOT track)", GRASS, GRASS, None, None, 0, 0, False),
        ("13. Left Turn Curve (Same Grass + White/Yellow Tapes)", GRASS, GRASS, TAPE_WHITE, TAPE_YELLOW, 0, -140, True),
        ("14. Right Turn Curve (Diff Carpet/Grass, NO Tapes)", DARK_ASPHALT, GRASS, None, None, 0, 140, True),
    ]

    passed = 0
    for name, in_c, out_c, lt, rt, off, tdx, expect_det in cases:
        bgr = make_synthetic_road(in_c, out_c, lt, rt, offset_px=off, turn_top_dx=tdx)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        res = cam.detect_lane_and_path(bgr, gray, None)
        det = res["detected"]
        both = res["left_found"] and res["right_found"]
        lat = res["lateral_error"]
        tdir = res.get("turn_direction", "STRAIGHT")
        ok = (det == expect_det)
        if expect_det:
            ok = ok and both
            if tdx < 0:
                ok = ok and (tdir == "TURN_LEFT") and (res["heading_error_deg"] < -5.0)
            elif tdx > 0:
                ok = ok and (tdir == "TURN_RIGHT") and (res["heading_error_deg"] > 5.0)
            elif off > 0:
                ok = ok and (lat > 0.05)
            else:
                ok = ok and (abs(lat) < 0.20)
        passed += int(ok)
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] {name}: det={det}, L/R=({res['left_found']},{res['right_found']}), lat={lat:+.3f}, hdg={res['heading_error_deg']:+.1f}°, dir={tdir}")

    cam.destroy_node()
    rclpy.shutdown()
    print(f"\nRESULT: {passed}/{len(cases)} PASSED")
    sys.exit(0 if passed == len(cases) else 1)


if __name__ == "__main__":
    main()
