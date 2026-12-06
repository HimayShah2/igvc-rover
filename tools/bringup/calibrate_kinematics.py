#!/usr/bin/env python3
"""Kinematic calibration helpers: wheel radius and track width from WHEEL ENCODER TICKS.

DOES NOT WORK ON THE REAL ROVER: the real rover has no wheel encoders (open-loop motors; the Mega sends /encoder_state ticks that are always 0).
There are no ticks to type in, so both sub-commands have no valid input there. The 39524 CPR default is the RMCS-5030 figure of the retired
motor plan; the Rhino IG32 motors in the 2026-12-01 quotation have no encoder. Use this script only with a motor that has an encoder.
For the real rover: measure wheel radius, track width and wheelbase with a tape (robot_geometry.yaml) and calibrate the motor model and
the flow sensor with tools/calibration/motor_calibration.py and tools/validation/robust/flow_calib.py.
"""

import argparse
import math

DEFAULT_CPR = 39524


def calc_wheel_radius(avg_ticks: float, distance_m: float, cpr: int = DEFAULT_CPR) -> float:
    """Compute effective wheel radius (m) from straight-roll encoder ticks and tape-measured distance."""
    if avg_ticks <= 0.0 or distance_m <= 0.0:
        raise ValueError("avg_ticks and distance_m must be > 0")
    wheel_revs = avg_ticks / float(cpr)
    return distance_m / (2.0 * math.pi * wheel_revs)


def calc_effective_track_width(
    left_ticks: float,
    right_ticks: float,
    turns: float,
    wheel_radius_m: float,
    cpr: int = DEFAULT_CPR,
) -> float:
    """Compute effective skid-steer track width W (m) from an N-turn in-place spin."""
    if turns <= 0.0 or wheel_radius_m <= 0.0:
        raise ValueError("turns and wheel_radius_m must be > 0")
    meters_per_tick = (2.0 * math.pi * wheel_radius_m) / float(cpr)
    d_left = left_ticks * meters_per_tick
    d_right = right_ticks * meters_per_tick
    total_yaw_rad = 2.0 * math.pi * turns
    return abs(d_right - d_left) / total_yaw_rad


def main() -> int:
    parser = argparse.ArgumentParser(description="Wheel radius / track width from wheel-encoder ticks. NOT USABLE ON THE REAL ROVER: it has no wheel encoders (ticks are always 0). See the module docstring.")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_rad = sub.add_parser("wheel-radius", help="Compute wheel_radius from straight roll")
    p_rad.add_argument("--ticks", type=float, required=True, help="Average encoder ticks over roll (the real rover has no encoders: no such value exists there)")
    p_rad.add_argument("--distance", type=float, required=True, help="Measured distance in meters")
    p_rad.add_argument("--cpr", type=int, default=DEFAULT_CPR, help="Encoder counts per output-shaft revolution (default: 39524, the RMCS-5030 figure; the real rover has no encoder)")

    p_trk = sub.add_parser("track-width", help="Compute effective track_width from N-turn spin")
    p_trk.add_argument("--left-ticks", type=float, required=True, help="Average left wheel ticks")
    p_trk.add_argument("--right-ticks", type=float, required=True, help="Average right wheel ticks")
    p_trk.add_argument("--turns", type=float, default=10.0, help="Full rotations (default: 10)")
    p_trk.add_argument("--wheel-radius", type=float, default=0.10, help="Wheel radius in meters")
    p_trk.add_argument("--cpr", type=int, default=DEFAULT_CPR, help="Encoder counts per output-shaft revolution (default: 39524, the RMCS-5030 figure; the real rover has no encoder)")

    args = parser.parse_args()
    if args.cmd == "wheel-radius":
        r = calc_wheel_radius(args.ticks, args.distance, args.cpr)
        print(f"Calibrated wheel_radius = {r:.6f} m (diameter = {2.0 * r:.6f} m)")
    else:
        w = calc_effective_track_width(
            args.left_ticks, args.right_ticks, args.turns, args.wheel_radius, args.cpr
        )
        print(f"Calibrated effective track_width = {w:.6f} m")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
