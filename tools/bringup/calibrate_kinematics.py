#!/usr/bin/env python3
"""Kinematic calibration helpers for physical IGVC rover wheel radius and track width."""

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
    parser = argparse.ArgumentParser(description="IGVC rover kinematic calibration helper")
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_rad = sub.add_parser("wheel-radius", help="Compute wheel_radius from straight roll")
    p_rad.add_argument("--ticks", type=float, required=True, help="Average encoder ticks over roll")
    p_rad.add_argument("--distance", type=float, required=True, help="Measured distance in meters")
    p_rad.add_argument("--cpr", type=int, default=DEFAULT_CPR, help="Encoder CPR (default: 39524)")

    p_trk = sub.add_parser("track-width", help="Compute effective track_width from N-turn spin")
    p_trk.add_argument("--left-ticks", type=float, required=True, help="Average left wheel ticks")
    p_trk.add_argument("--right-ticks", type=float, required=True, help="Average right wheel ticks")
    p_trk.add_argument("--turns", type=float, default=10.0, help="Full rotations (default: 10)")
    p_trk.add_argument("--wheel-radius", type=float, default=0.10, help="Wheel radius in meters")
    p_trk.add_argument("--cpr", type=int, default=DEFAULT_CPR, help="Encoder CPR (default: 39524)")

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
