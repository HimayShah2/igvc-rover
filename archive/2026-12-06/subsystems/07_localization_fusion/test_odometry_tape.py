#!/usr/bin/env python3
"""
Subsystem 07: 5-Meter Tape Measure Odometry Calibration Tool.
Calculates real-world ground slip on turf and outputs corrected wheel radius.
"""

import math
import sys

def run_calibration_calculator():
    print("=" * 60)
    print(" 📏 SUBSYSTEM 07: 5-METER TURF ODOMETRY CALIBRATION")
    print("=" * 60)
    print("Instructions:")
    print("1. Lay a 10m tape measure straight on outdoor competition turf.")
    print("2. Align the front axle of the rover at the 0.00 m mark.")
    print("3. Command the rover to drive straight forward until the encoder logs report 5.00 m.")
    print("4. Read the physical position of the front axle on the tape measure.")
    print("-" * 60)

    # Automated check / example calculation
    cpr = 39524
    nominal_r = 0.10  # 10 cm radius
    nominal_circ = 2.0 * math.pi * nominal_r
    target_dist = 5.00  # meters
    target_revs = target_dist / nominal_circ
    target_ticks = target_revs * cpr

    print(f"Calculated Parameters (Nominal):")
    print(f"  Nominal Wheel Radius:      {nominal_r:.3f} m")
    print(f"  Nominal Circumference:     {nominal_circ:.4f} m")
    print(f"  Total Wheel Rotations:     {target_revs:.2f} revs for 5.00m")
    print(f"  Expected Encoder Ticks:    {int(target_ticks):,d} ticks\n")

    print("Field Example:")
    print("  If actual distance measured on grass is 4.35 m (due to wheel slippage):")
    actual_measured = 4.35
    slip_ratio = (target_dist - actual_measured) / target_dist
    corrected_r = nominal_r * (actual_measured / target_dist)
    print(f"  Grass Slip Ratio (s):      {slip_ratio*100:.1f}%")
    print(f"  Effective Dynamic Radius:  {corrected_r:.4f} m")
    print(f"  Recommendation: Update 'wheel_radius: {corrected_r:.4f}' in params to eliminate drift.")
    print("=" * 60)

if __name__ == '__main__':
    run_calibration_calculator()
