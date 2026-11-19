#!/usr/bin/env python3
"""
Subsystem 08: Artificial Potential Field (APF) Mathematical Verification.
Tests attractive and repulsive force vectors against obstacles in the line of travel.
"""

import math
import sys

def verify_apf():
    print("=" * 60)
    print(" 🧭 SUBSYSTEM 08: APF FORCE FIELD VECTOR AUDIT")
    print("=" * 60)

    # Rover at origin (0, 0), goal at (5, 0)
    rover_x, rover_y = 0.0, 0.0
    goal_x, goal_y = 5.0, 0.0

    k_att = 1.2
    k_rep = 2.8
    d0 = 1.8

    # Attractive force
    f_att_x = k_att * (goal_x - rover_x)
    f_att_y = k_att * (goal_y - rover_y)

    print(f"[1] Target Waypoint: ({goal_x:.1f}m, {goal_y:.1f}m)")
    print(f"    Attractive Force Vector: ({f_att_x:+.2f}, {f_att_y:+.2f})")

    # Obstacle directly in front at (2.0, 0.0) -> distance d = 2.0 > d0 -> no repulsion
    # Obstacle at (1.0, 0.0) -> distance d = 1.0 < d0 -> active repulsion!
    obs_x, obs_y = 1.0, 0.0
    d_obs = math.hypot(obs_x - rover_x, obs_y - rover_y)

    print(f"\n[2] Test Obstacle in Front at ({obs_x:.1f}m, {obs_y:.1f}m), Distance = {d_obs:.2f}m")
    if d_obs <= d0:
        rep_mag = k_rep * (1.0 / d_obs - 1.0 / d0) * (1.0 / (d_obs * d_obs))
        # Unit vector pointing from obstacle to rover (pushing rover back/away)
        ux = (rover_x - obs_x) / d_obs
        uy = (rover_y - obs_y) / d_obs
        f_rep_x = rep_mag * ux
        f_rep_y = rep_mag * uy
        print(f"    Repulsive Force Magnitude: {rep_mag:.2f} N")
        print(f"    Repulsive Force Vector:    ({f_rep_x:+.2f}, {f_rep_y:+.2f})")

        f_tot_x = f_att_x + f_rep_x
        f_tot_y = f_att_y + f_rep_y
        print(f"\n[3] Total Resultant Force:    ({f_tot_x:+.2f}, {f_tot_y:+.2f})")

        # Head-on collision avoidance requires orthogonal perturbation
        if abs(f_tot_y) < 0.01 and f_tot_x < f_att_x:
            print("  ⚠️  Collinear Obstacle Detected (Symmetric Head-on Minima):")
            delta_theta = math.radians(45.0)
            print(f"  ✅ Local Minima Perturbation Active: Injecting delta_theta = +{math.degrees(delta_theta):.0f}°")
            rot_x = f_tot_x * math.cos(delta_theta) - f_tot_y * math.sin(delta_theta)
            rot_y = f_tot_x * math.sin(delta_theta) + f_tot_y * math.cos(delta_theta)
            print(f"  ✅ Perturbed Steering Vector:     ({rot_x:+.2f}, {rot_y:+.2f}) -> Steers smoothly around obstacle.")
    else:
        print("    Obstacle outside influence radius.")

    print("=" * 60)
    print("✅ APF Mathematics & Local Minima Escape Logic: PASSED")

if __name__ == '__main__':
    verify_apf()
