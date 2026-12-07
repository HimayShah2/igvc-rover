"""Speed limits for turning arcs and for approaches to a goal that carries a wanted heading (parking). Pure Python, no ROS.

PoC map 5 (2026-12-07): the rover was 1.3 m from 'Parking Approach 2 yaw=-90', the goal lay 120 deg to its right, and the rollout planner
picked v 0.6 m/s with w -1.4 rad/s (an arc of radius 0.43 m at top speed). The footprint swept 0.87 m over the tape. Nothing in the
planner tied speed to turn rate; the approach slow-down (approach_gain * distance) is 1.1 m/s at 1.3 m, so it did not bind.

turn_speed_cap : the faster an arc turns, the slower it may go (a sharp turn is made at crawl speed, nearly on the spot).
parking_speed_cap : a goal with a wanted heading (parking bay, pick bay) is approached below a speed cap inside a radius.
"""
import math


def turn_speed_cap(w, max_v, max_w, w_free=0.9, v_turn=0.2):
    """Largest speed (m/s) an arc with turn rate w (rad/s) may use.
    |w| <= w_free: max_v. |w| >= max_w: v_turn. Linear in between. w_free <= 0 switches the rule off (returns max_v)."""
    if w_free <= 0.0 or max_w <= w_free:
        return max_v
    a = abs(w)
    if a <= w_free:
        return max_v
    k = min(1.0, (a - w_free) / (max_w - w_free))
    return max(min(v_turn, max_v), max_v + (min(v_turn, max_v) - max_v) * k)


def parking_speed_cap(dist_goal, has_heading, radius, v_cap):
    """v_cap (m/s) while a goal with a wanted heading is closer than radius (m); else math.inf. v_cap <= 0 or radius <= 0 = off."""
    if has_heading and v_cap > 0.0 and radius > 0.0 and dist_goal < radius:
        return v_cap
    return math.inf
