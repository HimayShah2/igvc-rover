"""Ramp power boost (owner 2026-12-20). Pure function, no ROS.

On a ramp the drive duty is v / 0.74 on the Mega (V_FULL_DUTY_M_S, MOTOR_MIN_DUTY 0 = off) and the duty only ramps up at 1.0 per second, so a small
command (the planner's 0.1 - 0.25 m/s in turns, creeps and approach slow-downs, or the 0.30 m/s terrain cap after a traction-loss report) leaves the
skid-steer rover without the torque to climb. While the nose points up by more than `boost_pitch_deg`, a forward command is raised to `ramp_min_v`.
"""
import math


def ramp_boost_v(v, pitch_rad, boost_pitch_deg, ramp_min_v, max_v, nearest_m, clear_m=0.6, speed_limit=0.0, enabled=True):
    """Forward command v (m/s) -> the command to publish.

    pitch_rad: IMU pitch, REP 103 (+ = nose DOWN), so nose-up by x deg is pitch = -x deg. The planner passes its tilt-zeroed pitch
    (level taken at start, `tilt_zero_at_start`): the raw rover body sits 5-7 deg nose-down on a flat floor, so a raw threshold would shift.
    The boost applies only to a forward command that is already > 0 (it never starts a stopped rover, never touches reverse or a turn on the spot),
    only while the nose-up pitch is above boost_pitch_deg, and never while an obstacle is within clear_m (nearest_m). The result is capped by max_v
    and by an active speed limit (speed_limit > 0: stop-sign, parking and similar caps stay in force).
    """
    if not enabled or v <= 0.0 or ramp_min_v <= 0.0 or boost_pitch_deg <= 0.0:
        return v
    if -math.degrees(pitch_rad) <= boost_pitch_deg:
        return v
    if nearest_m < clear_m:
        return v
    cap = max_v if speed_limit <= 0.0 else min(max_v, speed_limit)
    return max(v, min(ramp_min_v, cap))
