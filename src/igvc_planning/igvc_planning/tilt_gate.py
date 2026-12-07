"""Tilt gate for tape recording. Pure Python, no ROS.

The down camera looks steeply at the floor and the lane estimator projects every tape pixel onto the flat floor plane. On a ramp
(pitch) or while the body rocks (roll, pitch rate) that plane is wrong and the projected tape points land metres off. The planner
therefore records no tape points while the rover is tilted and for settle_s after it stops being tilted.

TiltGate.update(t, roll, pitch, base_tilted) is fed by every /imu/data message; tilt_at(t) says whether tape points stamped t (image
time) must be dropped. base_tilted is the planner's own flag (pitch band over the last second, added by commit 5de7b34).
"""
import math


class TiltGate:
    def __init__(self, angle_rad=0.05, rate_rad_s=0.15, settle_s=0.8):
        self.angle, self.rate, self.settle = float(angle_rad), float(rate_rad_s), float(settle_s)
        self.last_tilt_t = -1e9
        self.prev = None            # (t, pitch)
        self.pitch_rate = 0.0
        self.tilted_now = False

    def configure(self, angle_rad, rate_rad_s, settle_s):
        self.angle, self.rate, self.settle = float(angle_rad), float(rate_rad_s), float(settle_s)

    def reset(self):
        self.last_tilt_t, self.prev, self.pitch_rate, self.tilted_now = -1e9, None, 0.0, False

    def update(self, t, roll, pitch, base_tilted=False):
        """Returns True while this sample is tilted."""
        if self.prev is not None and 0.0 < t - self.prev[0] < 0.5:
            inst = (pitch - self.prev[1]) / (t - self.prev[0])
            self.pitch_rate += 0.3 * (inst - self.pitch_rate)       # low-pass: 100 Hz quaternion noise must not trip it
        elif self.prev is None or t - self.prev[0] >= 0.5:
            self.pitch_rate = 0.0
        if self.prev is None or t > self.prev[0]:
            self.prev = (t, pitch)
        self.tilted_now = (bool(base_tilted) or abs(pitch) > self.angle or abs(roll) > self.angle
                           or (self.rate > 0.0 and abs(self.pitch_rate) > self.rate))
        if self.tilted_now:
            self.last_tilt_t = max(self.last_tilt_t, t)
        return self.tilted_now

    def tilt_at(self, t):
        """True when tape points stamped t (a point in time at or before the newest IMU sample) must not be recorded."""
        return t <= self.last_tilt_t + self.settle


def quat_roll_pitch(x, y, z, w):
    """(roll, pitch) in rad of a unit quaternion, REP 103 (x forward, y left, z up; pitch + = nose down)."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch
