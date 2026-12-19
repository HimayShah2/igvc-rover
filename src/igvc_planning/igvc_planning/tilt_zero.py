"""Start-of-run IMU level (auto-zero). Pure Python, no ROS.

The BNO085 mount shifts, so a rover standing on level floor can read several degrees of roll / pitch (2026-12-18: -2.8 deg, 2026-12-19:
over 6 deg). Every tilt gate then misfires (the planner ignored every LiDAR scan on 2026-12-19). TiltZero takes the attitude of the first
`zero_s` seconds of IMU samples as level and returns tilt relative to it. Heading (yaw) is not handled here.

Use (identical copies in igvc_planning and igvc_localization, no cross-package import):
    tz = TiltZero(zero_s=1.0, max_deg=12.0, log=node.get_logger())
    roll, pitch = tz.update(t_s, roll_raw, pitch_raw, moving=False)   # corrected values

While collecting, update() returns (0.0, 0.0): the rover stands still and the level is not known yet. The window ends after `zero_s`
seconds from the first sample, or when `moving` is True (the rover is commanded to move; the samples so far are used, and with no
sample the offset stays 0). The mean is circular (roll near +-pi with the flipped mount). The offset is applied even when it is above
`max_deg` (an ERROR is logged: rover not on level ground, or IMU loose).
"""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def circ_mean(angles):
    if not angles:
        return 0.0
    return math.atan2(sum(math.sin(a) for a in angles), sum(math.cos(a) for a in angles))


class TiltZero:
    def __init__(self, zero_s=1.0, max_deg=12.0, log=None):
        self.zero_s, self.max_rad = float(zero_s), math.radians(float(max_deg))
        self.log = log
        self.reset()

    def reset(self):
        self.done = False
        self.roll_off = 0.0
        self.pitch_off = 0.0
        self.too_large = False
        self._t0 = None
        self._rolls, self._pitches = [], []

    def update(self, t, roll, pitch, moving=False):
        """Feed one raw (roll, pitch) sample (rad) at time t (s). Returns the corrected (roll, pitch)."""
        if not self.done:
            if self._t0 is None:
                self._t0 = float(t)
            if not moving:
                self._rolls.append(float(roll))
                self._pitches.append(float(pitch))
            if moving or float(t) - self._t0 >= self.zero_s:
                self._finish()
            else:
                return 0.0, 0.0
        return wrap(roll - self.roll_off), wrap(pitch - self.pitch_off)

    def _finish(self):
        self.done = True
        self.roll_off, self.pitch_off = circ_mean(self._rolls), circ_mean(self._pitches)
        self._rolls, self._pitches = [], []
        self.too_large = max(abs(self.roll_off), abs(self.pitch_off)) > self.max_rad
        if self.log is not None:
            self.log.info(f'IMU tilt zeroed at start: roll {math.degrees(self.roll_off):.1f} deg, pitch {math.degrees(self.pitch_off):.1f} deg')
            if self.too_large:
                self.log.error(f'IMU tilt offset above tilt_zero_max_deg {math.degrees(self.max_rad):.1f} deg: rover not standing on level '
                               'ground, or the IMU is loose. The offset is applied anyway.')
