"""IMU gate (pure Python, no ROS). The rover has no wheel encoders: the IMU is the only heading source, so it must never drive without one.

imu_ok(last_t, now, timeout): True when an IMU message arrived within `timeout` s.
ImuGate: adds hysteresis. The first IMU message after start is accepted at once. After a loss the gate reopens only when IMU messages
have been fresh continuously for `resume_s` seconds (a flapping driver must not toggle the rover between driving and stopped).
"""


def imu_ok(last_t, now, timeout):
    """True when the last IMU message time `last_t` (None = never) is not older than `timeout` seconds at `now`."""
    return last_t is not None and (now - last_t) <= timeout


class ImuGate:
    def __init__(self, timeout_s=0.5, resume_s=1.0):
        self.timeout_s = float(timeout_s)
        self.resume_s = float(resume_s)
        self.ok = False
        self.was_ok = False           # True once the gate has been open: a later closed gate is a LOSS (not a start-up wait)
        self._good_since = None

    @property
    def lost(self):
        return self.was_ok and not self.ok

    def update(self, last_t, now):
        """Return True when the rover may drive."""
        if not imu_ok(last_t, now, self.timeout_s):
            self.ok = False
            self._good_since = None
            return False
        if self.ok:
            return True
        if not self.was_ok:
            self.ok = self.was_ok = True
            return True
        if self._good_since is None:
            self._good_since = now
        if now - self._good_since >= self.resume_s:
            self.ok = True
            self._good_since = None
        return self.ok
