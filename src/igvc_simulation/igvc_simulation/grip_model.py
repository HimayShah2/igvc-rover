"""Simulated gripper current from the REAL Gazebo finger joint (pure, no ROS).

The old bridge reported 0.85 A whenever the gripper was commanded closed, so a grip on air counted as secured. Measured in S4b
(2026-12-02, /joint_states gripper_finger_1_joint): closing on the 7 cm payload stops the finger at +0.12..+0.14 rad; closing on air
runs it to -0.37..-0.41 rad (command -0.45). Like a position servo, a grip holds something once the fingers, commanded closed, have
moved in from open and then stopped short of fully closed. While they still close (not yet blocked) the current stays low. Once holding,
it stays high while the object still blocks the fingers, even if they wobble (arm swinging); it drops when the fingers reach fully closed
or the commanded angle (the object is gone) or the gripper is opened."""

FINGER_FREE_CLOSED_RAD = -0.30      # at or below this, the closed fingers meet nothing
STALL_RAD = 0.01                    # finger movement over STALL_S that counts as stopped
STALL_S = 0.4
CLOSING_MOVED_RAD = 0.05            # the fingers must have closed this far before a standstill counts (they lag the close command)
CMD_TRACK_RAD = 0.10                # fingers this close to the commanded angle are not blocked (air tracking error is up to 0.08)
CURRENT_HOLD_A = 0.85
CURRENT_FREE_A = 0.10


class GripSensor:
    def __init__(self):
        self._reset()

    def _reset(self):
        self._hist = []              # (t, finger position)
        self._peak = None            # most open position since the close command
        self._holding = False

    def update(self, t, closed, finger_pos, cmd_pos=None):
        """Current in A for the commanded state and the measured finger position (None = no joint state yet: behave as before).
        cmd_pos = commanded finger angle (None = unknown)."""
        if not closed:
            self._reset()
            return CURRENT_FREE_A
        if finger_pos is None:
            return CURRENT_HOLD_A
        self._hist.append((float(t), float(finger_pos)))
        self._hist = [h for h in self._hist if t - h[0] <= 2.0 * STALL_S]
        self._peak = finger_pos if self._peak is None else max(self._peak, finger_pos)
        reached = cmd_pos is not None and finger_pos - cmd_pos <= CMD_TRACK_RAD
        if finger_pos <= FINGER_FREE_CLOSED_RAD or reached:
            self._holding = False
            return CURRENT_FREE_A
        if self._holding:
            return CURRENT_HOLD_A
        old = [h for h in self._hist if t - h[0] >= STALL_S]
        if not old or self._peak - finger_pos < CLOSING_MOVED_RAD:
            return CURRENT_FREE_A
        ref = old[-1][1]
        moved = max(abs(h[1] - ref) for h in self._hist if h[0] >= old[-1][0])
        self._holding = moved < STALL_RAD
        return CURRENT_HOLD_A if self._holding else CURRENT_FREE_A
