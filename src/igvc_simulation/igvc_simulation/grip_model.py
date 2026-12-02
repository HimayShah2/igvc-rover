"""Simulated gripper current from the REAL Gazebo finger joint (pure, no ROS).

The old bridge reported 0.85 A whenever the gripper was commanded closed, so a grip on air counted as secured. Measured in S4b
(2026-12-02, /joint_states gripper_finger_1_joint): closing on the 7 cm payload stops the finger at +0.12..+0.14 rad; closing on air
runs it to -0.37..-0.41 rad (command -0.45). A grip holds something when the fingers are commanded closed, have stopped moving and are
NOT fully closed. While they still move (closing transit) the current stays low, the state machine reads it only after its close dwell."""

FINGER_FREE_CLOSED_RAD = -0.30      # at or below this, the closed fingers meet nothing
STALL_RAD = 0.01                    # finger movement over STALL_S that counts as stopped
STALL_S = 0.4
CURRENT_HOLD_A = 0.85
CURRENT_FREE_A = 0.10


class GripSensor:
    def __init__(self):
        self._hist = []              # (t, finger position)

    def update(self, t, closed, finger_pos):
        """Current in A for the commanded state and the measured finger position (None = no joint state yet: behave as before)."""
        if not closed:
            self._hist.clear()
            return CURRENT_FREE_A
        if finger_pos is None:
            return CURRENT_HOLD_A
        self._hist.append((float(t), float(finger_pos)))
        self._hist = [h for h in self._hist if t - h[0] <= 2.0 * STALL_S]
        if finger_pos <= FINGER_FREE_CLOSED_RAD:
            return CURRENT_FREE_A
        old = [h for h in self._hist if t - h[0] >= STALL_S]
        if not old:
            return CURRENT_FREE_A
        ref = old[-1][1]
        moved = max(abs(h[1] - ref) for h in self._hist if h[0] >= old[-1][0])
        return CURRENT_HOLD_A if moved < STALL_RAD else CURRENT_FREE_A
