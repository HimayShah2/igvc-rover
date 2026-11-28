"""Pure end-state checks for the grasp suites (S4b, S12): is the payload on the ASSUMED holding area, is the arm at the reset (stow) pose.
Ground truth comes from Gazebo (model poses), the arm pose from /arm_feedback. No ROS, no Gazebo here."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'igvc_planning'))
from igvc_planning.grasp_plan import HOLDING_AREA, STOW, ARM_BASE_X, ARM_BASE_Z   # noqa: E402

DECK_TOP_Z = ARM_BASE_Z          # base_link sits at ground level in the model: the deck top is 0.35 m above the rover pose
XY_TOL_M = 0.05                  # payload centre within this of the holding area centre (ASSUMED area, see grasp_plan.py)
Z_TOL_M = 0.04
ARM_TOL_RAD = 0.10


def payload_in_arm_frame(payload_xyz, rover_xyyaw, rover_z=0.0):
    """Payload world position -> arm_base_link (x forward, y left, z up, z = 0 is the deck top). Level ground assumed."""
    x, y, yaw = rover_xyyaw
    dx, dy = payload_xyz[0] - x, payload_xyz[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy - ARM_BASE_X, -s * dx + c * dy, payload_xyz[2] - rover_z - DECK_TOP_Z


def on_holding_area(payload_xyz, rover_xyyaw, rover_z=0.0):
    """True when the payload centre is on the holding area: xy within XY_TOL_M of its centre, z = half the payload height above the deck."""
    if payload_xyz is None or rover_xyyaw is None:
        return False
    x, y, z = payload_in_arm_frame(payload_xyz, rover_xyyaw, rover_z)
    return (math.hypot(x - HOLDING_AREA['x'], y - HOLDING_AREA['y']) <= XY_TOL_M
            and abs(z - 0.5 * HOLDING_AREA['height_m']) <= Z_TOL_M)


def arm_at_reset(joint_positions, tol=ARM_TOL_RAD):
    return joint_positions is not None and len(joint_positions) >= 4 and all(abs(a - b) <= tol for a, b in zip(joint_positions, STOW))


def log_outcome(txt):
    """Which way the state machine ended the grasp, from its log: 'secured', 'failed' (real failure, mission went on) or None."""
    if 'Payload secured!' in txt:
        return 'secured'
    if 'Payload NOT secured' in txt:
        return 'failed'
    return None
