"""End-state checks of the grasp suites (pure parts)."""
import importlib.util
import math
import os

_P = os.path.join(os.path.dirname(__file__), '..', 'tools', 'validation', 'robust', 'grasp_checks.py')
_spec = importlib.util.spec_from_file_location('grasp_checks', _P)
gc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gc)


def test_payload_on_the_holding_area():
    # rover at (10, 5), yaw 90 deg: holding area (arm frame 0.03, 0.18) = base frame (0.305, 0.18) -> world (10 - 0.18, 5 + 0.305)
    rover = (10.0, 5.0, math.pi / 2)
    world = (10.0 - 0.18, 5.0 + 0.305, 0.35 + 0.06)
    assert gc.on_holding_area(world, rover)
    assert not gc.on_holding_area((world[0] + 0.1, world[1], world[2]), rover)      # 10 cm off
    assert not gc.on_holding_area((world[0], world[1], 0.035), rover)               # on the ground
    assert not gc.on_holding_area((world[0], world[1], 0.35 + 0.30), rover)         # still held up high
    assert not gc.on_holding_area(None, rover)


def test_arm_at_reset():
    stow = list(gc.STOW)          # 3-DOF arm: the wrist slot is the fixed gripper mount angle (robot_geometry.yaml arm_wrist_fixed)
    assert gc.arm_at_reset(stow)
    assert not gc.arm_at_reset([0.0, 0.0, 0.0, 0.0])
    assert not gc.arm_at_reset(None)
    assert gc.arm_at_reset([0.05, stow[1] - 0.08, stow[2], stow[3] + 0.09])


def test_log_outcome():
    assert gc.log_outcome('a\nPayload secured! Resuming navigation.') == 'secured'
    assert gc.log_outcome('Payload NOT secured (x). Resuming navigation.') == 'failed'
    assert gc.log_outcome('nothing') is None
