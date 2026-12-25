"""Arm frames between the Pi and the Mega (pure, no ROS). Layouts: docs/mega_protocol.md 2.2, 2.4, 2.6; firmware structs in
firmware/mega_controller/src/main.cpp and include/arm_ramp.h.

0x02 ArmFeedback (Mega -> Pi): 21 B (old firmware: <4fBf) or 34 B (v2: + <HHHBBBI). Both are accepted during the transition.
0x11 ArmCommand  (Pi -> Mega): 17 B <4fB, unchanged. Each new pose is a waypoint on the Mega; a repeat of the last pose is ignored.
0x13 ArmConfig   (Pi -> Mega): 13 B <4HHBBB: ramp rate per joint (mrad/s), gripper rate (us/s), back-off (us), stall current
                               (0.05 A units), dwell (10 ms units).
"""
import math
import struct

MSG_ARM_FEEDBACK = 0x02
MSG_ARM_CMD = 0x11
MSG_ARM_CONFIG = 0x13
ARM_FB_LEN_V1 = 21
ARM_FB_LEN_V2 = 34
ARM_FB_LENGTHS = (ARM_FB_LEN_V1, ARM_FB_LEN_V2)
ARM_CMD_LEN = 17
ARM_CONFIG_LEN = 13

F_MOVING, F_FROZEN_LINK, F_FROZEN_ESTOP, F_GRIP_CONTACT, F_GRIP_HELD, F_CURRENT_VALID, F_QUEUE_OVERFLOW, F_CONFIG_RX = (
    0x01, 0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80)


def encode_arm_cmd(joints, close):
    return struct.pack('<4fB', *[float(v) for v in joints[:4]], 1 if close else 0)


def encode_arm_config(rates_rad_s, grip_rate_us_s, backoff_us, stall_a, dwell_ms):
    """0x13 payload. Raises ValueError for values the Mega would refuse (it ignores the whole frame)."""
    r = [int(round(float(v) * 1000.0)) for v in rates_rad_s]
    if len(r) != 4 or any(not (50 <= v <= 6000) for v in r):
        raise ValueError(f'ramp rates must be 4 values in 0.05..6.0 rad/s, got {rates_rad_s}')
    g = int(grip_rate_us_s)
    if not (100 <= g <= 10000):
        raise ValueError('gripper rate must be 100..10000 us/s')
    return struct.pack('<4HHBBB', *r, g, min(255, max(0, int(backoff_us))), min(255, max(0, int(round(float(stall_a) * 20)))),
                       min(255, max(0, int(round(float(dwell_ms) / 10.0)))))


def decode_arm_feedback(payload, open_us=1000, close_us=2200):
    """dict of the ArmFeedback fields from a 21- or 34-byte payload, or None for another length."""
    n = len(payload)
    if n not in ARM_FB_LENGTHS:
        return None
    joints = list(struct.unpack('<4f', payload[0:16]))
    state, amps = struct.unpack('<Bf', payload[16:21])
    out = dict(joint_positions=joints, gripper_state=bool(state), grip_current=float(amps), estimate_valid=False, gripper_position=0.0,
               moving=False, frozen=False, grip_contact=False, grip_held=False, current_valid=not math.isnan(amps), queue_pending=0,
               waypoints_reached=0, mega_ms=0, gripper_us=None, grip_adc_raw=None, grip_adc_zero=None)
    if n == ARM_FB_LEN_V2:
        gus, raw, zero, flags, pend, seq, ms = struct.unpack('<HHHBBBI', payload[21:34])
        span = float(close_us - open_us)
        out.update(estimate_valid=True, gripper_us=gus, grip_adc_raw=raw, grip_adc_zero=zero,
                   gripper_position=min(1.0, max(0.0, (gus - open_us) / span)) if span else 0.0,
                   moving=bool(flags & F_MOVING), frozen=bool(flags & (F_FROZEN_LINK | F_FROZEN_ESTOP)),
                   grip_contact=bool(flags & F_GRIP_CONTACT), grip_held=bool(flags & F_GRIP_HELD),
                   current_valid=bool(flags & F_CURRENT_VALID), queue_pending=pend, waypoints_reached=seq, mega_ms=ms, flags=flags)
    return out
