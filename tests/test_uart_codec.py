"""Pure-Python unit tests for the 0xAA Arduino Mega binary UART protocol.

Vectors and payload layouts follow docs/mega_protocol.md verbatim and execute
completely outside the ROS 2 runtime (no rclpy or ROS message dependencies).
"""

import struct
from dataclasses import dataclass
from typing import List, Tuple

import pytest

START_BYTE = 0xAA
MAX_PAYLOAD_LEN = 64

MSG_ENCODER_STATE = 0x01
MSG_ARM_FEEDBACK = 0x02
MSG_CMD_VEL = 0x10
MSG_ARM_CMD = 0x11
MSG_IMU_DATA = 0x20

PAYLOAD_SPECS = {
    MSG_ENCODER_STATE: ("<6iIB", 29),   # int32 tick_delta[6], uint32 seq, uint8 estop
    MSG_ARM_FEEDBACK: ("<4fBf", 21),    # float32 joint_angles[4] rad, uint8 gripper, float32 current
    MSG_CMD_VEL: ("<2f", 8),            # float32 linear_m_s, float32 angular_rad_s
    MSG_ARM_CMD: ("<4fB", 17),          # float32 target_joints[4] rad, uint8 target_gripper
    MSG_IMU_DATA: ("<10f", 40),         # float32 quat[4], gyro[3], accel[3]
}


class ProtocolError(ValueError):
    """Raised on malformed, corrupted, or oversized UART frames."""


def compute_xor_checksum(msg_id: int, length: int, payload: bytes) -> int:
    """Compute CHECKSUM = MSG_ID ^ LEN ^ XOR(PAYLOAD[0..LEN-1])."""
    cs = (msg_id & 0xFF) ^ (length & 0xFF)
    for b in payload:
        cs ^= b
    return cs & 0xFF


def pack_payload(msg_id: int, values: Tuple[int, ...]) -> bytes:
    """Pack little-endian payload fields for one of the five documented message IDs."""
    if msg_id not in PAYLOAD_SPECS:
        raise ProtocolError(f"Unsupported msg_id: 0x{msg_id:02X}")
    fmt, expected_len = PAYLOAD_SPECS[msg_id]
    payload = struct.pack(fmt, *values)
    assert len(payload) == expected_len
    return payload


def unpack_payload(msg_id: int, payload: bytes) -> Tuple[int, ...]:
    """Unpack little-endian payload fields after verifying exact documented length."""
    if msg_id not in PAYLOAD_SPECS:
        raise ProtocolError(f"Unsupported msg_id: 0x{msg_id:02X}")
    fmt, expected_len = PAYLOAD_SPECS[msg_id]
    if len(payload) != expected_len:
        raise ProtocolError(
            f"Length mismatch for msg_id=0x{msg_id:02X}: got {len(payload)}, expected {expected_len}"
        )
    return struct.unpack(fmt, payload)


def pack_frame(msg_id: int, payload: bytes) -> bytes:
    """Wrap payload into [0xAA] [MSG_ID] [LEN] [PAYLOAD...] [CHECKSUM]."""
    if len(payload) > MAX_PAYLOAD_LEN:
        raise ProtocolError(f"Oversized payload: {len(payload)} > {MAX_PAYLOAD_LEN}")
    length = len(payload)
    cs = compute_xor_checksum(msg_id, length, payload)
    return bytes([START_BYTE, msg_id & 0xFF, length]) + payload + bytes([cs])


@dataclass
class ParsedFrame:
    msg_id: int
    length: int
    payload: bytes
    checksum: int


def parse_stream(buffer: bytearray) -> Tuple[List[ParsedFrame], int]:
    """Parse complete valid frames from a mutable byte stream, discarding noise/corruptions.

    Returns (valid_frames, rejected_count). Incomplete trailing frames remain in `buffer`.
    """
    frames: List[ParsedFrame] = []
    rejected = 0

    while len(buffer) >= 4:
        if buffer[0] != START_BYTE:
            del buffer[0]
            continue

        msg_id = buffer[1]
        length = buffer[2]

        if length > MAX_PAYLOAD_LEN:
            # Oversized header: drop invalid start sentinel so parser can resync downstream.
            del buffer[0]
            rejected += 1
            continue

        total_len = 3 + length + 1
        if len(buffer) < total_len:
            break  # Truncated frame waiting for remaining bytes

        payload = bytes(buffer[3 : 3 + length])
        rx_cs = buffer[3 + length]
        expected_cs = compute_xor_checksum(msg_id, length, payload)

        if rx_cs != expected_cs:
            # Checksum mismatch: slide by 1 byte to resync if 0xAA appears inside corrupt body
            del buffer[0]
            rejected += 1
            continue

        del buffer[:total_len]
        frames.append(ParsedFrame(msg_id=msg_id, length=length, payload=payload, checksum=rx_cs))

    return frames, rejected


# ── Exact documented vectors from docs/mega_protocol.md ─────────────────────

VECTOR_CASES = [
    pytest.param(
        MSG_ENCODER_STATE,
        29,
        (-120, -118, -121, 310, 308, 312, 42, 0),
        id="0x01_encoder_state_29B",
    ),
    pytest.param(
        MSG_ARM_FEEDBACK,
        21,
        (0.0, 1.25, -1.25, 0.25, 1, 1.5),
        id="0x02_arm_feedback_21B",
    ),
    pytest.param(
        MSG_CMD_VEL,
        8,
        (0.5, -0.25),
        id="0x10_cmd_vel_8B",
    ),
    pytest.param(
        MSG_ARM_CMD,
        17,
        (0.5, -0.75, 0.25, 0.0, 1),
        id="0x11_arm_cmd_17B",
    ),
    pytest.param(
        MSG_IMU_DATA,
        40,
        (1.0, 0.0, 0.0, 0.0, -0.01, 0.02, 0.125, 0.0, 0.0, 9.81),
        id="0x20_imu_data_40B",
    ),
]


@pytest.mark.parametrize("msg_id,expected_len,values", VECTOR_CASES)
def test_pack_and_parse_all_five_message_ids(msg_id: int, expected_len: int, values: Tuple):
    payload = pack_payload(msg_id, values)
    assert len(payload) == expected_len

    frame = pack_frame(msg_id, payload)
    assert frame[0] == START_BYTE
    assert frame[1] == msg_id
    assert frame[2] == expected_len
    assert len(frame) == 4 + expected_len

    buf = bytearray(frame)
    parsed, rejected = parse_stream(buf)
    assert rejected == 0
    assert len(buf) == 0
    assert len(parsed) == 1
    assert parsed[0].msg_id == msg_id
    assert parsed[0].length == expected_len
    unpacked = unpack_payload(parsed[0].msg_id, parsed[0].payload)
    for got, exp in zip(unpacked, values):
        if isinstance(exp, float):
            assert got == pytest.approx(exp, abs=1e-6)
        else:
            assert got == exp


def test_cmd_vel_doc_vector_exact_bytes():
    """Verify IEEE-754 little-endian byte layout for CmdVel(0.5 m/s, -0.25 rad/s)."""
    payload = pack_payload(MSG_CMD_VEL, (0.5, -0.25))
    assert payload == b"\x00\x00\x00\x3f\x00\x00\x80\xbe"
    expected_cs = 0x10 ^ 8 ^ 0x3F ^ 0x80 ^ 0xBE
    frame = pack_frame(MSG_CMD_VEL, payload)
    assert frame == bytes([0xAA, 0x10, 8]) + b"\x00\x00\x00\x3f\x00\x00\x80\xbe" + bytes([expected_cs])


def test_xor_checksum_single_bit_and_header_sensitivity():
    payload = pack_payload(MSG_ENCODER_STATE, (10, 20, 30, 40, 50, 60, 7, 1))
    valid_cs = compute_xor_checksum(MSG_ENCODER_STATE, len(payload), payload)

    # Checksum covers MSG_ID, LEN, and every payload byte
    assert compute_xor_checksum(MSG_ENCODER_STATE ^ 0x01, len(payload), payload) != valid_cs
    assert compute_xor_checksum(MSG_ENCODER_STATE, len(payload) + 1, payload) != valid_cs
    for idx in range(len(payload)):
        flipped = bytearray(payload)
        flipped[idx] ^= 0x01
        assert compute_xor_checksum(MSG_ENCODER_STATE, len(payload), bytes(flipped)) != valid_cs


def test_corrupted_frame_is_rejected_and_parser_resyncs():
    good_a = pack_frame(MSG_CMD_VEL, pack_payload(MSG_CMD_VEL, (0.5, 0.25)))
    bad = bytearray(pack_frame(MSG_ARM_CMD, pack_payload(MSG_ARM_CMD, (0.1, -0.2, 0.3, -0.4, 1))))
    bad[5] ^= 0xFF  # Corrupt payload byte without updating checksum
    good_b = pack_frame(MSG_IMU_DATA, pack_payload(MSG_IMU_DATA, (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 9.81)))

    stream = bytearray(b"\x00\x55" + good_a + bytes(bad) + good_b)
    parsed, rejected = parse_stream(stream)

    assert rejected >= 1
    assert [f.msg_id for f in parsed] == [MSG_CMD_VEL, MSG_IMU_DATA]
    assert unpack_payload(MSG_CMD_VEL, parsed[0].payload) == pytest.approx((0.5, 0.25), abs=1e-6)
    assert unpack_payload(MSG_IMU_DATA, parsed[1].payload) == pytest.approx(
        (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 9.81), abs=1e-6
    )


def test_truncated_frame_waits_for_completion():
    full_frame = pack_frame(MSG_ENCODER_STATE, pack_payload(MSG_ENCODER_STATE, (1, 2, 3, 4, 5, 6, 99, 0)))

    # Short header (< 4 bytes) and incomplete payload
    for split in (2, 10, len(full_frame) - 1):
        buf = bytearray(full_frame[:split])
        parsed, rejected = parse_stream(buf)
        assert parsed == []
        assert rejected == 0
        assert len(buf) == split  # Incomplete bytes preserved for next serial read

        # Feeding remaining bytes completes decode cleanly
        buf.extend(full_frame[split:])
        parsed, rejected = parse_stream(buf)
        assert rejected == 0
        assert len(parsed) == 1
        assert unpack_payload(MSG_ENCODER_STATE, parsed[0].payload) == (1, 2, 3, 4, 5, 6, 99, 0)


def test_oversized_frame_rejected_by_packer_and_stream_parser():
    oversized_payload = b"\x01" * (MAX_PAYLOAD_LEN + 1)
    with pytest.raises(ProtocolError, match="Oversized payload"):
        pack_frame(MSG_CMD_VEL, oversized_payload)

    # Stream containing an oversized header (LEN=200 > MAX_PAYLOAD_LEN=64) followed by valid frame
    fake_len = 200
    fake_cs = MSG_CMD_VEL ^ fake_len
    oversized_raw = bytes([START_BYTE, MSG_CMD_VEL, fake_len]) + b"\x00" * 10 + bytes([fake_cs])
    valid_after = pack_frame(MSG_CMD_VEL, pack_payload(MSG_CMD_VEL, (-0.4, 0.25)))

    buf = bytearray(oversized_raw + valid_after)
    parsed, rejected = parse_stream(buf)
    assert rejected >= 1
    assert len(parsed) == 1
    assert unpack_payload(MSG_CMD_VEL, parsed[0].payload) == pytest.approx((-0.4, 0.25), abs=1e-6)


def test_wrong_payload_length_for_msg_id_rejected():
    # Valid XOR at frame level for 6 bytes, but 0x10 expects 8 bytes
    bad_len_frame = pack_frame(MSG_CMD_VEL, b"\x00\x01\x02\x03\x04\x05")
    parsed, rejected = parse_stream(bytearray(bad_len_frame))
    assert rejected == 0
    assert len(parsed) == 1
    with pytest.raises(ProtocolError, match="Length mismatch"):
        unpack_payload(parsed[0].msg_id, parsed[0].payload)
