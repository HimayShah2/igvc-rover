"""MTF-02P (MicoLink) optical flow + ToF: ROS-free decoding and conversion to a ground speed for /vo_speed.

Two layers:
  * MicoLink frame helpers (build / parse msg 0x51) - mirrors firmware/mega_controller/include/micolink.h; used by tests and tools.
  * The 0x04 frame the Mega forwards on the 0xAA link (12 bytes, little-endian) and its conversion to m/s in the rover frame.

Source for the sensor protocol: https://micoair.com/docs/decoding-micolink-messages-from-mtf-01/ (the MTF-02P uses the same one).
Ground speed (cm/s) = flow_vel * height (m), because flow_vel is in cm/s at 1 m height.

NOT VERIFIED on a bench (all of these stay parameters, see FlowConfig): the meaning of flow_status, the axis directions and signs of
the sensor against the rover frame (REP 103: x forward, y left), and the sensor height offset above the ground.
"""
import struct
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

MICOLINK_HEAD = 0xEF
MSG_RANGE_SENSOR = 0x51
RANGE_PAYLOAD_LEN = 20
MIN_VALID_DISTANCE_MM = 10          # the sensor reports 0 for "no range"; the page gives 10 mm as the minimum valid value

MSG_FLOW = 0x04                     # Mega -> Pi on the 0xAA protocol
FLOW_PAYLOAD_LEN = 12
_FLOW_FMT = '<IhhBBBB'              # distance_mm, flow_vel_x, flow_vel_y, flow_quality, flow_status, dis_status, strength
assert struct.calcsize(_FLOW_FMT) == FLOW_PAYLOAD_LEN


# ---------------- MicoLink frames (sensor -> Mega) ----------------
def micolink_checksum(frame_without_checksum: bytes) -> int:
    return sum(frame_without_checksum) & 0xFF


def build_micolink_frame(msg_id: int, payload: bytes, dev_id: int = 0, sys_id: int = 0, seq: int = 0) -> bytes:
    if len(payload) > 64:
        raise ValueError('MicoLink payload is at most 64 bytes')
    body = bytes([MICOLINK_HEAD, dev_id, sys_id, msg_id, seq & 0xFF, len(payload)]) + payload
    return body + bytes([micolink_checksum(body)])


def build_range_payload(time_ms: int = 0, distance_mm: int = 0, strength: int = 0, precision: int = 0, dis_status: int = 0,
                        flow_vel_x: int = 0, flow_vel_y: int = 0, flow_quality: int = 0, flow_status: int = 0) -> bytes:
    """20-byte msg 0x51 payload: u32 time, u32 distance, u8 strength, u8 precision, u8 dis_status, u8 rsv, i16 vx, i16 vy,
    u8 quality, u8 status, u16 rsv (little-endian, packed)."""
    return struct.pack('<IIBBBBhhBBH', time_ms, distance_mm, strength, precision, dis_status, 0,
                       flow_vel_x, flow_vel_y, flow_quality, flow_status, 0)


def parse_micolink_stream(data: bytes) -> List[Tuple[int, bytes]]:
    """All valid (msg_id, payload) frames in data. A bad checksum or impossible length drops to the next head byte (same
    behaviour as the firmware state machine, which does not rescan bytes it already consumed)."""
    out = []
    i, n = 0, len(data)
    while i < n:
        if data[i] != MICOLINK_HEAD:
            i += 1
            continue
        if i + 6 > n:
            break
        length = data[i + 5]
        if length > 64:
            i += 1
            continue
        end = i + 6 + length
        if end + 1 > n:
            break
        if micolink_checksum(data[i:end]) != data[end]:
            i += 1
            continue
        out.append((data[i + 3], bytes(data[i + 6:end])))
        i = end + 1
    return out


# ---------------- 0x04 frame (Mega -> Pi) ----------------
@dataclass(frozen=True)
class FlowSample:
    distance_mm: int
    flow_vel_x: int         # cm/s at 1 m height, sensor frame
    flow_vel_y: int
    flow_quality: int       # 0..255
    flow_status: int        # meaning UNKNOWN (TODO-bench)
    dis_status: int
    strength: int


def encode_flow_payload(s: FlowSample) -> bytes:
    return struct.pack(_FLOW_FMT, s.distance_mm, s.flow_vel_x, s.flow_vel_y, s.flow_quality, s.flow_status, s.dis_status, s.strength)


def decode_flow_payload(payload: bytes) -> Optional[FlowSample]:
    """None when the length is not exactly 12 (a truncated or oversized payload is never half-decoded)."""
    if len(payload) != FLOW_PAYLOAD_LEN:
        return None
    return FlowSample(*struct.unpack(_FLOW_FMT, payload))


@dataclass
class FlowConfig:
    """Everything the bench has to confirm. Defaults: no offset, sensor x = rover x, sensor y = rover y, all statuses good."""
    height_offset_m: float = 0.0            # TODO-bench: ToF sensor to wheel-contact plane is NOT the ranged distance if the sensor is tilted/offset
    swap_axes: bool = False                 # TODO-bench: True if sensor x points sideways
    sign_x: float = 1.0                     # TODO-bench: -1.0 if the sensor x axis points backwards (rover x forward)
    sign_y: float = 1.0                     # TODO-bench: -1.0 if the sensor y axis points right (rover y left, REP 103)
    good_status: List[int] = field(default_factory=list)  # TODO-bench: flow_status values that mean a valid flow; empty = accept all
    min_distance_mm: int = MIN_VALID_DISTANCE_MM


def flow_to_vo(s: FlowSample, cfg: FlowConfig) -> Tuple[float, float, float]:
    """(vx m/s forward, vy m/s left, quality 0..1) in the rover frame. quality 0 (and speeds 0) = ignore this sample:
    distance invalid (below min_distance_mm, which includes 0), height not positive after the offset, or flow_status not in good_status."""
    if s.distance_mm < max(cfg.min_distance_mm, 1):
        return 0.0, 0.0, 0.0
    if cfg.good_status and s.flow_status not in cfg.good_status:
        return 0.0, 0.0, 0.0
    height = s.distance_mm / 1000.0 - cfg.height_offset_m
    if height <= 0.0:
        return 0.0, 0.0, 0.0
    fx, fy = (s.flow_vel_y, s.flow_vel_x) if cfg.swap_axes else (s.flow_vel_x, s.flow_vel_y)
    vx = cfg.sign_x * fx * 0.01 * height          # cm/s at 1 m -> m/s at 1 m -> m/s at this height
    vy = cfg.sign_y * fy * 0.01 * height
    quality = min(max(s.flow_quality / 255.0, 0.0), 1.0)
    return vx, vy, quality
