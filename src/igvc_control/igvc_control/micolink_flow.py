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


# ---------------- compensation (PX4 / ArduPilot style), shared by the real path and the sim sensor ----------------
import math
from collections import deque

MTF02P_MIN_RANGE_M = 0.08           # user fact: the MTF-02P works from 8 cm; the planned mount is 0.12 m


def roll_pitch_from_quat(w: float, x: float, y: float, z: float) -> Tuple[float, float]:
    """REP 103 roll (about x) and pitch (about y, + = nose down) from a unit quaternion."""
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch


@dataclass
class FlowGeometry:
    """Mount and filter settings. pos_x / pos_y: flow sensor position in base_link (m, x forward, y left). The planned mount is NOT
    known yet, so the default is 0.0 (the rotation centre: no yaw-rate term). min_range_m: below this slant range the sensor cannot track."""
    pos_x: float = 0.0
    pos_y: float = 0.0
    min_range_m: float = MTF02P_MIN_RANGE_M
    height_median_n: int = 5            # median of the last n valid heights (a ToF spike must not become a speed spike)
    height_hold_s: float = 0.3          # a missing / invalid range reuses the last good height for at most this long
    compensate_tilt: bool = True        # height = range * cos(roll) * cos(pitch)
    compensate_gyro: bool = True        # subtract the pitch / roll rate from the flow angular rate before multiplying by the height
    compensate_offset: bool = True      # subtract the yaw-rate lever-arm term for a sensor away from the rotation centre


def tilt_height(range_m: float, roll: float, pitch: float) -> float:
    """Height of the sensor above the ground plane from a slant (along the sensor axis) range: range * cos(roll) * cos(pitch)."""
    return range_m * math.cos(roll) * math.cos(pitch)


def compensate_flow(ang_x: float, ang_y: float, height: float, gyro_x: float, gyro_y: float, gyro_z: float,
                    pos_x: float = 0.0, pos_y: float = 0.0) -> Tuple[float, float]:
    """Body-frame ground velocity at base_link (vx forward, vy left, m/s) from the flow angular rate (rad/s, rover axes) and the height.

    A pitch rate gyro_y (+ = nose down) makes the ground appear to slide under a down-looking sensor: ang_x = vx / h - gyro_y, so
    vx = (ang_x + gyro_y) * h. Roll rate: ang_y = vy / h + gyro_x, so vy = (ang_y - gyro_x) * h. The sensor at (pos_x, pos_y) also
    sees the yaw-rate lever arm: v_sensor = v_body + gyro_z * (-pos_y, pos_x), subtracted last. The ROTATION SIGNS follow the
    rover frame (REP 103) from the geometry; the sensor's own axis signs are bench items (FlowConfig sign_x / sign_y)."""
    vxs = (ang_x + gyro_y) * height
    vys = (ang_y - gyro_x) * height
    return vxs + gyro_z * pos_y, vys - gyro_z * pos_x


class FlowPipeline:
    """Raw MTF-02P sample -> (vx, vy, quality) at base_link with height filter, tilt, gyro and mount-offset compensation.
    Feed the IMU with set_imu() (gyro rad/s, roll, pitch rad), then convert() every flow sample."""

    def __init__(self, cfg: Optional['FlowConfig'] = None, geo: Optional[FlowGeometry] = None):
        self.cfg, self.geo = cfg or FlowConfig(), geo or FlowGeometry()
        self.gx = self.gy = self.gz = self.roll = self.pitch = 0.0
        self._heights = deque(maxlen=max(1, int(self.geo.height_median_n)))
        self._last_h, self._last_h_t = None, -1e9
        self.n_in, self.n_lost = 0, 0

    def set_imu(self, gx, gy, gz, roll, pitch):
        self.gx, self.gy, self.gz, self.roll, self.pitch = float(gx), float(gy), float(gz), float(roll), float(pitch)

    def height(self, range_m: float, t: float) -> Optional[float]:
        """Filtered height, or None when there is none (range invalid and nothing recent to hold)."""
        g = self.geo
        if range_m is not None and range_m >= max(g.min_range_m, 1e-3):
            h = tilt_height(range_m, self.roll, self.pitch) if g.compensate_tilt else range_m
            h -= self.cfg.height_offset_m
            if h > 0.0:
                self._heights.append(h)
                self._last_h, self._last_h_t = sorted(self._heights)[len(self._heights) // 2], t
                return self._last_h
        if self._last_h is not None and t - self._last_h_t <= g.height_hold_s:
            return self._last_h
        return None

    def convert(self, flow_vel_x: float, flow_vel_y: float, range_m: float, quality: float, t: float) -> Tuple[float, float, float]:
        """flow_vel_* in cm/s at 1 m (sensor frame, as the sensor reports), range in m, quality 0..1."""
        self.n_in += 1
        h = self.height(range_m, t)
        if h is None or quality <= 0.0:
            self.n_lost += 1
            return 0.0, 0.0, 0.0
        c, g = self.cfg, self.geo
        fx, fy = (flow_vel_y, flow_vel_x) if c.swap_axes else (flow_vel_x, flow_vel_y)
        ang_x, ang_y = c.sign_x * fx * 0.01, c.sign_y * fy * 0.01            # rad/s
        vx, vy = compensate_flow(ang_x, ang_y, h, self.gx if g.compensate_gyro else 0.0, self.gy if g.compensate_gyro else 0.0,
                                 self.gz if g.compensate_offset else 0.0, g.pos_x, g.pos_y)
        return vx, vy, quality
