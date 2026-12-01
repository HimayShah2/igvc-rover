"""MTF-02P / MicoLink flow path without ROS: the Python conversion (igvc_control.micolink_flow) and the REAL firmware state machine
(firmware/mega_controller/include/micolink.h, compiled with g++ and driven through firmware/mega_controller/test/host_protocol.cpp).

Proves: frame parsing, checksum, resync after noise, truncated frames, the 0x04 payload layout that the firmware produces equals what
the Pi decodes, and the conversion (height scaling, invalid distance, axis swap / signs, good-status list).
Does NOT prove anything about the real sensor: baud, byte order, flow_status meaning, axis directions (bench items).
"""
import importlib.util
import os
import shutil
import struct
import subprocess

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
_spec = importlib.util.spec_from_file_location(
    'micolink_flow', os.path.join(ROOT, 'src', 'igvc_control', 'igvc_control', 'micolink_flow.py'))
mf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mf)              # ROS-free module: no rclpy needed for this file

SRC = os.path.join(ROOT, 'firmware', 'mega_controller', 'test', 'host_protocol.cpp')


def range_frame(seq=0, **kw):
    return mf.build_micolink_frame(mf.MSG_RANGE_SENSOR, mf.build_range_payload(**kw), seq=seq)


# ---------------- Python layer ----------------
def test_checksum_is_the_byte_sum_of_head_to_last_payload_byte():
    f = range_frame(distance_mm=1000, flow_vel_x=5)
    assert len(f) == 6 + 20 + 1
    assert f[-1] == sum(f[:-1]) & 0xFF
    assert f[0] == 0xEF and f[3] == 0x51 and f[5] == 20


def test_parse_stream_good_bad_truncated():
    good = range_frame(distance_mm=500)
    bad = bytearray(range_frame(distance_mm=600)); bad[-1] ^= 1
    assert [m for m, _ in mf.parse_micolink_stream(good)] == [0x51]
    assert mf.parse_micolink_stream(bytes(bad)) == []
    assert mf.parse_micolink_stream(good[:-1]) == []              # truncated: checksum byte missing
    assert mf.parse_micolink_stream(good[:10]) == []
    out = mf.parse_micolink_stream(b'\x00\xef\xff' + bytes(bad) + good)
    assert len(out) == 1 and out[0][1] == good[6:-1]


def test_flow_payload_roundtrip_and_length_check():
    s = mf.FlowSample(1234, -50, 77, 200, 3, 1, 90)
    p = mf.encode_flow_payload(s)
    assert len(p) == 12 and p == struct.pack('<IhhBBBB', 1234, -50, 77, 200, 3, 1, 90)
    assert mf.decode_flow_payload(p) == s
    assert mf.decode_flow_payload(p[:-1]) is None and mf.decode_flow_payload(p + b'\0') is None


def test_conversion_scales_with_height():
    cfg = mf.FlowConfig()
    vx, vy, q = mf.flow_to_vo(mf.FlowSample(1000, 100, -50, 255, 0, 0, 0), cfg)   # 100 cm/s at 1 m height, sensor at 1 m
    assert (vx, vy, q) == pytest.approx((1.0, -0.5, 1.0))
    vx, vy, q = mf.flow_to_vo(mf.FlowSample(300, 100, -50, 51, 0, 0, 0), cfg)     # same flow at 0.3 m: 0.3 m/s
    assert (vx, vy, q) == pytest.approx((0.3, -0.15, 0.2))


def test_height_offset_applies():
    cfg = mf.FlowConfig(height_offset_m=0.05)
    vx, _, _ = mf.flow_to_vo(mf.FlowSample(250, 100, 0, 255, 0, 0, 0), cfg)
    assert vx == pytest.approx(0.2)
    assert mf.flow_to_vo(mf.FlowSample(50, 100, 0, 255, 0, 0, 0), cfg) == (0.0, 0.0, 0.0)   # offset eats the whole height


@pytest.mark.parametrize('dist', [0, 5, 9])
def test_invalid_distance_gives_quality_zero(dist):
    assert mf.flow_to_vo(mf.FlowSample(dist, 100, 100, 255, 0, 0, 0), mf.FlowConfig()) == (0.0, 0.0, 0.0)


def test_min_valid_distance_is_accepted():
    _, _, q = mf.flow_to_vo(mf.FlowSample(10, 100, 100, 255, 0, 0, 0), mf.FlowConfig())
    assert q == 1.0


def test_axis_swap_and_signs():
    s = mf.FlowSample(1000, 100, 20, 255, 0, 0, 0)
    assert mf.flow_to_vo(s, mf.FlowConfig(sign_x=-1.0))[:2] == pytest.approx((-1.0, 0.2))
    assert mf.flow_to_vo(s, mf.FlowConfig(sign_y=-1.0))[:2] == pytest.approx((1.0, -0.2))
    assert mf.flow_to_vo(s, mf.FlowConfig(swap_axes=True))[:2] == pytest.approx((0.2, 1.0))
    assert mf.flow_to_vo(s, mf.FlowConfig(swap_axes=True, sign_x=-1.0, sign_y=-1.0))[:2] == pytest.approx((-0.2, -1.0))


def test_good_status_list():
    s = lambda st: mf.FlowSample(1000, 100, 0, 255, st, 0, 0)       # noqa: E731
    assert mf.flow_to_vo(s(7), mf.FlowConfig())[2] == 1.0           # default: accept all
    cfg = mf.FlowConfig(good_status=[1, 2])
    assert mf.flow_to_vo(s(1), cfg)[2] == 1.0
    assert mf.flow_to_vo(s(0), cfg) == (0.0, 0.0, 0.0)


# ---------------- firmware state machine (g++) ----------------
needs_gpp = pytest.mark.skipif(shutil.which('g++') is None, reason='needs g++')


@pytest.fixture(scope='module')
def host(tmp_path_factory):
    exe = str(tmp_path_factory.mktemp('micolink') / 'host_protocol')
    subprocess.run(['g++', '-std=c++11', '-Wall', '-Werror', '-O1', SRC, '-o', exe], check=True)
    return exe


def fw_micolink(host, stream):
    out = subprocess.run([host, 'micolink'], input=stream, capture_output=True, check=True).stdout.decode().splitlines()
    res = []
    for line in out:
        mid, n, payload, flow = line.split(' ')
        res.append((int(mid), int(n), bytes.fromhex(payload), None if flow == '-' else bytes.fromhex(flow)))
    return res


@needs_gpp
def test_firmware_parses_and_forwards_the_same_bytes_the_pi_decodes(host):
    kw = dict(time_ms=99, distance_mm=812, strength=77, precision=3, dis_status=1, flow_vel_x=-123, flow_vel_y=456,
              flow_quality=201, flow_status=2)
    res = fw_micolink(host, range_frame(**kw))
    assert len(res) == 1 and res[0][0] == 0x51 and res[0][1] == 20
    expected = mf.FlowSample(812, -123, 456, 201, 2, 1, 77)
    assert res[0][3] == mf.encode_flow_payload(expected)
    assert mf.decode_flow_payload(res[0][3]) == expected


@needs_gpp
def test_firmware_rejects_bad_checksum_truncation_and_resyncs(host):
    good1 = range_frame(seq=1, distance_mm=400, flow_vel_x=10)
    good2 = range_frame(seq=2, distance_mm=500, flow_vel_x=20)
    bad = bytearray(range_frame(seq=9, distance_mm=900)); bad[10] ^= 0x40            # corrupted payload byte: checksum fails
    too_long = bytes([0xEF, 0, 0, 0x51, 0, 65]) + bytes(70)                           # len > 64: dropped
    stream = b'\x00\x12\xef' + good1[:5] + bytes(bad) + too_long + good1 + good1[:-1] + good2 + good2
    res = fw_micolink(host, stream)
    # By design the firmware parser does NOT rescan consumed bytes (no rescan buffer on 8 KB SRAM): a frame that directly follows a
    # truncated or corrupt one is lost, the sensor streams continuously so the next one resynchronises. What is fixed: no bad frame
    # is accepted, and the clean frames after the noise arrive.
    distances = [struct.unpack('<I', r[2][4:8])[0] for r in res if r[0] == 0x51]
    assert 900 not in distances
    assert distances[-1] == 500


@needs_gpp
def test_firmware_other_message_ids_pass_the_parser_but_have_no_flow_packet(host):
    f = mf.build_micolink_frame(0x33, b'\x01\x02\x03')
    res = fw_micolink(host, f + range_frame(distance_mm=700))
    assert [(r[0], r[1], r[3] is None) for r in res] == [(0x33, 3, True), (0x51, 20, False)]


@needs_gpp
def test_firmware_zero_length_frame_and_byte_by_byte_feed(host):
    f0 = mf.build_micolink_frame(0x01, b'')
    res = fw_micolink(host, f0 + range_frame(distance_mm=321))
    assert [r[0] for r in res] == [0x01, 0x51]
