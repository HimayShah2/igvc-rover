"""MTF-02P direct Pi UART parser (MicoLink 0xEF and INAV MSPv2 $X<), merged from the Pi code 2026-12-15."""
import os
import struct
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_control')]
from igvc_control.micolink_flow import (MSP_OPTIC_FLOW, MSP_RANGEFINDER, MtfSerialParser, build_micolink_frame, build_mspv2_frame,  # noqa: E402
                                        build_range_payload, crc8_dvb_s2)


def test_micolink_stream_with_garbage_and_split_chunks():
    f = build_micolink_frame(0x51, build_range_payload(10, 500, 100, 0, 1))
    p = MtfSerialParser()
    out = p.feed(b'\x00\x01\x02' + f[:7], 1.0)
    assert out == []                                    # incomplete frame waits
    out = p.feed(f[7:] + f, 1.1)
    assert len(out) == 2 and out[0].distance_mm == 500


def test_micolink_bad_checksum_is_dropped_and_stream_resyncs():
    f = bytearray(build_micolink_frame(0x51, build_range_payload(10, 500, 100, 0, 1)))
    bad = bytearray(f)
    bad[-1] ^= 0xFF
    out = MtfSerialParser().feed(bytes(bad) + bytes(f), 1.0)
    assert len(out) == 1


def test_mspv2_range_then_flow_gives_one_sample():
    p = MtfSerialParser(msp_rad_per_count=0.002)
    rng = build_mspv2_frame(MSP_RANGEFINDER, struct.pack('<Bi', 100, 400))
    flow = build_mspv2_frame(MSP_OPTIC_FLOW, struct.pack('<Bii', 200, 50, 0))
    assert p.feed(rng + flow, 1.0) == []                # the first MSP flow frame only starts the time base
    out = p.feed(rng + flow, 1.1)
    assert len(out) == 1 and out[0].distance_mm == 400 and out[0].flow_vel_x > 0 and out[0].flow_quality == 200


def test_crc8_dvb_s2_known_value():
    assert crc8_dvb_s2(b'') == 0 and crc8_dvb_s2(bytes([0x01])) == 0xD5
