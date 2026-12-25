"""The Arduino Mega firmware's frame layer (firmware/mega_controller/include/protocol.h) against the Python serial bridge.

protocol.h has no Arduino dependency, so the REAL firmware code is compiled with g++ and driven from here:
  * frames the firmware would SEND (0x01, 0x02, 0x20, 0x03) are byte-identical to what the bridge's own framing produces and are
    accepted by the bridge's frame parser;
  * frames the bridge SENDS (0x10, 0x11) are accepted by the firmware parser;
  * the firmware parser survives garbage, a bad checksum, a stray start byte, an impossible length and a truncated frame without losing
    the next good frame.
What this does NOT prove: timing, PWM, watchdog, E-stop, servos, I2C or anything that needs the board (see docs/mega_protocol.md 4.4).
Skipped when g++ or the ROS environment is missing.
"""
import os
import random
import shutil
import struct
import subprocess

import pytest

pytest.importorskip('rclpy')
pytest.importorskip('igvc_msgs.msg')
pytest.importorskip('serial')
from igvc_control.serial_bridge_node import SerialBridgeNode, START_BYTE, compute_checksum  # noqa: E402

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
SRC = os.path.join(ROOT, 'firmware', 'mega_controller', 'test', 'host_protocol.cpp')

pytestmark = pytest.mark.skipif(shutil.which('g++') is None, reason='needs g++')


@pytest.fixture(scope='module')
def host(tmp_path_factory):
    exe = str(tmp_path_factory.mktemp('mega') / 'host_protocol')
    subprocess.run(['g++', '-std=c++11', '-Wall', '-Werror', '-O1', SRC, '-o', exe], check=True)
    return exe


def py_frame(msg_id, payload):
    return bytes([START_BYTE, msg_id, len(payload)]) + payload + bytes([compute_checksum(msg_id, len(payload), payload)])


def fw_build(host, msg_id, payload):
    out = subprocess.run([host, 'build', str(msg_id), payload.hex()], capture_output=True, text=True, check=True).stdout.strip()
    return bytes.fromhex(out)


def fw_parse(host, stream):
    out = subprocess.run([host, 'parse'], input=stream, capture_output=True, check=True).stdout.decode().splitlines()
    frames = []
    for line in out:
        parts = line.split(' ')
        frames.append((int(parts[0]), bytes.fromhex(parts[2] if len(parts) > 2 else '')))
    return frames


def bridge_parse(stream):
    return [(mid, payload) for mid, _len, payload in SerialBridgeNode._drain_frames(None, bytearray(stream))]


OUTBOUND = [                                    # what the Mega sends: (id, payload length); 0x02 v1 (21) and v2 (34, 2026-12-23)
    (0x01, 29), (0x02, 21), (0x02, 34), (0x20, 40), (0x03, 4), (0x04, 12), (0x05, 10),
]
INBOUND = {0x10: 8, 0x11: 17, 0x12: 1, 0x13: 13}   # what the bridge sends to the Mega (0x13 ArmConfig added 2026-12-23)


def payload_of(n, seed):
    rng = random.Random(seed)
    return bytes(rng.randrange(256) for _ in range(n))


@pytest.mark.parametrize('msg_id,n', OUTBOUND)
def test_firmware_frames_are_identical_to_python_and_accepted_by_the_bridge(host, msg_id, n):
    payload = payload_of(n, msg_id)
    frame = fw_build(host, msg_id, payload)
    assert frame == py_frame(msg_id, payload)
    assert bridge_parse(frame) == [(msg_id, payload)]


@pytest.mark.parametrize('msg_id,n', sorted(INBOUND.items()))
def test_bridge_frames_are_accepted_by_the_firmware(host, msg_id, n):
    payload = payload_of(n, 100 + msg_id)
    assert fw_parse(host, py_frame(msg_id, payload)) == [(msg_id, payload)]


def test_firmware_parser_resynchronises_after_noise(host):
    good1 = py_frame(0x10, struct.pack('<ff', 0.3, -0.2))
    good2 = py_frame(0x11, struct.pack('<ffffB', 0.1, 0.2, 0.3, 0.4, 1))
    bad = bytearray(py_frame(0x10, struct.pack('<ff', 9.0, 9.0)))
    bad[-1] ^= 0xFF                                            # bad checksum
    stream = (b'\x00\x13\xff'                                  # garbage
              + good1
              + bytes(bad)
              + b'\xaa' + good2                                # stray start byte right before a good frame
              + bytes([START_BYTE, 0x10, 0xFF])                # impossible length
              + good1[:6]                                      # truncated frame ...
              + good1                                          # ... directly followed by a good one
              + good2)
    got = fw_parse(host, stream)
    expected = [(0x10, good1[3:-1]), (0x11, good2[3:-1]), (0x10, good1[3:-1]), (0x11, good2[3:-1])]
    assert got == expected


def test_firmware_parser_matches_the_bridge_parser_on_random_noise(host):
    rng = random.Random(7)
    for trial in range(40):
        frames, stream = [], bytearray()
        for _ in range(rng.randrange(3, 9)):
            stream += bytes(b for b in (rng.randrange(256) for _ in range(rng.randrange(0, 12))) if b != START_BYTE)
            mid = rng.choice(list(INBOUND))
            payload = payload_of(INBOUND[mid], rng.randrange(10 ** 6))
            frames.append((mid, payload))
            stream += py_frame(mid, payload)
        assert fw_parse(host, bytes(stream)) == frames, f'trial {trial}'
