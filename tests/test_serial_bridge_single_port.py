"""Single-link (Arduino Mega) mode of serial_bridge_node, driven through a pseudo-terminal that plays the Mega.

Every frame type goes through the REAL bridge node: Mega -> Pi (0x01 encoder/E-stop, 0x02 arm feedback, 0x20 IMU, 0x03 battery voltage)
and Pi -> Mega (0x10 cmd_vel, 0x11 arm command). Also checks resilience: garbage bytes, a bad checksum, an unknown id, a wrong length,
and a frame split across two writes must not publish anything wrong or lose the next good frame.
Needs a sourced ROS 2 Jazzy environment with the workspace built; skipped otherwise.
"""
import math
import os
import select
import struct
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('igvc_msgs.msg')
pytest.importorskip('serial')

from rclpy.executors import SingleThreadedExecutor            # noqa: E402
from rclpy.node import Node                                    # noqa: E402
from rclpy.qos import qos_profile_sensor_data                  # noqa: E402
from geometry_msgs.msg import Twist                            # noqa: E402
from sensor_msgs.msg import Imu, Range                                # noqa: E402
from std_msgs.msg import Bool, Float32                               # noqa: E402
from igvc_msgs.msg import ArmCommand, ArmFeedback, EncoderState  # noqa: E402
from igvc_control.serial_bridge_node import SerialBridgeNode, START_BYTE, compute_checksum  # noqa: E402


def frame(msg_id: int, payload: bytes) -> bytes:
    return bytes([START_BYTE, msg_id, len(payload)]) + payload + bytes([compute_checksum(msg_id, len(payload), payload)])


def read_frames(fd, window_s=0.6):
    """Collect every complete frame the bridge wrote to the Mega side of the pty."""
    buf = bytearray()
    t0 = time.time()
    while time.time() - t0 < window_s:
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            buf.extend(os.read(fd, 4096))
    frames = []
    while len(buf) >= 4:
        if buf[0] != START_BYTE:
            buf.pop(0)
            continue
        n = buf[2]
        if len(buf) < 4 + n:
            break
        mid, payload, cs = buf[1], bytes(buf[3:3 + n]), buf[3 + n]
        del buf[:4 + n]
        assert compute_checksum(mid, n, payload) == cs, 'the bridge sent a frame with a bad checksum'
        frames.append((mid, payload))
    return frames


@pytest.fixture()
def rig():
    old_domain = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '87'                         # private domain: never collides with a running stack
    master, slave = os.openpty()
    name = os.ttyname(slave)
    if rclpy.ok():                      # other test modules leave the global context initialised; they re-init on demand
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', f'port:={name}', '-p', 'arm_enabled:=true', '-p', 'mega_boot_wait_s:=0.0'])
    bridge = SerialBridgeNode()
    tester = Node('single_port_tester')
    got = dict(enc=[], arm=[], imu=[], bat=[], us={n: [] for n in ('fl', 'fr', 'rl', 'rr', 'rear')})
    for n in ('fl', 'fr', 'rl', 'rr', 'rear'):
        tester.create_subscription(Range, f'/ultrasonic/{n}', lambda m, k=n: got['us'][k].append(m), qos_profile_sensor_data)
    tester.create_subscription(EncoderState, '/encoder_state', lambda m: got['enc'].append(m), 10)
    tester.create_subscription(ArmFeedback, '/arm_feedback', lambda m: got['arm'].append(m), 10)
    tester.create_subscription(Imu, '/imu/data', lambda m: got['imu'].append(m), qos_profile_sensor_data)
    tester.create_subscription(Float32, '/battery_voltage', lambda m: got['bat'].append(m), 10)
    cmd_pub = tester.create_publisher(Twist, '/cmd_vel', 10)
    arm_pub = tester.create_publisher(ArmCommand, '/arm_cmd', 10)
    estop_pub = tester.create_publisher(Bool, '/estop', 10)
    ex = SingleThreadedExecutor()
    ex.add_node(bridge)
    ex.add_node(tester)

    def spin(seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            ex.spin_once(timeout_sec=0.02)

    yield dict(master=master, spin=spin, got=got, cmd_pub=cmd_pub, arm_pub=arm_pub, estop_pub=estop_pub, bridge=bridge)
    ex.shutdown()
    bridge.destroy_node()
    tester.destroy_node()
    rclpy.shutdown()
    os.close(master)
    os.close(slave)
    if old_domain is None:
        os.environ.pop('ROS_DOMAIN_ID', None)
    else:
        os.environ['ROS_DOMAIN_ID'] = old_domain


def test_mega_to_pi_all_frame_types(rig):
    m, spin, got = rig['master'], rig['spin'], rig['got']
    spin(1.0)                                                       # let discovery settle
    enc = struct.pack('<6iIB', 0, 0, 0, 0, 0, 0, 5, 1)             # encoder-less: ticks zero, E-stop byte set
    arm = struct.pack('<4fBf', 0.1, -0.2, 0.3, 0.4, 1, 0.55)
    imu = struct.pack('<10f', 1.0, 0.0, 0.0, 0.0, 0.01, 0.02, 0.03, 0.0, 0.0, 9.81)
    bat = struct.pack('<f', 11.7)
    us = struct.pack('<5H', 450, 0, 1200, 800, 350)
    os.write(m, b'\x00\x13\xff')                                    # garbage before the first frame
    os.write(m, frame(0x01, enc))
    bad = bytearray(frame(0x03, bat)); bad[-1] ^= 0xFF
    os.write(m, bytes(bad))                                         # bad checksum: must be dropped
    os.write(m, frame(0x7F, b'abcd'))                               # unknown id: dropped
    os.write(m, frame(0x03, b'\x00\x00'))                           # known id, wrong length: dropped
    arm_frame = frame(0x02, arm)
    os.write(m, arm_frame[:7]); spin(0.1); os.write(m, arm_frame[7:])   # one frame split across two writes
    os.write(m, frame(0x20, imu))
    os.write(m, frame(0x03, bat))
    os.write(m, frame(0x05, us))
    spin(1.0)

    assert len(got['enc']) == 1 and got['enc'][0].estop is True and got['enc'][0].seq == 5 and list(got['enc'][0].ticks) == [0] * 6
    assert len(got['arm']) == 1
    assert all(abs(a - b) < 1e-5 for a, b in zip(got['arm'][0].joint_positions, [0.1, -0.2, 0.3, 0.4]))
    assert got['arm'][0].gripper_state is True and abs(got['arm'][0].grip_current - 0.55) < 1e-5
    assert len(got['imu']) == 1 and got['imu'][0].orientation.w == 1.0 and abs(got['imu'][0].linear_acceleration.z - 9.81) < 1e-4
    assert len(got['us']['fl']) == 1 and abs(got['us']['fl'][0].range - 0.45) < 1e-4
    assert math.isinf(got['us']['fr'][0].range)
    assert abs(got['us']['rl'][0].range - 1.2) < 1e-4 and abs(got['us']['rr'][0].range - 0.8) < 1e-4 and abs(got['us']['rear'][0].range - 0.35) < 1e-4
    assert len(got['bat']) == 1 and abs(got['bat'][0].data - 11.7) < 1e-4, 'only the good battery frame may be published'


def test_pi_to_mega_commands(rig):
    m, spin = rig['master'], rig['spin']
    spin(1.0)
    tw = Twist(); tw.linear.x = 0.3; tw.angular.z = -0.2
    rig['cmd_pub'].publish(tw)
    ac = ArmCommand(); ac.joint_angles = [0.5, 0.6, 0.7, 0.8]; ac.gripper_close = True
    rig['arm_pub'].publish(ac)
    spin(0.3)
    frames = read_frames(m)
    by_id = {mid: payload for mid, payload in frames}
    assert 0x10 in by_id and 0x11 in by_id, f'frames seen: {[hex(i) for i, _ in frames]}'
    v, w = struct.unpack('<ff', by_id[0x10])
    assert abs(v - 0.3) < 1e-5 and abs(w + 0.2) < 1e-5
    j0, j1, j2, j3, grip = struct.unpack('<ffffB', by_id[0x11])
    assert all(abs(a - b) < 1e-5 for a, b in zip((j0, j1, j2, j3), (0.5, 0.6, 0.7, 0.8))) and grip == 1


def test_estop_frame_on_change_and_resent(rig):
    m, spin = rig['master'], rig['spin']
    spin(1.0)
    spin(0.7)
    assert 0x12 not in {i for i, _ in read_frames(m, 0.05)}, 'nothing may be sent before the first /estop message'
    rig['estop_pub'].publish(Bool(data=True))
    spin(1.3)
    ids = [(i, p) for i, p in read_frames(m, 0.05) if i == 0x12]
    assert len(ids) >= 3 and all(p == b'\x01' for _, p in ids), 'latch frame on change, then re-sent at 2 Hz'
    rig['estop_pub'].publish(Bool(data=False))
    spin(0.6)
    fr = [p for i, p in read_frames(m, 0.05) if i == 0x12]
    assert fr.count(b'\x00') == 3, 'True->False edge: exactly 3 clear frames'
    spin(2.0)
    assert [p for i, p in read_frames(m, 0.05) if i == 0x12] == [], 'no 0x12 frames at all after the clear repeats'
    rig['estop_pub'].publish(Bool(data=False))
    spin(1.0)
    assert [p for i, p in read_frames(m, 0.05) if i == 0x12] == [], 'False after False sends nothing'


def test_estop_false_first_sends_nothing(rig):
    m, spin = rig['master'], rig['spin']
    spin(1.0)
    rig['estop_pub'].publish(Bool(data=False))
    spin(2.0)
    assert 0x12 not in {i for i, _ in read_frames(m, 0.05)}


def test_bad_checksum_resyncs_one_byte(rig):
    m, spin, got = rig['master'], rig['spin'], rig['got']
    spin(1.0)
    bat = struct.pack('<f', 11.7)
    imu = struct.pack('<10f', 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 9.81)
    os.write(m, bytes([0xAA, 0x01, 0x1D]) + b'\x00' * 10 + frame(0x20, imu) + frame(0x03, bat))   # fake 29-byte frame swallowing a real IMU frame
    spin(0.8)
    assert len(got['imu']) == 1 and len(got['bat']) == 1


def test_port_loss_does_not_crash_and_reopens(rig):
    spin, bridge = rig['spin'], rig['bridge']
    spin(0.5)
    bridge.ser_main.close()                      # simulate a dead port: is_open False, then OSError-like failures
    tw = Twist(); tw.linear.x = 0.1
    rig['cmd_pub'].publish(tw)
    spin(0.5)                                    # must not raise
    spin(2.5)                                    # the reopen timer brings the link back
    assert bridge.ser_main is not None and bridge.ser_main.is_open


def test_arm_feedback_v2_frame(rig):
    """0x02 v2 (34 B, 2026-12-23): the Mega estimate plus gripper pulse, raw ADC, flags, queue, waypoint count and timestamp."""
    m, spin, got = rig['master'], rig['spin'], rig['got']
    spin(1.0)
    flags = 0x01 | 0x10 | 0x80                                      # moving, grip held, config received; no current sensor
    v2 = struct.pack('<4fBf', 0.1, 1.2, -1.5, -1.0472, 1, float('nan')) + struct.pack('<HHHBBBI', 2140, 3, 0, flags, 2, 7, 123456)
    assert len(v2) == 34
    os.write(m, frame(0x02, v2))
    os.write(m, frame(0x02, v2[:33]))                               # 33 B: neither length -> dropped
    spin(1.0)
    assert len(got['arm']) == 1
    a = got['arm'][0]
    assert a.estimate_valid and a.moving and a.grip_held and not a.frozen and not a.current_valid and math.isnan(a.grip_current)
    assert a.queue_pending == 2 and a.waypoints_reached == 7 and a.mega_ms == 123456
    assert abs(a.gripper_position - (2140 - 1000) / 1200.0) < 1e-5 and abs(a.joint_positions[1] - 1.2) < 1e-6


def test_arm_config_and_command_repeat(rig):
    """The bridge sends 0x13 ArmConfig (13 B) and repeats the last 0x11 at 5 Hz (feeds the Mega's arm link watchdog)."""
    m, spin = rig['master'], rig['spin']
    spin(0.5)
    ac = ArmCommand(); ac.joint_angles = [0.0, 0.5, -0.7, -1.0472]; ac.gripper_close = False
    rig['arm_pub'].publish(ac)
    spin(1.2)
    frames = read_frames(m, 0.1)
    cfg = [p for i, p in frames if i == 0x13]
    arm = [p for i, p in frames if i == 0x11]
    assert len(cfg) >= 1 and len(cfg[0]) == 13
    rates = struct.unpack('<4H', cfg[0][:8])
    assert rates == (1200, 1000, 1000, 1000)
    assert len(arm) >= 4 and all(p == arm[0] for p in arm), 'the last 0x11 is repeated unchanged'
