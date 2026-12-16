"""0x04 flow frame through the REAL serial_bridge_node (pty plays the Mega): /vo_speed (Vector3Stamped, base_link) only when
enable_flow_vo:=true; no /vo_speed publisher at all by default. Skipped without the ROS environment."""
import os
import struct
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('igvc_msgs.msg')
pytest.importorskip('serial')

from rclpy.executors import SingleThreadedExecutor            # noqa: E402
from rclpy.node import Node                                    # noqa: E402
from geometry_msgs.msg import Vector3Stamped                   # noqa: E402
from igvc_control.serial_bridge_node import SerialBridgeNode, START_BYTE, compute_checksum  # noqa: E402


def frame(msg_id, payload):
    return bytes([START_BYTE, msg_id, len(payload)]) + payload + bytes([compute_checksum(msg_id, len(payload), payload)])


def flow(dist=1000, fx=100, fy=20, q=255, st=0, ds=0, strength=0):
    return struct.pack('<IhhBBBB', dist, fx, fy, q, st, ds, strength)


def make_rig(extra_args):
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '88'                         # private domain
    master, slave = os.openpty()
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', f'port:={os.ttyname(slave)}', '-p', 'mega_boot_wait_s:=0.0'] + extra_args)
    bridge = SerialBridgeNode()
    tester = Node('flow_tester')
    got = []
    tester.create_subscription(Vector3Stamped, '/vo_speed', got.append, 10)
    ex = SingleThreadedExecutor()
    ex.add_node(bridge)
    ex.add_node(tester)

    def spin(seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            ex.spin_once(timeout_sec=0.02)

    def close():
        ex.shutdown()
        bridge.destroy_node()
        tester.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)
        if old is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old
    return master, spin, got, bridge, close


def test_flow_frame_publishes_vo_speed_when_enabled_with_axis_params():
    master, spin, got, bridge, close = make_rig(
        ['-p', 'enable_flow_vo:=true', '-p', 'flow_port:=""', '-p', 'flow_swap_axes:=true', '-p', 'flow_sign_y:=-1.0',
         '-p', 'flow_good_status:=[0, 2]'])
    try:
        spin(1.0)
        os.write(master, frame(0x04, flow(dist=1000, fx=100, fy=20, q=255, st=0)))   # swap -> vx = 0.20, vy = -1.00
        bad = bytearray(frame(0x04, flow())); bad[-1] ^= 0xFF
        os.write(master, bytes(bad))                                                  # bad checksum: dropped
        os.write(master, frame(0x04, flow()[:-1]))                                    # wrong length: dropped
        os.write(master, frame(0x04, flow(st=5)))                                     # status not good: quality 0
        os.write(master, frame(0x04, flow(dist=0)))                                   # invalid distance: quality 0
        spin(1.0)
        assert len(got) == 3
        m = got[0]
        assert m.header.frame_id == 'base_link'
        assert m.vector.x == pytest.approx(0.2) and m.vector.y == pytest.approx(-1.0) and m.vector.z == pytest.approx(1.0)
        assert got[1].vector.z == 0.0 and got[2].vector.z == 0.0
    finally:
        close()


def test_flow_off_by_default_no_publisher_no_output():
    master, spin, got, bridge, close = make_rig([])
    try:
        assert bridge.vo_pub is None
        spin(1.0)
        os.write(master, frame(0x04, flow()))
        spin(0.5)
        assert got == []
    finally:
        close()
