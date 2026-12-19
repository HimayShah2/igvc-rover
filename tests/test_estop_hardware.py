"""Hardware E-stop reaches the topic and the nodes (2026-12-08).

serial_bridge_node: Mega frame 0x01 (E-stop byte = hardware pin OR software latch) -> /estop. Merge rule: latched if EITHER source is
latched. Mega latched -> /estop True (at once, then every 0.5 s). A software False never lifts a hardware latch (the bridge re-asserts True).
/estop goes False only when the Mega reports clear and no software True holds. The bridge's own /estop messages are not read as a software
command. local_planner_node: zero /cmd_vel while /estop is True. task_state_machine_node: pauses, resumes on clear with its timers moved.
A pseudo-terminal plays the Mega. Needs a sourced ROS 2 Jazzy workspace; skipped otherwise.
"""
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
from geometry_msgs.msg import Twist, PoseStamped              # noqa: E402
from std_msgs.msg import Bool                                  # noqa: E402
from igvc_control.serial_bridge_node import SerialBridgeNode, START_BYTE, compute_checksum  # noqa: E402


def frame(msg_id, payload):
    return bytes([START_BYTE, msg_id, len(payload)]) + payload + bytes([compute_checksum(msg_id, len(payload), payload)])


def enc(estop, seq=1):
    return frame(0x01, struct.pack('<6iIB', 0, 0, 0, 0, 0, 0, seq, 1 if estop else 0))


def read_frames(fd, window_s=0.3):
    buf, t0 = bytearray(), time.time()
    while time.time() - t0 < window_s:
        r, _, _ = select.select([fd], [], [], 0.05)
        if r:
            buf.extend(os.read(fd, 4096))
    out = []
    while len(buf) >= 4:
        if buf[0] != START_BYTE:
            buf.pop(0)
            continue
        n = buf[2]
        if len(buf) < 4 + n:
            break
        out.append((buf[1], bytes(buf[3:3 + n])))
        del buf[:4 + n]
    return out


@pytest.fixture()
def rig():
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '145'
    master, slave = os.openpty()
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', f'port:={os.ttyname(slave)}', '-p', 'mega_boot_wait_s:=0.0'])
    bridge = SerialBridgeNode()
    tester = Node('estop_tester')
    seen = []
    tester.create_subscription(Bool, '/estop', lambda m: seen.append(bool(m.data)), 10)
    pub = tester.create_publisher(Bool, '/estop', 10)
    ex = SingleThreadedExecutor()
    ex.add_node(bridge)
    ex.add_node(tester)

    def spin(seconds):
        t0 = time.time()
        while time.time() - t0 < seconds:
            ex.spin_once(timeout_sec=0.02)

    spin(1.0)
    yield dict(master=master, spin=spin, seen=seen, pub=pub, bridge=bridge)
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


def test_clear_mega_publishes_nothing_and_sends_nothing(rig):
    os.write(rig['master'], enc(False))
    rig['spin'](0.5)
    assert rig['seen'] == []
    assert 0x12 not in {i for i, _ in read_frames(rig['master'], 0.1)}


def test_hardware_latch_publishes_true_and_does_not_become_a_software_latch(rig):
    m, spin = rig['master'], rig['spin']
    os.write(m, enc(True))
    spin(0.5)
    assert rig['seen'] and rig['seen'][0] is True and all(rig['seen'])
    assert rig['bridge'].estop_state is None, 'the bridge must not read its own /estop True as a software command'
    assert 0x12 not in {i for i, _ in read_frames(m, 0.1)}, 'no 0x12 = 1 frame may be sent for a hardware latch'
    n = len(rig['seen'])
    spin(1.2)                                                       # re-published at 2 Hz while latched (late joiners)
    assert len(rig['seen']) >= n + 2 and all(rig['seen'])


def test_software_false_cannot_lift_a_hardware_latch(rig):
    m, spin = rig['master'], rig['spin']
    os.write(m, enc(True))
    spin(0.4)
    rig['seen'].clear()
    rig['pub'].publish(Bool(data=False))                            # operator clears while the Mega still reports the latch
    spin(0.3)
    assert rig['seen'][0] is False and rig['seen'][-1] is True and rig['bridge'].bus_estop is True   # False seen, True re-asserted at once
    fr = read_frames(m, 0.1)
    assert (0x12, b'\x00') in fr, 'the clear request must reach the Mega (it applies it only when its pin is healthy)'
    rig['seen'].clear()
    os.write(m, enc(False))                                         # Mega applied the clear
    spin(0.4)
    assert rig['seen'] == [False]
    assert rig['bridge'].bus_estop is False


def test_hardware_clear_alone_clears_the_topic(rig):
    m, spin = rig['master'], rig['spin']
    os.write(m, enc(True))
    spin(0.3)
    rig['seen'].clear()
    os.write(m, enc(False))
    spin(0.4)
    assert rig['seen'] == [False]


def test_software_true_is_sent_and_a_mega_clear_does_not_override_it(rig):
    m, spin = rig['master'], rig['spin']
    rig['pub'].publish(Bool(data=True))
    spin(0.3)
    assert (0x12, b'\x01') in read_frames(m, 0.1)
    os.write(m, enc(True))                                          # Mega reports the software latch
    spin(0.3)
    os.write(m, enc(False))                                         # a stray clear report while the software True still holds
    spin(0.3)
    assert rig['seen'][-1] is True, 'a software True must hold: the topic never goes False on a Mega report alone'


# ------------------------------------------------------------------ planner and state machine
def test_planner_publishes_zero_and_holds_while_estop():
    from igvc_planning.local_planner_node import LocalPlannerNode
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '146'
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    n = LocalPlannerNode()
    tester = Node('planner_estop_tester')
    cmds = []
    tester.create_subscription(Twist, '/cmd_vel', lambda m: cmds.append((m.linear.x, m.angular.z)), 10)
    pub = tester.create_publisher(Bool, '/estop', 10)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    ex.add_node(tester)
    try:
        n.prev_v, n.prev_w = 0.4, 0.3
        for _ in range(30):
            ex.spin_once(timeout_sec=0.02)
        pub.publish(Bool(data=True))
        t0 = time.time()
        while time.time() - t0 < 0.8:
            ex.spin_once(timeout_sec=0.02)
        assert n.estop is True
        assert cmds and all(c == (0.0, 0.0) for c in cmds), cmds
        assert n.prev_v == 0.0 and n.prev_w == 0.0
        pub.publish(Bool(data=False))
        t0 = time.time()
        while time.time() - t0 < 0.4:
            ex.spin_once(timeout_sec=0.02)
        assert n.estop is False
    finally:
        ex.shutdown()
        n.destroy_node()
        tester.destroy_node()
        rclpy.shutdown()
        if old is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old


def test_state_machine_pauses_and_resumes_with_shifted_timers(tmp_path):
    from igvc_planning.task_state_machine_node import TaskStateMachineNode, CompetitionState
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '147'
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    n = None
    tester = None
    try:
        n = TaskStateMachineNode()
        tester = Node('fsm_estop_tester')
        cmds = []
        tester.create_subscription(Twist, '/cmd_vel', lambda m: cmds.append(m), 10)
        pub = tester.create_publisher(Bool, '/estop', 10)
        from sensor_msgs.msg import Imu
        imu_pub = tester.create_publisher(Imu, '/imu/data', 10)
        tester.create_timer(0.02, lambda: imu_pub.publish(Imu()))     # fake live IMU: the FSM does not run without one (require_imu)
        ex = SingleThreadedExecutor()
        ex.add_node(n)
        ex.add_node(tester)
        n.state = CompetitionState.NAVIGATE
        n.waypoints = [(5.0, 0.0, 'A'), (9.0, 0.0, 'B')]
        n.current_waypoint_idx = 0
        n.traffic_stop, n.traffic_stop_timer = True, 100          # a counted-down hold: it must not run down while paused
        n._near_t0 = n.get_clock().now().nanoseconds * 1e-9
        t_near = n._near_t0
        for _ in range(20):
            ex.spin_once(timeout_sec=0.02)
        pub.publish(Bool(data=True))
        t0 = time.time()
        while time.time() - t0 < 0.5:
            ex.spin_once(timeout_sec=0.02)
        assert n.estop is True
        timer_at_pause = n.traffic_stop_timer
        idx_at_pause = n.current_waypoint_idx
        t0 = time.time()
        while time.time() - t0 < 1.0:
            ex.spin_once(timeout_sec=0.02)
        assert n.traffic_stop_timer == timer_at_pause, 'tick counters must not run down during the pause'
        assert n.current_waypoint_idx == idx_at_pause
        assert cmds and all(c.linear.x == 0.0 and c.angular.z == 0.0 for c in cmds)
        pub.publish(Bool(data=False))
        t0 = time.time()
        while time.time() - t0 < 0.5:
            ex.spin_once(timeout_sec=0.02)
        assert n.estop is False
        assert n._near_t0 >= t_near + 1.0, 'wall-clock stamps move forward by the pause length'
        assert n.traffic_stop_timer < timer_at_pause, 'the hold runs again after the clear'
    finally:
        if n is not None:
            n.destroy_node()
        if tester is not None:
            tester.destroy_node()
        rclpy.shutdown()
        if old is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old


def test_mega_boot_wait_holds_frames_then_reasserts_software_estop():
    """Opening the port resets the Mega (DTR): no frames during mega_boot_wait_s, boot bytes flushed, then a held software True is re-sent."""
    old = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '146'
    master, slave = os.openpty()
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', f'port:={os.ttyname(slave)}', '-p', 'mega_boot_wait_s:=0.6'])
    bridge = SerialBridgeNode()
    try:
        bridge.estop_state = True                     # a software latch the operator set before the reset
        os.write(master, b'\x00\xffboot noise\xaa')   # bootloader bytes during the wait: must be flushed, not parsed
        bridge._write_estop(1)
        bridge.read_serial()
        assert read_frames(master, 0.1) == []         # nothing is sent while the Mega boots
        time.sleep(0.6)
        bridge.read_serial()                          # boot wait over: flush and re-assert
        assert (0x12, b'\x01') in read_frames(master, 0.2)
        assert len(bridge.main_rx_buffer) == 0
    finally:
        bridge.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)
        if old is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old
