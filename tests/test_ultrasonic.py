"""Tests for configurable 5-ultrasonic sensor geometry, memory, bridge, and planner avoidance."""
import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.ultrasonic_avoidance import (  # noqa: E402
    ULTRASONIC_NAMES,
    UltrasonicMemory,
    compute_sensor_poses,
    range_to_base_point,
)


def test_configurable_inset_poses():
    yaws = {'fl': 0.7854, 'fr': -0.7854, 'rl': 2.3562, 'rr': -2.3562, 'rear': 3.1416}
    poses = compute_sensor_poses(0.75, 0.45, 0.04, 0.03, 0.03, yaws)
    assert set(poses) == set(ULTRASONIC_NAMES)
    assert poses['fl'][:2] == pytest.approx((0.335, 0.195))
    assert poses['fr'][:2] == pytest.approx((0.335, -0.195))
    assert poses['rl'][:2] == pytest.approx((-0.335, 0.195))
    assert poses['rr'][:2] == pytest.approx((-0.335, -0.195))
    assert poses['rear'][:2] == pytest.approx((-0.345, 0.0))

    poses2 = compute_sensor_poses(0.75, 0.45, 0.08, 0.05, 0.06, yaws)
    assert poses2['fl'][:2] == pytest.approx((0.295, 0.175))
    assert poses2['rear'][:2] == pytest.approx((-0.315, 0.0))


def test_range_projection_and_limits():
    pose = (0.335, 0.195, math.pi / 4.0)
    assert range_to_base_point(float('inf'), pose, 0.05, 1.8) is None
    assert range_to_base_point(0.02, pose, 0.05, 1.8) is None
    assert range_to_base_point(2.2, pose, 0.05, 1.8) is None
    bx, by = range_to_base_point(1.0, pose, 0.05, 1.8)
    assert bx == pytest.approx(0.335 + math.sqrt(0.5))
    assert by == pytest.approx(0.195 + math.sqrt(0.5))


def test_ultrasonic_memory_cone_clearing_and_zones():
    yaws = {'fl': 0.7854, 'fr': -0.7854, 'rl': 2.3562, 'rr': -2.3562, 'rear': 3.1416}
    poses = compute_sensor_poses(0.75, 0.45, 0.04, 0.03, 0.03, yaws)
    mem = UltrasonicMemory(cell_size=0.06)
    hl, hw, shrink = 0.954 / 2.0, 0.733 / 2.0, 0.20

    # Rear sensor detects obstacle 0.6 m behind (-0.945, 0.0)
    mem.update_reading('rear', 0.6, poses['rear'], (0.0, 0.0, 0.0), 10.0, 0.05, 1.8, 0.5236, 0.12, [], hl, hw, shrink)
    pts = mem.query_base(0.0, 0.0, 0.0, 10.1, 2.0, 0.05, hl, hw, shrink)
    assert pts.shape == (1, 3)
    assert pts[0, 0] == pytest.approx(-0.945, abs=0.01)

    # Newer reading sees 1.5 m -> clears the 0.6 m point immediately
    mem.update_reading('rear', 1.5, poses['rear'], (0.0, 0.0, 0.0), 10.2, 0.05, 1.8, 0.5236, 0.12, [], hl, hw, shrink)
    pts2 = mem.query_base(0.0, 0.0, 0.0, 10.3, 2.0, 0.05, hl, hw, shrink)
    assert pts2.shape == (1, 3)
    assert pts2[0, 0] == pytest.approx(-1.845, abs=0.01)

    # Clear reading (inf) clears all points in that cone
    mem.update_reading('rear', float('inf'), poses['rear'], (0.0, 0.0, 0.0), 10.4, 0.05, 1.8, 0.5236, 0.12, [], hl, hw, shrink)
    assert mem.query_base(0.0, 0.0, 0.0, 10.5, 2.0, 0.05, hl, hw, shrink).shape == (0, 3)

    # Traversable zone (ramp) ignores points inside it
    mem.update_reading('fl', 0.8, poses['fl'], (0.0, 0.0, 0.0), 11.0, 0.05, 1.8, 0.5236, 0.12, [(0.5, 0.0, 2.0, 2.0)], hl, hw, shrink)
    assert mem.query_base(0.0, 0.0, 0.0, 11.1, 2.0, 0.05, hl, hw, shrink).shape == (0, 3)


def test_local_planner_ultrasonic_runtime_reconfig_and_avoidance():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('igvc_msgs.msg')
    from geometry_msgs.msg import PoseStamped, Twist
    from rcl_interfaces.msg import Parameter as RosParam, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, Range
    from igvc_planning.local_planner_node import LocalPlannerNode

    old_domain = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '88'
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    planner = LocalPlannerNode()
    tester = Node('us_planner_tester')
    cmds = []
    tester.create_subscription(Twist, '/cmd_vel', cmds.append, 10)
    pose_pub = tester.create_publisher(PoseStamped, '/pose', 10)
    wp_pub = tester.create_publisher(PoseStamped, '/target_waypoint', 10)
    scan_pub = tester.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    fl_pub = tester.create_publisher(Range, '/ultrasonic/fl', qos_profile_sensor_data)
    rear_pub = tester.create_publisher(Range, '/ultrasonic/rear', qos_profile_sensor_data)
    param_cli = tester.create_client(SetParameters, '/local_planner_node/set_parameters')

    ex = SingleThreadedExecutor()
    ex.add_node(planner)
    ex.add_node(tester)

    def spin(sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            ex.spin_once(timeout_sec=0.02)

    try:
        spin(0.6)
        assert param_cli.wait_for_service(timeout_sec=2.0)

        # Reconfigure corner inset dynamically
        req = SetParameters.Request()
        p = RosParam(name='ultrasonic_corner_inset_x')
        p.value = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=0.08)
        req.parameters = [p]
        fut = param_cli.call_async(req)
        while not fut.done():
            ex.spin_once(timeout_sec=0.02)
        assert fut.result().results[0].successful
        assert planner.us_poses['fl'][0] == pytest.approx(0.295)

        # Feed empty front LiDAR + pose + goal + close FL corner ultrasonic hit
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose.orientation.w = 1.0
        wp = PoseStamped()
        wp.header.frame_id = 'odom'
        wp.pose.position.x = 3.0
        scan = LaserScan()
        scan.header.frame_id = 'lidar_link'
        scan.angle_min = -1.396
        scan.angle_max = 1.396
        scan.angle_increment = 0.05
        scan.range_min = 0.15
        scan.range_max = 12.0
        scan.ranges = [float('inf')] * 56

        fl_msg = Range()
        fl_msg.radiation_type = Range.ULTRASOUND
        fl_msg.field_of_view = 0.5236
        fl_msg.min_range = 0.05
        fl_msg.max_range = 2.5
        fl_msg.range = 0.35

        rear_msg = Range()
        rear_msg.radiation_type = Range.ULTRASOUND
        rear_msg.field_of_view = 0.5236
        rear_msg.min_range = 0.05
        rear_msg.max_range = 2.5
        rear_msg.range = 0.25

        for _ in range(8):
            now_msg = tester.get_clock().now().to_msg()
            pose.header.stamp = now_msg
            wp.header.stamp = now_msg
            scan.header.stamp = now_msg
            fl_msg.header.stamp = now_msg
            rear_msg.header.stamp = now_msg
            pose_pub.publish(pose)
            wp_pub.publish(wp)
            scan_pub.publish(scan)
            fl_pub.publish(fl_msg)
            rear_pub.publish(rear_msg)
            spin(0.1)

        # Verify ultrasonic points appear in planner obstacle query and bias steering right (w < 0 away from FL)
        obs = planner._update_memory(0.0, 0.0, 0.0, planner.get_clock().now().nanoseconds * 1e-9)
        assert obs.shape[0] >= 2
        assert any(o[0] < -0.5 for o in obs), 'rear ultrasonic point missing from planner obs'
        assert any(o[1] > 0.3 for o in obs), 'FL corner ultrasonic point missing from planner obs'
        assert cmds and cmds[-1].angular.z < -0.05
    finally:
        ex.shutdown()
        planner.destroy_node()
        tester.destroy_node()
        rclpy.shutdown()
        if old_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old_domain


def test_best_arc_prefers_empty_part_of_lane_before_exiting():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('igvc_msgs.msg')
    from igvc_planning.local_planner_node import LocalPlannerNode, lane_edge_gap

    old_domain = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '89'
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    planner = LocalPlannerNode()
    try:
        # Straight lane along +x (y=0), half-width 0.88 m -> inside limits +-0.88 m.
        # Rover sits at (0, 0, 0); obstacle blocks left side (x=1.4, y=+0.35, r=0.25), leaving right half empty!
        planner.lane_line = (0.0, 0.0, 0.0, 0.0, 100.0, 0.0)
        obs = np.array([[1.4, 0.35, 0.25]], dtype=float)
        v, w, ok = planner._best_arc((3.0, 0.0), obs, 0.0, pose=(0.0, 0.0, 0.0), now=100.1)
        assert ok and v > 0.0
        # Rollout along (v, w) must stay inside the lane (lane_edge_gap >= lane_edge_margin)
        x, y, th = planner._rollout(v, w)
        gaps = lane_edge_gap(x, y, th, planner.lane_line[:4], 0.88, planner.HALF_L, planner.HALF_W)
        assert float(gaps.min()) >= float(planner.get_parameter('lane_edge_margin_m').value) - 1e-6
        assert w <= 0.0  # steers right into the empty half of the lane
    finally:
        planner.destroy_node()
        rclpy.shutdown()
        if old_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old_domain


def test_best_arc_exits_lane_as_second_choice_when_center_is_blocked():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('igvc_msgs.msg')
    from igvc_planning.local_planner_node import LocalPlannerNode

    old_domain = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '90'
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    planner = LocalPlannerNode()
    try:
        # Center cone (x=1.4, y=0.0, r=0.22) inside a 1.76 m lane (+-0.88) leaves only ~0.66 m (< 0.733 m rover width):
        # no unblocked inside-lane arc exists, so exiting slightly is allowed as second choice!
        planner.lane_line = (0.0, 0.0, 0.0, 0.0, 100.0, 0.0)
        obs = np.array([[1.4, 0.0, 0.22]], dtype=float)
        v, w, ok = planner._best_arc((4.0, 0.0), obs, 0.0, pose=(0.0, 0.0, 0.0), now=100.1)
        assert ok and v > 0.0
    finally:
        planner.destroy_node()
        rclpy.shutdown()
        if old_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old_domain


def test_corridor_corner_ultrasonic_prevents_wall_swing():
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('igvc_msgs.msg')
    from igvc_planning.local_planner_node import LocalPlannerNode

    old_domain = os.environ.get('ROS_DOMAIN_ID')
    os.environ['ROS_DOMAIN_ID'] = '91'
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init()
    planner = LocalPlannerNode()
    try:
        # Simulate two parallel tunnel walls (width 1.14 m, rover angled slightly right so ang > 0 -> normally w > 0 left turn)
        xs = np.linspace(0.65, 2.4, 15)
        P = np.vstack([
            np.column_stack([xs, np.full_like(xs, 0.57) - 0.15 * xs]),
            np.column_stack([xs, np.full_like(xs, -0.57) - 0.15 * xs]),
        ])
        planner.scan_pts = P
        planner.scan_t = planner.get_clock().now().nanoseconds * 1e-9
        now_s = planner.get_clock().now().nanoseconds * 1e-9
        # Rear-right corner very close to right wall: turning left (w > 0) would swing RR into the wall!
        planner.us_latest['rr'] = (0.16, now_s)
        cor = planner._corridor_cmd((3.0, 0.0))
        assert cor is not None
        assert cor[1] <= 0.0
    finally:
        planner.destroy_node()
        rclpy.shutdown()
        if old_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = old_domain
