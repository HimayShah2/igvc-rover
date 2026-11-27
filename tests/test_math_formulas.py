"""Pure-function unit tests for CLAUDE.md §4 mathematical & kinematic laws.

Part 1 validates standalone pure-Python reference implementations of §4A–§4C and
slip detection formulas. Part 2 validates the live ROS 2 node implementations
against those exact reference formulas (automatically skipped only if ROS 2 /
rclpy is not sourced in the test shell).
"""

import math
from typing import Iterable, Tuple

import pytest

# ── Part 1: Standalone reference copies of CLAUDE.md §4 formulas ─────────────

DEFAULT_TRACK_WIDTH = 0.58   # W (m)
DEFAULT_WHEEL_RADIUS = 0.10  # r (m)
DEFAULT_ENCODER_CPR = 39524  # ticks / shaft revolution


def ref_skid_steer_ik(
    v: float, w: float, track_width: float = DEFAULT_TRACK_WIDTH, wheel_radius: float = DEFAULT_WHEEL_RADIUS
) -> Tuple[float, float, float, float]:
    """§4.A: v_L = v - w*W/2, v_R = v + w*W/2, omega_L = v_L/r, omega_R = v_R/r."""
    v_left = v - (w * track_width) / 2.0
    v_right = v + (w * track_width) / 2.0
    omega_left = v_left / wheel_radius
    omega_right = v_right / wheel_radius
    return v_left, v_right, omega_left, omega_right


def ref_dead_reckoning_step(
    x: float, y: float, v_left: float, v_right: float, theta_imu: float, dt: float
) -> Tuple[float, float, float]:
    """§4.B: v = (v_L + v_R)/2; x += v*dt*cos(theta_imu); y += v*dt*sin(theta_imu)."""
    v = 0.5 * (v_left + v_right)
    x_next = x + v * dt * math.cos(theta_imu)
    y_next = y + v * dt * math.sin(theta_imu)
    return x_next, y_next, theta_imu


def ref_apf_attractive(
    rover_xy: Tuple[float, float], goal_xy: Tuple[float, float], k_att: float = 1.2
) -> Tuple[float, float]:
    """§4.C: F_att = k_att * (p_goal - p_rover)."""
    return k_att * (goal_xy[0] - rover_xy[0]), k_att * (goal_xy[1] - rover_xy[1])


def ref_apf_repulsive(
    rover_xy: Tuple[float, float],
    obstacles_xy: Iterable[Tuple[float, float]],
    k_rep: float = 2.8,
    d_0: float = 1.8,
) -> Tuple[float, float]:
    """§4.C: F_rep,j = k_rep * (1/d_j - 1/d_0) * (1/d_j^2) * u_hat(obs -> rover) for d_j <= d_0."""
    fx = 0.0
    fy = 0.0
    rx, ry = rover_xy
    for ox, oy in obstacles_xy:
        dx = rx - ox
        dy = ry - oy
        d = math.hypot(dx, dy)
        if 1e-6 < d <= d_0:
            mag = k_rep * (1.0 / d - 1.0 / d_0) / (d * d)
            fx += mag * (dx / d)
            fy += mag * (dy / d)
    return fx, fy


def ref_slip_ratio(v_enc: float, v_imu: float, eps: float = 0.1) -> float:
    """CLAUDE.md §3 / slip_detector_node: s = |v_enc - v_imu| / (v_enc + eps)."""
    return abs(v_enc - v_imu) / (abs(v_enc) + eps)


# ── Tests for Part 1 (Pure reference math, zero ROS required) ────────────────

@pytest.mark.parametrize(
    "v,w,exp_vl,exp_vr,exp_wl,exp_wr",
    [
        (0.6, 0.0, 0.6, 0.6, 6.0, 6.0),
        (-0.4, 0.0, -0.4, -0.4, -4.0, -4.0),
        (0.0, 1.0, -0.29, 0.29, -2.9, 2.9),
        (0.0, -1.0, 0.29, -0.29, 2.9, -2.9),
        (0.5, 1.0, 0.21, 0.79, 2.1, 7.9),
    ],
)
def test_skid_steer_ik_reference(v, w, exp_vl, exp_vr, exp_wl, exp_wr):
    vl, vr, wl, wr = ref_skid_steer_ik(v, w)
    assert vl == pytest.approx(exp_vl, abs=1e-9)
    assert vr == pytest.approx(exp_vr, abs=1e-9)
    assert wl == pytest.approx(exp_wl, abs=1e-9)
    assert wr == pytest.approx(exp_wr, abs=1e-9)


def test_dead_reckoning_step_uses_imu_heading_only():
    # Pure rotation on encoders with equal opposite speeds has zero net linear translation
    x1, y1, th1 = ref_dead_reckoning_step(1.0, 2.0, v_left=-0.3, v_right=0.3, theta_imu=0.75, dt=0.02)
    assert x1 == pytest.approx(1.0)
    assert y1 == pytest.approx(2.0)
    assert th1 == pytest.approx(0.75)

    # Asymmetric wheel speeds (scrub) propagate along theta_imu, never encoder omega
    theta = math.radians(60.0)
    x2, y2, th2 = ref_dead_reckoning_step(0.0, 0.0, v_left=0.4, v_right=0.6, theta_imu=theta, dt=0.5)
    assert x2 == pytest.approx(0.5 * 0.5 * math.cos(theta))
    assert y2 == pytest.approx(0.5 * 0.5 * math.sin(theta))
    assert th2 == pytest.approx(theta)


def test_apf_attractive_and_repulsive_forces():
    fax, fay = ref_apf_attractive((1.0, -0.5), (4.0, 3.5), k_att=1.2)
    assert fax == pytest.approx(3.6)
    assert fay == pytest.approx(4.8)

    # Obstacle beyond d_0 produces zero force
    frx_far, fry_far = ref_apf_repulsive((0.0, 0.0), [(2.5, 0.0)], k_rep=2.8, d_0=1.8)
    assert (frx_far, fry_far) == (0.0, 0.0)

    # Obstacle ahead at (1.0, 0.0) pushes rover strictly in -x direction
    frx, fry = ref_apf_repulsive((0.0, 0.0), [(1.0, 0.0)], k_rep=2.8, d_0=1.8)
    expected_mag = 2.8 * (1.0 / 1.0 - 1.0 / 1.8) / (1.0 ** 2)
    assert frx == pytest.approx(-expected_mag)
    assert fry == pytest.approx(0.0)

    # Closer obstacle must yield strictly stronger repulsion
    frx_near, _ = ref_apf_repulsive((0.0, 0.0), [(0.5, 0.0)], k_rep=2.8, d_0=1.8)
    assert abs(frx_near) > abs(frx)


def test_slip_ratio_formula():
    assert ref_slip_ratio(0.5, 0.5, eps=0.1) == pytest.approx(0.0)
    assert ref_slip_ratio(0.0, 0.0, eps=0.1) == pytest.approx(0.0)
    # Wheels spinning 0.8 m/s while rover stationary (v_imu = 0.0) -> high slip > 0.35 threshold
    s = ref_slip_ratio(0.8, 0.0, eps=0.1)
    assert s == pytest.approx(0.8 / 0.9)
    assert s > 0.35


# ── Part 2: Cross-check actual ROS 2 node code against reference formulas ────

def _ensure_rclpy_initialized():
    rclpy = pytest.importorskip("rclpy")
    if not rclpy.ok():
        rclpy.init()
    return rclpy


def test_pose_estimator_node_matches_dead_reckoning_and_checkpoint_law():
    _ensure_rclpy_initialized()
    from igvc_localization.pose_estimator_node import PoseEstimatorNode, yaw_to_quaternion
    from igvc_msgs.msg import CheckpointCorrection, EncoderState
    from sensor_msgs.msg import Imu

    node = PoseEstimatorNode()
    try:
        theta = math.radians(37.0)
        imu_msg = Imu()
        imu_msg.orientation = yaw_to_quaternion(theta)
        node.imu_callback(imu_msg)

        # Equal left/right tick delta over dt = 0.02 s -> distance = ticks * 2*pi*r / CPR
        ticks_l, ticks_r = 200, 400
        enc = EncoderState()
        enc.ticks = [ticks_l, ticks_l, ticks_l, ticks_r, ticks_r, ticks_r]
        enc.estop = False
        node.encoder_callback(enc)

        meters_per_tick = (2.0 * math.pi * DEFAULT_WHEEL_RADIUS) / DEFAULT_ENCODER_CPR
        dt = 0.02
        vl = (ticks_l * meters_per_tick) / dt
        vr = (ticks_r * meters_per_tick) / dt
        exp_x, exp_y, exp_th = ref_dead_reckoning_step(0.0, 0.0, vl, vr, theta, dt)

        assert node.x == pytest.approx(exp_x, abs=1e-9)
        assert node.y == pytest.approx(exp_y, abs=1e-9)
        assert node.yaw == pytest.approx(exp_th, abs=1e-9)

        # §4.B.2: Checkpoint reset updates (x, y) while preserving IMU heading theta
        cp = CheckpointCorrection()
        cp.checkpoint_id = 1
        cp.x = 2.0
        cp.y = 1.5
        node.checkpoint_callback(cp)
        assert node.x == pytest.approx(2.0)
        assert node.y == pytest.approx(1.5)
        assert node.yaw == pytest.approx(exp_th, abs=1e-9)
    finally:
        node.destroy_node()


def test_slip_detector_node_matches_slip_ratio_formula():
    """Encoder-less design: slip = |v_wheel - v_camera| / (|v_wheel| + eps), low-pass filtered, from /vo_speed samples.
    Here the wheel speed comes from encoder ticks (wheel_source 'encoders', the optional path) so the formula can be checked exactly."""
    _ensure_rclpy_initialized()
    from igvc_localization.slip_detector_node import SlipDetectorNode
    from igvc_msgs.msg import EncoderState
    from geometry_msgs.msg import Vector3Stamped

    node = SlipDetectorNode()
    node.wheel_source = 'encoders'
    published = []
    node.slip_pub.publish = lambda m: published.append(m)
    try:
        enc = EncoderState()
        # Choose ticks so v_enc ~ 0.60 m/s over 0.02s
        target_ticks = int(round(0.60 * 0.02 * DEFAULT_ENCODER_CPR / (2.0 * math.pi * DEFAULT_WHEEL_RADIUS)))
        enc.ticks = [target_ticks] * 6
        node.enc_cb(enc)
        vo = Vector3Stamped()
        vo.vector.x = 0.10                 # the camera sees only 0.10 m/s while the wheels turn at ~0.60 m/s
        vo.vector.z = 1.0                  # full quality; stamp 0 = "use now"
        for _ in range(80):                # the filter needs a few time constants to settle
            node.vo_cb(vo)
        node.publish_slip()

        assert len(published) == 1
        expected = min(1.0, ref_slip_ratio(node.v_enc, 0.10, eps=0.1))
        assert published[0].ratio == pytest.approx(expected, abs=1e-3)
        assert bool(published[0].traction_loss) == bool(expected > 0.35)
    finally:
        node.destroy_node()


def _scan_with_point(bx, by):
    """160-sample, +-80 deg LaserScan (lidar frame) containing one return at (bx, by)."""
    from sensor_msgs.msg import LaserScan
    s = LaserScan()
    s.angle_min, s.angle_increment = math.radians(-80.0), math.radians(160.0) / 159.0
    s.range_min, s.range_max = 0.15, 12.0
    s.ranges = [float('inf')] * 160
    if bx is not None:
        i = int(round((math.atan2(by, bx) - s.angle_min) / s.angle_increment))
        s.ranges[i] = math.hypot(bx, by)
    return s


def test_local_planner_rollout_drives_clear_and_avoids_obstacle():
    _ensure_rclpy_initialized()
    from geometry_msgs.msg import PoseStamped
    from igvc_planning.local_planner_node import LocalPlannerNode

    node = LocalPlannerNode()
    cmds = []
    node.cmd_pub.publish = lambda m: cmds.append(m)
    try:
        pose = PoseStamped()
        pose.pose.orientation.w = 1.0  # yaw = 0
        wp = PoseStamped()
        wp.pose.position.x = 5.0
        node.pose_cb(pose)
        node.wp_cb(wp)
        node.scan_cb(_scan_with_point(None, None))
        node.plan_step()
        assert cmds[-1].linear.x > 0.5            # clear goal ahead -> full speed
        assert abs(cmds[-1].angular.z) < 0.2      # and (nearly) straight

        # an obstacle dead ahead and slightly right must not be driven into: slow down or steer left
        node.scan_cb(_scan_with_point(1.0, -0.15))
        node.plan_step()
        assert cmds[-1].linear.x < 0.5 or cmds[-1].angular.z > 0.1
        # footprint safety: the chosen arc may run into the point only beyond its braking distance
        import numpy as np
        obs = np.array([[1.0 + node.LIDAR_X, -0.15, node.PT_R]])      # scan point (lidar frame) -> base_link
        v = cmds[-1].linear.x
        x, y, th = node._rollout(v, cmds[-1].angular.z)
        hit = np.nonzero(node._clearance(x, y, th, obs) < node.margin)[0]
        if hit.size:
            assert v * node.dt * int(hit[0]) >= v * v / (2.0 * node.a_dec)
    finally:
        node.destroy_node()
