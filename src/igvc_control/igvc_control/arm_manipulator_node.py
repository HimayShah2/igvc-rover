import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from igvc_msgs.msg import ArmCommand, ArmFeedback
from igvc_msgs.srv import SolveIK
from std_msgs.msg import String
from std_srvs.srv import Trigger
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default


class ArmManipulatorNode(Node):
    """
    IGVC Rover Manipulator Coordinator Node.
    Coordinates the serial arm: 3-DOF on the real rover (waist, shoulder, elbow + gripper servo; the wrist slot = fixed mount angle).
    - Subscribes to /arm_feedback to track actual servo joint positions and grip current.
    - Uses /solve_ik client to calculate target joint configurations.
    - Implements automated pick-and-place state sequences for the Robofest payload challenge.
    - Publishes /arm_cmd to serial bridge (or simulated_mega_bridge in Gazebo).
    """

    # Joint angle convention (matches arm_ik_solver_node and the URDF): measured UP from horizontal,
    # zero = arm pointing forward. [joint_1 waist yaw, joint_2 shoulder, joint_3 elbow, joint_4 wrist]
    # Stow pose from archive/2026-12-06/docs/COMPLETE_SYSTEM_GUIDE.md 8.2: q = (0, 75 deg, -110 deg, 35 deg)
    POSTURE_HOME = [math.radians(a) for a in geo('arm_stow_deg', [0.0, 75.0, -110.0, 35.0])]   # robot_geometry.yaml
    ARM_DOF = int(geo('arm_dof', 3))               # 3 = real arm: no wrist servo, the gripper is fixed at arm_wrist_fixed on the forearm
    WRIST_FIXED = geo('arm_wrist_fixed', -1.0472)
    if ARM_DOF == 3:
        POSTURE_HOME[3] = WRIST_FIXED
    # URDF joint limits (rad) for [j1, j2, j3, j4]
    JOINT_MIN = [geo('arm_waist_min', -1.57), geo('arm_shoulder_min', -0.78), geo('arm_elbow_min', -2.09), geo('arm_wrist_min', -1.57)]
    JOINT_MAX = [geo('arm_waist_max', 1.57), geo('arm_shoulder_max', 1.57), geo('arm_elbow_max', 0.52), geo('arm_wrist_max', 1.57)]
    # Cartesian waypoints in arm_base_link frame (guide 8.2): pre-grasp (0.25, 0, 0.15), grasp z = 0.04, lift z = 0.22
    PRE_GRASP = (0.25, 0.0, 0.15)
    GRASP = (0.25, 0.0, 0.04)
    LIFT = (0.25, 0.0, 0.22)

    def __init__(self):
        super().__init__('arm_manipulator_node')

        self.declare_parameter('target_x', self.GRASP[0])
        self.declare_parameter('target_y', self.GRASP[1])
        self.declare_parameter('target_z', self.GRASP[2])
        self.declare_parameter('pre_grasp_dx', 0.00)
        self.declare_parameter('pre_grasp_dz', 0.14)
        self.declare_parameter('grasp_dz', 0.04)
        self.declare_parameter('lift_dz', 0.15)
        self.declare_parameter('grasp_phi', -0.92)

        self.cmd_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
        self.status_pub = self.create_publisher(String, '/arm/status', 10)
        self.fb_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.feedback_cb, 10)
        self.target_sub = self.create_subscription(Point, '/arm/target_pose', self.target_pose_cb, 10)
        self.ik_client = self.create_client(SolveIK, '/solve_ik')

        self.pickup_srv = self.create_service(Trigger, '/arm/execute_pickup', self.pickup_service_cb)
        self.stow_srv = self.create_service(Trigger, '/arm/stow', self.stow_service_cb)

        self.target_point = (
            float(self.get_parameter('target_x').value),
            float(self.get_parameter('target_y').value),
            float(self.get_parameter('target_z').value),
        )
        self.current_joints = list(self.POSTURE_HOME)
        self.gripper_closed = False
        self.grip_current = 0.0
        self.is_busy = False
        self.postures = {}
        self.ik_futures = {}

        self.seq_stage = None
        self.seq_timer = 0
        self.timer = self.create_timer(0.1, self.sequence_tick)
        self.get_logger().info('ArmManipulatorNode active (IK-driven pick-and-place, guide 8.2 waypoints).')

    def feedback_cb(self, msg: ArmFeedback):
        if len(msg.joint_positions) >= 4:
            self.current_joints = list(msg.joint_positions)
        self.gripper_closed = msg.gripper_state
        self.grip_current = msg.grip_current

    def target_pose_cb(self, msg: Point):
        self.target_point = (float(msg.x), float(msg.y), float(msg.z))

    def _pub_status(self, status: str):
        m = String()
        m.data = status
        self.status_pub.publish(m)

    def pickup_service_cb(self, request, response):
        if self.is_busy:
            response.success = False
            response.message = 'Manipulator is currently executing another trajectory.'
            return response
        if not self.ik_client.service_is_ready():
            response.success = False
            response.message = '/solve_ik service not available.'
            return response
        tx, ty, tz = self.target_point
        pre_dx = float(self.get_parameter('pre_grasp_dx').value)
        pre_dz = float(self.get_parameter('pre_grasp_dz').value)
        grasp_dz = float(self.get_parameter('grasp_dz').value)
        lift_dz = float(self.get_parameter('lift_dz').value)
        phi = float(self.get_parameter('grasp_phi').value)
        waypoints = (
            ('pre', (tx + pre_dx, ty, tz + pre_dz)),
            ('grasp', (tx, ty, tz + grasp_dz)),
            ('lift', (tx, ty, tz + lift_dz)),
        )
        self.ik_futures = {}
        for name, (x, y, z) in waypoints:
            req = SolveIK.Request()
            req.x, req.y, req.z, req.phi = float(x), float(y), float(z), phi
            self.ik_futures[name] = self.ik_client.call_async(req)
        self.is_busy = True
        self.seq_stage = 'SOLVE_IK'
        self.seq_timer = 0
        self._pub_status('BUSY')
        response.success = True
        response.message = f'Initiated IK-driven pick sequence for ({tx:.3f}, {ty:.3f}, {tz:.3f}).'
        return response

    def stow_service_cb(self, request, response):
        self.send_command(self.POSTURE_HOME, gripper_close=False)
        self.seq_stage = None
        self.is_busy = False
        response.success = True
        response.message = 'Arm commanded to STOW/HOME position.'
        return response

    def _abort(self, why: str):
        self.get_logger().error(f'Arm: sequence aborted: {why}')
        self.send_command(self.POSTURE_HOME, gripper_close=False)
        self.seq_stage = None
        self.is_busy = False
        self._pub_status(f'REFUSED: {why}')

    def sequence_tick(self):
        if not self.is_busy or self.seq_stage is None:
            return
        self.seq_timer += 1

        if self.seq_stage == 'SOLVE_IK':
            if not all(f.done() for f in self.ik_futures.values()):
                if self.seq_timer > 30:
                    self._abort('IK service timeout')
                return
            for name, fut in self.ik_futures.items():
                res = fut.result()
                if res is None or not res.success:
                    self._abort(f'IK failed for {name}: {None if res is None else res.message}')
                    return
                q = list(res.joint_angles)
                for i in range(4):
                    if not (self.JOINT_MIN[i] - 1e-3 <= q[i] <= self.JOINT_MAX[i] + 1e-3):
                        self._abort(f'IK result for {name} violates joint {i + 1} limit: {q[i]:.3f} rad')
                        return
                self.postures[name] = q
            self.seq_stage, self.seq_timer = 'PRE_GRASP', 0
            self.get_logger().info('Arm: IK solved. Moving to pre-grasp.')

        elif self.seq_stage == 'PRE_GRASP':
            self.send_command(self.postures['pre'], gripper_close=False)
            if self.seq_timer >= 25:
                self.seq_stage, self.seq_timer = 'REACH_PAYLOAD', 0

        elif self.seq_stage == 'REACH_PAYLOAD':
            self.send_command(self.postures['grasp'], gripper_close=False)
            if self.seq_timer >= 25:
                self.seq_stage, self.seq_timer = 'CLOSE_GRIPPER', 0

        elif self.seq_stage == 'CLOSE_GRIPPER':
            self.send_command(self.postures['grasp'], gripper_close=True)
            if self.seq_timer >= 20:
                self.seq_stage, self.seq_timer = 'LIFT', 0
                self.get_logger().info(f'Arm: gripper closed (current={self.grip_current:.2f} A). Lifting.')

        elif self.seq_stage == 'LIFT':
            self.send_command(self.postures['lift'], gripper_close=True)
            if self.seq_timer >= 25:
                self.seq_stage, self.seq_timer = 'CARRY', 0

        elif self.seq_stage == 'CARRY':
            self.send_command(self.POSTURE_HOME, gripper_close=True)
            if self.seq_timer >= 30:
                self.seq_stage = None
                self.is_busy = False
                self._pub_status('SUCCEEDED')
                self.get_logger().info('Arm: pick sequence complete, payload in carry/stow posture.')

    def send_command(self, joint_angles, gripper_close: bool):
        cmd = ArmCommand()
        q = [float(a) for a in joint_angles]
        if self.ARM_DOF == 3:
            q[3] = float(self.WRIST_FIXED)         # no wrist servo: the slot always carries the fixed mount angle
        cmd.joint_angles = q
        cmd.gripper_close = bool(gripper_close)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ArmManipulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
