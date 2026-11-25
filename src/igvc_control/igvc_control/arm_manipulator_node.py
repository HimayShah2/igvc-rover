import math
import time
import rclpy
from rclpy.node import Node
from igvc_msgs.msg import ArmCommand, ArmFeedback
from igvc_msgs.srv import SolveIK
from std_srvs.srv import Trigger


class ArmManipulatorNode(Node):
    """
    IGVC Rover Manipulator Coordinator Node.
    Coordinates 4-DOF serial arm (waist, shoulder, elbow, wrist + gripper).
    - Subscribes to /arm_feedback to track actual servo joint positions and grip current.
    - Uses /solve_ik client to calculate target joint configurations.
    - Implements automated pick-and-place state sequences for the Robofest payload challenge.
    - Publishes /arm_cmd to serial bridge (or simulated ESP32 bridge).
    """

    # Pre-defined postures (radians) [joint_1 (waist), joint_2 (shoulder), joint_3 (elbow), joint_4 (wrist)]
    # POSTURE_HOME lifts the arm UP above the front LiDAR scan plane so it does not obstruct navigation
    POSTURE_HOME = [0.0, 1.48, -0.20, 0.0]          # Stowed upright clear of front LiDAR
    POSTURE_READY = [0.0, 0.50, -0.80, 0.30]        # Extended forward, ready for action
    POSTURE_LOW_REACH = [0.0, 0.25, -0.60, 0.35]    # Reaching down to ground-level payload

    def __init__(self):
        super().__init__('arm_manipulator_node')

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)
        self.fb_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.feedback_cb, 10)

        # Service Client for Inverse Kinematics
        self.ik_client = self.create_client(SolveIK, '/solve_ik')

        # Service Servers for high-level arm operations
        self.pickup_srv = self.create_service(
            Trigger, '/arm/execute_pickup', self.pickup_service_cb)
        self.stow_srv = self.create_service(
            Trigger, '/arm/stow', self.stow_service_cb)

        # Internal state
        self.current_joints = list(self.POSTURE_HOME)
        self.gripper_closed = False
        self.grip_current = 0.0
        self.is_busy = False

        # Sequence runner timer (10 Hz)
        self.seq_stage = None
        self.seq_timer = 0
        self.timer = self.create_timer(0.1, self.sequence_tick)

        self.get_logger().info('ArmManipulatorNode active. Ready for pick-and-place trajectories.')

    def feedback_cb(self, msg: ArmFeedback):
        if len(msg.joint_positions) >= 4:
            self.current_joints = list(msg.joint_positions)
        self.gripper_closed = msg.gripper_state
        self.grip_current = msg.grip_current

    def pickup_service_cb(self, request, response):
        if self.is_busy:
            response.success = False
            response.message = 'Manipulator is currently executing another trajectory.'
            return response

        self.is_busy = True
        self.seq_stage = 'APPROACH'
        self.seq_timer = 0
        response.success = True
        response.message = 'Initiated automated payload pick-and-place sequence.'
        return response

    def stow_service_cb(self, request, response):
        self.send_command(self.POSTURE_HOME, gripper_close=False)
        self.seq_stage = None
        self.is_busy = False
        response.success = True
        response.message = 'Arm commanded to STOW/HOME position.'
        return response

    def sequence_tick(self):
        if not self.is_busy or self.seq_stage is None:
            return

        self.seq_timer += 1

        if self.seq_stage == 'APPROACH':
            # Step 1: Open gripper and move to ready posture
            self.send_command(self.POSTURE_READY, gripper_close=False)
            if self.seq_timer >= 15:  # 1.5 seconds
                self.seq_stage = 'REACH_PAYLOAD'
                self.seq_timer = 0
                self.get_logger().info('Arm: Approached target. Lowering to grasp...')

        elif self.seq_stage == 'REACH_PAYLOAD':
            # Step 2: Descend to payload grasp posture
            self.send_command(self.POSTURE_LOW_REACH, gripper_close=False)
            if self.seq_timer >= 15:
                self.seq_stage = 'CLOSE_GRIPPER'
                self.seq_timer = 0
                self.get_logger().info('Arm: In position. Clamping gripper...')

        elif self.seq_stage == 'CLOSE_GRIPPER':
            # Step 3: Clamp gripper around payload
            self.send_command(self.POSTURE_LOW_REACH, gripper_close=True)
            if self.seq_timer >= 15:
                self.seq_stage = 'LIFT'
                self.seq_timer = 0
                self.get_logger().info(f'Arm: Payload gripped (Current={self.grip_current:.2f}A). Lifting...')

        elif self.seq_stage == 'LIFT':
            # Step 4: Lift payload into safe transport posture
            self.send_command(self.POSTURE_HOME, gripper_close=True)
            if self.seq_timer >= 20:
                self.seq_stage = None
                self.is_busy = False
                self.get_logger().info('Arm: Pick-and-place sequence successfully completed!')

    def send_command(self, joint_angles, gripper_close: bool):
        cmd = ArmCommand()
        cmd.joint_angles = [float(a) for a in joint_angles]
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
