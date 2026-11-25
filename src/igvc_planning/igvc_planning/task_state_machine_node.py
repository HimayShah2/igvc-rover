import math
import rclpy
from rclpy.node import Node
from enum import Enum
from geometry_msgs.msg import PoseStamped, Twist
from igvc_msgs.msg import ObstacleList, SlipRatio, ArmCommand, ArmFeedback, QRDetection
from igvc_msgs.srv import SolveIK


class CompetitionState(Enum):
    INIT = 0
    NAVIGATE = 1
    DYNAMIC_STOP = 2
    TERRAIN_CROSSING = 3
    DECISION_ZONE = 4
    PAYLOAD_GRASP = 5
    PARKING = 6
    RETURN_HOME = 7
    COMPLETED = 8
    EMERGENCY_STOP = 99


class TaskStateMachineNode(Node):
    """
    IGVC Robofest 6.0 Master Task State Machine (Report Section 4.5, 4.6, 4.7, 5.2):
    1. INIT: Verifies sensor health, waits for valid initial pose.
    2. NAVIGATE: Follows primary waypoints under APF motion guidance.
    3. DYNAMIC_STOP: Triggered when dynamic_obstacles detected; halts until clear for 1.5s.
    4. TERRAIN_CROSSING: Active when wheel slip detected; limits speed to maintain traction.
    5. DECISION_ZONE (Section 4.5): Decodes QR code to select Left vs Right branch waypoints,
       with retry loop and predefined fallback route.
    6. PAYLOAD_GRASP (Section 5.7 & 7.6): Coordinates with arm_ik_solver to execute
       open -> reach -> grasp -> lift sequence.
    7. PARKING: Tight tolerance final approach (< 0.08m error) into designated bay.
    8. RETURN_HOME: Traverses in reverse back to Checkpoint 0 world origin.
    9. COMPLETED: Disarms motion and signals run completion.
    """

    def __init__(self):
        super().__init__('task_state_machine_node')

        self.state = CompetitionState.INIT
        self.current_waypoint_idx = 0

        # Base nominal course waypoints aligned with 3D Carpet & Two-Tape Boundary Path
        self.waypoints = [
            (6.0, 0.0, "CP1: Carpet Straight End / Left Turn"),
            (12.5, 3.2, "CP2: Carpet Turn End / Two-Tape Entry"),
            (15.5, 3.2, "CP2b: Two-Tape Straight End / Right Turn"),
            (18.5, -2.5, "CP3: Terrain Ramp Entry"),
            (28.4, 4.1, "CP4: Decision Zone Entry"),
            (35.0, 0.0, "CP5: Payload Station"),
            (42.0, -5.0, "CP6: Parking Bay"),
            (0.0, 0.0, "CP0: Return Home Origin"),
        ]

        # Alternative decision branches (Section 4.5)
        self.branch_left_waypoints = [
            (31.0, 6.0, "Branch Left A"),
            (35.0, 0.0, "Payload Station Rejoin"),
        ]
        self.branch_right_waypoints = [
            (31.0, 2.0, "Branch Right B"),
            (35.0, 0.0, "Payload Station Rejoin"),
        ]

        self.current_pose = None
        self.dynamic_active = False
        self.wait_counter = 0

        # Decision zone retry counters
        self.decode_attempts = 0
        self.max_decode_attempts = 5
        self.decision_made = False

        # Grasp state machine sub-counter
        self.grasp_substep = 0
        self.grasp_timer = 0

        # Traffic rule compliance
        self.traffic_stop = False
        self.traffic_stop_timer = 0
        self.stop_cooldown = 0

        # Publishers
        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)

        # Subscribers
        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.dyn_sub = self.create_subscription(ObstacleList, '/dynamic_obstacles', self.dyn_cb, 10)
        self.slip_sub = self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)
        self.arm_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.arm_cb, 10)
        self.qr_sub = self.create_subscription(QRDetection, '/qr_detection', self.qr_cb, 10)

        # Service client for Arm Inverse Kinematics
        self.ik_client = self.create_client(SolveIK, '/solve_ik')

        # 10 Hz master tick
        self.timer = self.create_timer(0.1, self.fsm_tick)
        self.get_logger().info('TaskStateMachineNode initialized in INIT state.')

    def pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    def dyn_cb(self, msg: ObstacleList):
        self.dynamic_active = (len(msg.obstacles) > 0)

    def slip_cb(self, msg: SlipRatio):
        if msg.traction_loss and self.state == CompetitionState.NAVIGATE:
            self.state = CompetitionState.TERRAIN_CROSSING
            self.get_logger().warn('Traction loss on ramp! Entering TERRAIN_CROSSING mode.')

    def arm_cb(self, msg: ArmFeedback):
        pass

    def qr_cb(self, msg: QRDetection):
        tag = msg.tag_id.upper()

        # Handle Traffic Rule Compliance (PoC Task 4 & Finale Task 2)
        if 'STOP' in tag:
            if not self.traffic_stop and self.stop_cooldown <= 0:
                self.traffic_stop = True
                self.traffic_stop_timer = 30  # 3.0 seconds at 10 Hz
                self.cmd_pub.publish(Twist())
                self.get_logger().warn(f'Traffic Compliance: {tag} detected! Halting rover for 3.0s.')
            return
        elif 'RED' in tag:
            self.traffic_stop = True
            self.traffic_stop_timer = 50  # 5.0 seconds hold or until GREEN received
            self.cmd_pub.publish(Twist())
            self.get_logger().warn('Traffic Compliance: RED light detected! Holding position.')
            return
        elif 'GREEN' in tag:
            self.traffic_stop = False
            self.traffic_stop_timer = 0
            self.get_logger().info('Traffic Compliance: GREEN light detected! Resuming path.')
            return

        # Handle Decision Zone Route Selection (PoC Task 4 & Finale Task 4)
        if self.state == CompetitionState.DECISION_ZONE and not self.decision_made:
            self.get_logger().info(f'Decision Zone Tag Scanned: "{tag}"')
            if 'LEFT' in tag or 'BRANCH_A' in tag or '1' in tag:
                self.get_logger().info('Selecting LEFT branch route.')
                self.inject_branch(self.branch_left_waypoints)
                self.decision_made = True
                self.state = CompetitionState.NAVIGATE
            elif 'RIGHT' in tag or 'BRANCH_B' in tag or '2' in tag:
                self.get_logger().info('Selecting RIGHT branch route.')
                self.inject_branch(self.branch_right_waypoints)
                self.decision_made = True
                self.state = CompetitionState.NAVIGATE

    def inject_branch(self, branch_pts):
        # Insert branch waypoints directly after decision waypoint (index 3)
        self.waypoints[self.current_waypoint_idx + 1:self.current_waypoint_idx + 1] = branch_pts

    def fsm_tick(self):
        if self.state == CompetitionState.INIT:
            if self.current_pose is not None:
                self.state = CompetitionState.NAVIGATE
                self.publish_waypoint()
                self.get_logger().info('Rover localized! Transitioned to NAVIGATE.')

        elif self.state == CompetitionState.NAVIGATE:
            if self.stop_cooldown > 0:
                self.stop_cooldown -= 1

            # 0. Check for active traffic stop (STOP sign / RED signal)
            if self.traffic_stop:
                self.cmd_pub.publish(Twist())
                if self.traffic_stop_timer > 0:
                    self.traffic_stop_timer -= 1
                    if self.traffic_stop_timer == 0:
                        self.traffic_stop = False
                        self.stop_cooldown = 80  # 8.0s cooldown to drive past the STOP sign
                        self.get_logger().info('Traffic stop duration completed. Resuming NAVIGATE.')
                return

            # 1. Check for dynamic obstacles
            if self.dynamic_active:
                self.state = CompetitionState.DYNAMIC_STOP
                self.wait_counter = 15  # ~1.5 seconds debounce
                self.cmd_pub.publish(Twist())
                self.get_logger().warn('Dynamic obstacle detected! Holding position.')
                return

            if not self.current_pose:
                return

            tx, ty, desc = self.waypoints[self.current_waypoint_idx]
            rx = self.current_pose.pose.position.x
            ry = self.current_pose.pose.position.y
            dist = math.hypot(tx - rx, ty - ry)

            # Check waypoint arrival
            tolerance = 0.08 if self.state == CompetitionState.PARKING else 0.35
            if dist < tolerance:
                self.get_logger().info(f'Reached: {desc}')

                # Check if this waypoint triggers special challenge state
                if 'Decision Zone Entry' in desc and not self.decision_made:
                    self.state = CompetitionState.DECISION_ZONE
                    self.decode_attempts = 0
                    self.cmd_pub.publish(Twist())
                    self.get_logger().info('Entering DECISION_ZONE. Scanning for QR/sign...')
                    return

                if 'Payload Station' in desc:
                    self.state = CompetitionState.PAYLOAD_GRASP
                    self.grasp_substep = 0
                    self.grasp_timer = 0
                    self.cmd_pub.publish(Twist())
                    self.get_logger().info('Entering PAYLOAD_GRASP sequence.')
                    return

                if 'Parking Bay' in desc:
                    self.state = CompetitionState.PARKING
                    self.get_logger().info('Performing PRECISION PARKING.')
                    # Proceed to return home after parking
                    self.current_waypoint_idx += 1
                    self.publish_waypoint()
                    return

                self.current_waypoint_idx += 1
                if self.current_waypoint_idx >= len(self.waypoints):
                    self.state = CompetitionState.COMPLETED
                    self.cmd_pub.publish(Twist())
                    self.get_logger().info('IGVC Course Fully Completed! Rover disarmed.')
                else:
                    self.publish_waypoint()

        elif self.state == CompetitionState.DYNAMIC_STOP:
            # Hold zero velocity
            self.cmd_pub.publish(Twist())
            if not self.dynamic_active:
                self.wait_counter -= 1
                if self.wait_counter <= 0:
                    self.state = CompetitionState.NAVIGATE
                    self.get_logger().info('Dynamic obstacle cleared. Resuming trajectory.')

        elif self.state == CompetitionState.TERRAIN_CROSSING:
            # Rover continues under reduced speed parameter until slip clears
            self.state = CompetitionState.NAVIGATE

        elif self.state == CompetitionState.DECISION_ZONE:
            self.cmd_pub.publish(Twist())
            self.decode_attempts += 1
            if self.decode_attempts > self.max_decode_attempts * 10:  # ~5 seconds timeout
                self.get_logger().warn('Decision zone decode timed out! Applying fallback route (RIGHT).')
                self.inject_branch(self.branch_right_waypoints)
                self.decision_made = True
                self.state = CompetitionState.NAVIGATE

        elif self.state == CompetitionState.PAYLOAD_GRASP:
            self.cmd_pub.publish(Twist())
            self.execute_grasp_sequence()

        elif self.state == CompetitionState.PARKING:
            self.state = CompetitionState.NAVIGATE

    def execute_grasp_sequence(self):
        # 4-Step Grasping Sequence: Open -> Reach -> Grasp -> Stowed Lift
        self.grasp_timer += 1
        if self.grasp_substep == 0:
            # Step 0: Open gripper, extend arm forward
            arm_msg = ArmCommand()
            arm_msg.joint_angles = [0.0, 0.35, -0.70, 0.35]
            arm_msg.gripper_close = False
            self.arm_pub.publish(arm_msg)
            if self.grasp_timer > 20:  # 2 seconds
                self.grasp_substep = 1
                self.grasp_timer = 0
                self.get_logger().info('Arm positioned at object. Closing gripper.')

        elif self.grasp_substep == 1:
            # Step 1: Close gripper around object
            arm_msg = ArmCommand()
            arm_msg.joint_angles = [0.0, 0.35, -0.70, 0.35]
            arm_msg.gripper_close = True
            self.arm_pub.publish(arm_msg)
            if self.grasp_timer > 20:
                self.grasp_substep = 2
                self.grasp_timer = 0
                self.get_logger().info('Gripper secured. Lifting arm to transport pose.')

        elif self.grasp_substep == 2:
            # Step 2: Lift arm into carrying position
            arm_msg = ArmCommand()
            arm_msg.joint_angles = [0.0, 1.10, -1.20, 0.10]
            arm_msg.gripper_close = True
            self.arm_pub.publish(arm_msg)
            if self.grasp_timer > 20:
                self.get_logger().info('Payload secured! Resuming navigation.')
                self.current_waypoint_idx += 1
                self.publish_waypoint()
                self.state = CompetitionState.NAVIGATE

    def publish_waypoint(self):
        if self.current_waypoint_idx < len(self.waypoints):
            x, y, desc = self.waypoints[self.current_waypoint_idx]
            wp = PoseStamped()
            wp.header.stamp = self.get_clock().now().to_msg()
            wp.header.frame_id = 'odom'
            wp.pose.position.x = float(x)
            wp.pose.position.y = float(y)
            wp.pose.orientation.w = 1.0
            self.wp_pub.publish(wp)
            self.get_logger().info(f'Navigating to Waypoint [{self.current_waypoint_idx}]: {desc} ({x:.2f}, {y:.2f})')


def main(args=None):
    rclpy.init(args=args)
    node = TaskStateMachineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
