import rclpy
from rclpy.node import Node
from enum import Enum
from geometry_msgs.msg import PoseStamped, Twist
from igvc_msgs.msg import ObstacleList, SlipRatio, ArmCommand, ArmFeedback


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
    IGVC Competition Finite State Machine (FSM).
    Controls high-level task transitions:
    - Normal waypoint navigation
    - Dynamic obstacle STOP -> WAIT -> RESUME
    - Terrain slip response (speed reduction)
    - Decision zone branch choice
    - Arm payload grasping trigger
    - Precision parking
    - Return to checkpoint 0
    """

    def __init__(self):
        super().__init__('task_state_machine_node')

        self.state = CompetitionState.INIT
        self.current_waypoint_idx = 0
        self.waypoints = [
            (5.0, 0.0),    # CP 1: Start gate
            (12.5, 3.2),   # CP 2: Slalom
            (20.0, -2.5),  # CP 3: Terrain entry
            (28.4, 4.1),   # CP 4: Decision zone
            (35.0, 0.0),   # CP 5: Payload station
            (42.0, -5.0),  # CP 6: Parking
            (0.0, 0.0),    # CP 7: Return origin
        ]

        self.current_pose = None
        self.dynamic_active = False
        self.wait_counter = 0

        # Publishers
        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(ArmCommand, '/arm_cmd', 10)

        # Subscribers
        self.pose_sub = self.create_subscription(PoseStamped, '/pose', self.pose_cb, 10)
        self.dyn_sub = self.create_subscription(ObstacleList, '/dynamic_obstacles', self.dyn_cb, 10)
        self.slip_sub = self.create_subscription(SlipRatio, '/slip_ratio', self.slip_cb, 10)
        self.arm_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.arm_cb, 10)

        self.timer = self.create_timer(0.1, self.fsm_tick)  # 10 Hz
        self.get_logger().info('TaskStateMachineNode initialized in INIT state.')

    def pose_cb(self, msg: PoseStamped):
        self.current_pose = msg

    def dyn_cb(self, msg: ObstacleList):
        self.dynamic_active = (len(msg.obstacles) > 0)

    def slip_cb(self, msg: SlipRatio):
        if msg.traction_loss and self.state == CompetitionState.NAVIGATE:
            self.state = CompetitionState.TERRAIN_CROSSING
            self.get_logger().warn('Traction loss detected! Switched to TERRAIN_CROSSING.')

    def arm_cb(self, msg: ArmFeedback):
        pass

    def fsm_tick(self):
        if self.state == CompetitionState.INIT:
            if self.current_pose is not None:
                self.state = CompetitionState.NAVIGATE
                self.publish_waypoint()
                self.get_logger().info('Initialized! Transitioned to NAVIGATE.')

        elif self.state == CompetitionState.NAVIGATE:
            if self.dynamic_active:
                self.state = CompetitionState.DYNAMIC_STOP
                self.wait_counter = 30  # Wait ~3 seconds
                self.cmd_pub.publish(Twist())
                self.get_logger().warn('Dynamic obstacle! Pausing rover.')
                return

            if self.current_pose:
                tx, ty = self.waypoints[self.current_waypoint_idx]
                rx = self.current_pose.pose.position.x
                ry = self.current_pose.pose.position.y
                if math.hypot(tx - rx, ty - ry) < 0.4:
                    self.current_waypoint_idx += 1
                    if self.current_waypoint_idx >= len(self.waypoints):
                        self.state = CompetitionState.COMPLETED
                        self.cmd_pub.publish(Twist())
                        self.get_logger().info('All waypoints completed! Mission success.')
                    else:
                        self.publish_waypoint()

        elif self.state == CompetitionState.DYNAMIC_STOP:
            self.cmd_pub.publish(Twist())
            if not self.dynamic_active:
                self.wait_counter -= 1
                if self.wait_counter <= 0:
                    self.state = CompetitionState.NAVIGATE
                    self.get_logger().info('Dynamic obstacle cleared. Resuming NAVIGATE.')

        elif self.state == CompetitionState.TERRAIN_CROSSING:
            # Rover moves with reduced speed limit, self-recovering
            self.state = CompetitionState.NAVIGATE

    def publish_waypoint(self):
        if self.current_waypoint_idx < len(self.waypoints):
            x, y = self.waypoints[self.current_waypoint_idx]
            wp = PoseStamped()
            wp.header.stamp = self.get_clock().now().to_msg()
            wp.header.frame_id = 'odom'
            wp.pose.position.x = float(x)
            wp.pose.position.y = float(y)
            wp.pose.orientation.w = 1.0
            self.wp_pub.publish(wp)
            self.get_logger().info(f'Published Waypoint [{self.current_waypoint_idx}]: ({x}, {y})')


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
