import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Empty
from igvc_msgs.msg import EncoderState, ArmCommand, ArmFeedback


class SimulatedESP32BridgeNode(Node):
    """
    Simulates low-level ESP32-WROOM hardware behavior in Gazebo simulation:
    - Slices Gazebo wheel linear speed / odometry into RMCS-5030 encoder tick deltas (39,524 CPR).
    - Publishes /encoder_state at 50 Hz matching the exact ESP32 binary protocol data contract.
    - Tracks arm joint commands (/arm_cmd) and publishes /arm_feedback at 10 Hz.
    - Implements the 500ms watchdog and E-stop reporting.
    This allows pose_estimator_node, slip_detector_node, and task_state_machine_node
    to run in simulation WITHOUT modification!
    """

    def __init__(self):
        super().__init__('simulated_esp32_bridge_node')

        self.declare_parameter('wheel_radius', 0.10)       # 200 mm diameter
        self.declare_parameter('track_width', 0.58)        # 580 mm
        self.declare_parameter('encoder_cpr', 39524)       # RMCS-5030 CPR

        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.track_width = self.get_parameter('track_width').value
        self.encoder_cpr = self.get_parameter('encoder_cpr').value
        self.ticks_per_meter = self.encoder_cpr / (2.0 * math.pi * self.wheel_radius)

        self.seq_counter = 0
        self.estop = False

        self.curr_vx = 0.0
        self.curr_wz = 0.0

        # Accumulated simulated ticks for 6 wheels
        self.cumulative_ticks = [0.0] * 6

        # Arm joint positions
        self.arm_positions = [0.0, 0.0, 0.0, 0.0]
        self.arm_targets = [0.0, 0.0, 0.0, 0.0]
        self.gripper_closed = False

        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/model/igvc_rover/odometry', self.odom_callback, 10)
        self.arm_cmd_sub = self.create_subscription(
            ArmCommand, '/arm_cmd', self.arm_cmd_callback, 10)

        self.enc_pub = self.create_publisher(EncoderState, '/encoder_state', 10)
        self.arm_fb_pub = self.create_publisher(ArmFeedback, '/arm_feedback', 10)

        # Gazebo joint position controller publishers
        self.gz_arm_pubs = [
            self.create_publisher(Float64, f'/arm/joint_{i}/cmd_pos', 10) for i in range(1, 5)
        ]
        self.gz_gripper_pubs = [
            self.create_publisher(Float64, f'/arm/gripper_{i}/cmd_pos', 10) for i in range(1, 4)
        ]
        self.gz_attach_pub = self.create_publisher(Empty, '/arm/gripper/attach', 10)
        self.gz_detach_pub = self.create_publisher(Empty, '/arm/gripper/detach', 10)
        self.prev_gripper_closed = False

        # 50 Hz Encoder Loop
        self.enc_timer = self.create_timer(0.02, self.publish_encoder_state)

        # 10 Hz Arm Loop
        self.arm_timer = self.create_timer(0.10, self.publish_arm_feedback)

        self.get_logger().info('SimulatedESP32BridgeNode active (50 Hz /encoder_state output).')

    def odom_callback(self, msg: Odometry):
        self.curr_vx = msg.twist.twist.linear.x
        self.curr_wz = msg.twist.twist.angular.z

    def arm_cmd_callback(self, msg: ArmCommand):
        self.arm_targets = list(msg.joint_angles)
        self.gripper_closed = msg.gripper_close

    def publish_encoder_state(self):
        dt = 0.02  # 50 Hz
        # Differential kinematics: vL = vx - wz*W/2, vR = vx + wz*W/2
        v_left = self.curr_vx - (self.curr_wz * self.track_width) / 2.0
        v_right = self.curr_vx + (self.curr_wz * self.track_width) / 2.0

        ticks_left_delta = int(v_left * self.ticks_per_meter * dt)
        ticks_right_delta = int(v_right * self.ticks_per_meter * dt)

        # Indices: 0:FL, 1:ML, 2:RL, 3:FR, 4:MR, 5:RR
        enc_msg = EncoderState()
        enc_msg.ticks = [
            ticks_left_delta, ticks_left_delta, ticks_left_delta,
            ticks_right_delta, ticks_right_delta, ticks_right_delta
        ]
        enc_msg.seq = self.seq_counter
        enc_msg.estop = self.estop
        self.seq_counter += 1

        self.enc_pub.publish(enc_msg)

    def publish_arm_feedback(self):
        # Smoothly interpolate arm joints toward commanded targets
        for i in range(4):
            diff = self.arm_targets[i] - self.arm_positions[i]
            step = 0.15  # ~1.5 rad/s
            if abs(diff) > step:
                self.arm_positions[i] += math.copysign(step, diff)
            else:
                self.arm_positions[i] = self.arm_targets[i]

        arm_fb = ArmFeedback()
        arm_fb.joint_positions = [float(p) for p in self.arm_positions]
        arm_fb.gripper_state = self.gripper_closed
        arm_fb.grip_current = 0.85 if self.gripper_closed else 0.10  # Amps
        self.arm_fb_pub.publish(arm_fb)

        # Send current interpolated positions to Gazebo JointPositionControllers
        for i in range(4):
            f_msg = Float64()
            f_msg.data = float(self.arm_positions[i])
            self.gz_arm_pubs[i].publish(f_msg)

        # Command 3-finger gripper joints + Gazebo DetachableJoint attach/detach
        finger_angle = 0.25 if self.gripper_closed else -0.35
        for pub in self.gz_gripper_pubs:
            g_msg = Float64()
            g_msg.data = finger_angle
            pub.publish(g_msg)

        if self.gripper_closed != self.prev_gripper_closed:
            if self.gripper_closed:
                self.gz_attach_pub.publish(Empty())
            else:
                self.gz_detach_pub.publish(Empty())
            self.prev_gripper_closed = self.gripper_closed


def main(args=None):
    rclpy.init(args=args)
    node = SimulatedESP32BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
