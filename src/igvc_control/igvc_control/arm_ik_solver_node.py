import math
import rclpy
from rclpy.node import Node
from igvc_msgs.srv import SolveIK


class ArmIKSolverNode(Node):
    """
    Closed-Form Inverse Kinematics for 4-DOF serial manipulator:
    Waist (yaw), Shoulder (pitch), Elbow (pitch), Wrist (pitch).
    Solves for target (x, y, z, phi) relative to arm_base_link.
    """

    def __init__(self):
        super().__init__('arm_ik_solver_node')
        self.srv = self.create_service(SolveIK, '/solve_ik', self.solve_ik_callback)

        # Link lengths (meters)
        self.L1 = 0.12  # Shoulder link
        self.L2 = 0.15  # Upper arm link
        self.L3 = 0.10  # Forearm / wrist to gripper

        self.get_logger().info('ArmIKSolverNode service ready at /solve_ik.')

    def solve_ik_callback(self, request, response):
        x = request.x
        y = request.y
        z = request.z
        phi = request.phi

        # 1. Waist Yaw
        theta1 = math.atan2(y, x)

        # 2. Planar projection in arm plane
        r = math.hypot(x, y)
        rw = r - self.L3 * math.cos(phi)
        zw = z - self.L3 * math.sin(phi)

        d_sq = rw * rw + zw * zw
        cos_theta3 = (d_sq - self.L1 * self.L1 - self.L2 * self.L2) / (2.0 * self.L1 * self.L2)

        if abs(cos_theta3) > 1.0:
            response.success = False
            response.message = 'Target pose out of reach'
            return response

        # Elbow down solution
        sin_theta3 = -math.sqrt(1.0 - cos_theta3 * cos_theta3)
        theta3 = math.atan2(sin_theta3, cos_theta3)

        # Shoulder angle
        alpha = math.atan2(zw, rw)
        beta = math.atan2(self.L2 * sin_theta3, self.L1 + self.L2 * cos_theta3)
        theta2 = alpha - beta

        # Wrist angle
        theta4 = phi - theta2 - theta3

        response.success = True
        response.joint_angles = [float(theta1), float(theta2), float(theta3), float(theta4)]
        response.message = 'IK solution found'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ArmIKSolverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
