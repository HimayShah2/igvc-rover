import math
import rclpy
from rclpy.node import Node
from igvc_msgs.srv import SolveIK
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default


class ArmIKSolverNode(Node):
    """
    Closed-Form Inverse Kinematics for 4-DOF serial manipulator (the simulated arm). The real arm is planned as 3-DOF (no wrist,
    link lengths pending), so this solver does not match the real arm yet:
    Waist (yaw), Shoulder (pitch), Elbow (pitch), Wrist (pitch).
    Implements closed-form equations from Robofest 6.0 IGVC Report Section 7.6 & Appendix 5.6:

    theta1 = atan2(y_t, x_t)
    r_wrist = sqrt(x_t^2 + y_t^2) - L3 * cos(phi_t)
    z_prime_wrist = (z_t - h0) - L3 * sin(phi_t)
    D = (r_wrist^2 + z_prime_wrist^2 - L1^2 - L2^2) / (2 * L1 * L2)
    theta3 = atan2(-sqrt(1 - D^2), D)   (Elbow-down configuration)
    theta2 = atan2(z_prime_wrist, r_wrist) - atan2(L2 * sin(theta3), L1 + L2 * cos(theta3))
    theta4 = phi_t - theta2 - theta3
    """

    def __init__(self):
        super().__init__('arm_ik_solver_node')
        self.srv = self.create_service(SolveIK, '/solve_ik', self.solve_ik_callback)

        # Link lengths from report (meters)
        self.declare_parameter('link_1', geo('arm_upper_arm_length', 0.15))  # Upper arm: shoulder-to-elbow (guide 8.1)
        self.declare_parameter('link_2', geo('arm_forearm_length', 0.14))  # Forearm: elbow-to-wrist
        self.declare_parameter('link_3', geo('arm_wrist_to_grasp', 0.08))  # Wrist-to-grasp-centre
        self.declare_parameter('waist_height', round(geo('arm_waist_z', 0.04) + geo('arm_shoulder_z', 0.08), 9))  # h0: shoulder height above arm_base_link (0.04 + 0.08 in URDF)

        # 3 = the real arm (waist, shoulder, elbow + gripper servo, no wrist): the gripper is fixed on the forearm at wrist_fixed, so only
        # the grasp POSITION is solved and the pitch follows (phi in the request is a preference between the two elbow solutions)
        self.declare_parameter('arm_dof', int(geo('arm_dof', 3)))
        self.declare_parameter('wrist_fixed', geo('arm_wrist_fixed', -1.0472))
        self.dof = int(self.get_parameter('arm_dof').value)
        self.w0 = float(self.get_parameter('wrist_fixed').value)
        self.L1 = self.get_parameter('link_1').value
        self.L2 = self.get_parameter('link_2').value
        self.L3 = self.get_parameter('link_3').value
        self.h0 = self.get_parameter('waist_height').value
        # URDF joint limits (rad): [waist, shoulder, elbow, wrist]
        self.joint_min = [geo('arm_waist_min', -1.57), geo('arm_shoulder_min', -0.78), geo('arm_elbow_min', -2.09), geo('arm_wrist_min', -1.57)]
        self.joint_max = [geo('arm_waist_max', 1.57), geo('arm_shoulder_max', 1.57), geo('arm_elbow_max', 0.52), geo('arm_wrist_max', 1.57)]

        self.get_logger().info(
            f'ArmIKSolverNode service ready (L1={self.L1}m, L2={self.L2}m, L3={self.L3}m, h0={self.h0}m).'
        )

    def _solve_3dof(self, x, y, z, phi, response):
        q, msg = solve_3dof(x, y, z, phi, self.L1, self.L2, self.L3, self.h0, self.w0, self.joint_min, self.joint_max)
        response.success = q is not None
        if q is not None:
            response.joint_angles = [float(v) for v in q]
        response.message = msg
        return response

    def solve_ik_callback(self, request, response):
        x_t = float(request.x)
        y_t = float(request.y)
        z_t = float(request.z)
        phi_t = float(request.phi)
        if self.dof == 3:
            return self._solve_3dof(x_t, y_t, z_t, phi_t, response)

        # 1. Waist yaw angle
        theta1 = math.atan2(y_t, x_t)

        # 2. Planar projection in arm plane (Appendix 5.6)
        r_target = math.hypot(x_t, y_t)
        r_wrist = r_target - self.L3 * math.cos(phi_t)
        z_prime_wrist = (z_t - self.h0) - self.L3 * math.sin(phi_t)

        d_sq = r_wrist * r_wrist + z_prime_wrist * z_prime_wrist
        numerator = d_sq - self.L1 * self.L1 - self.L2 * self.L2
        denominator = 2.0 * self.L1 * self.L2

        if abs(denominator) < 1e-6:
            response.success = False
            response.message = 'Degenerate arm link configuration'
            return response

        D = numerator / denominator

        # Check reachability (|D| <= 1)
        if abs(D) > 1.0:
            response.success = False
            max_reach = self.L1 + self.L2 + self.L3
            response.message = (
                f'Target pose out of reach (|D|={abs(D):.3f} > 1.0). '
                f'Max reach: {max_reach:.3f}m, requested wrist dist: {math.sqrt(d_sq):.3f}m'
            )
            return response

        # 3. Elbow angle (fixed elbow-down configuration as specified in Section 7.6)
        # theta3 = atan2(-sqrt(1 - D^2), D)
        sin_theta3 = -math.sqrt(max(0.0, 1.0 - D * D))
        theta3 = math.atan2(sin_theta3, D)

        # 4. Shoulder angle
        alpha = math.atan2(z_prime_wrist, r_wrist)
        beta = math.atan2(self.L2 * sin_theta3, self.L1 + self.L2 * D)
        theta2 = alpha - beta

        # 5. Wrist angle
        theta4 = phi_t - theta2 - theta3

        # Joint angle sanity limits (-pi to +pi)
        theta1 = math.atan2(math.sin(theta1), math.cos(theta1))
        theta2 = math.atan2(math.sin(theta2), math.cos(theta2))
        theta3 = math.atan2(math.sin(theta3), math.cos(theta3))
        theta4 = math.atan2(math.sin(theta4), math.cos(theta4))

        joints = [float(theta1), float(theta2), float(theta3), float(theta4)]
        for i, q in enumerate(joints):
            if not (self.joint_min[i] - 1e-3 <= q <= self.joint_max[i] + 1e-3):
                response.success = False
                response.message = (
                    f'Joint {i + 1} angle {q:.3f} rad outside URDF limits '
                    f'[{self.joint_min[i]:.2f}, {self.joint_max[i]:.2f}]'
                )
                return response

        response.success = True
        response.joint_angles = joints
        response.message = (
            f'IK solved: j1={math.degrees(theta1):.1f}°, j2={math.degrees(theta2):.1f}°, '
            f'j3={math.degrees(theta3):.1f}°, j4={math.degrees(theta4):.1f}°'
        )
        return response


def solve_3dof(x, y, z, phi, L1, L2, L3, h0, w0, jmin, jmax):
    """3-DOF arm (no wrist servo; gripper fixed at w0 on the forearm): forearm + gripper = one rigid link from the elbow to the grasp
    centre. Returns (joints [q1, q2, q3, w0], message) or (None, reason). Of the two elbow solutions inside the limits, the one whose
    pitch q2 + q3 + w0 is closest to phi. Same maths as igvc_planning.grasp_plan.ik_solve(dof=3)."""
    q1 = math.atan2(y, x)
    ex, ey = L2 + L3 * math.cos(w0), L3 * math.sin(w0)
    le, de = math.hypot(ex, ey), math.atan2(ey, ex)
    r, zz = math.hypot(x, y), z - h0
    D = (r * r + zz * zz - L1 * L1 - le * le) / (2.0 * L1 * le)
    if abs(D) > 1.0:
        return None, f'Target out of reach for the 3-DOF arm (|D|={abs(D):.3f} > 1, reach {L1 + le:.3f} m, asked {math.hypot(r, zz):.3f} m)'
    best, why = None, 'both elbow solutions outside the joint limits'
    for sgn in (-1.0, 1.0):
        s3 = sgn * math.sqrt(max(0.0, 1.0 - D * D))
        q2 = math.atan2(zz, r) - math.atan2(le * s3, L1 + le * D)
        q3 = math.atan2(s3, D) - de
        q = [math.atan2(math.sin(v), math.cos(v)) for v in (q1, q2, q3)] + [w0]
        if any(not (jmin[i] - 1e-3 <= q[i] <= jmax[i] + 1e-3) for i in range(3)):
            continue
        err = abs(math.atan2(math.sin(q[1] + q[2] + w0 - phi), math.cos(q[1] + q[2] + w0 - phi)))
        if best is None or err < best[0]:
            best = (err, q)
    if best is None:
        return None, why
    q = best[1]
    return q, (f'IK solved (3-DOF): j1={math.degrees(q[0]):.1f}°, j2={math.degrees(q[1]):.1f}°, j3={math.degrees(q[2]):.1f}°, '
               f'fixed gripper {math.degrees(w0):.1f}°, pitch {math.degrees(q[1] + q[2] + w0):.1f}° (asked {math.degrees(phi):.1f}°)')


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
