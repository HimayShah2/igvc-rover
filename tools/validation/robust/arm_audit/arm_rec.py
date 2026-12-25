#!/usr/bin/env python3
"""Arm audit recorder: arm_rec.py OUTDIR. Writes OUTDIR/arm_rec.csv (sim time) with /arm_cmd, /arm_feedback, /payload_target,
/planner_pause, /cmd_vel and the gripper_link pose in base_link (TF), and OUTDIR/cam/*.png (top camera, 2 frames/s, first 600 frames).
Read-only: publishes nothing. Stop with SIGINT."""
import csv, math, os, sys
import numpy as np, cv2, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PointStamped, Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from igvc_msgs.msg import ArmCommand, ArmFeedback
import tf2_ros

OUT = sys.argv[1]
os.makedirs(os.path.join(OUT, 'cam'), exist_ok=True)


class Rec(Node):
    def __init__(self):
        super().__init__('arm_audit_rec', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.f = open(os.path.join(OUT, 'arm_rec.csv'), 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t', 'topic', 'a', 'b', 'c', 'd', 'e', 'f', 'g', 'h'])
        self.tfb = tf2_ros.Buffer(); self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.last_img = -1.0; self.nimg = 0
        self.create_subscription(ArmCommand, '/arm_cmd', lambda m: self.row('arm_cmd', *m.joint_angles, int(m.gripper_close)), 10)
        self.create_subscription(ArmFeedback, '/arm_feedback', lambda m: self.row('arm_fb', *m.joint_positions, int(m.gripper_state),
                                 m.gripper_position, m.grip_current, int(m.moving)), 10)
        self.create_subscription(PointStamped, '/payload_target', lambda m: self.row('payload', m.point.x, m.point.y, m.point.z, m.header.frame_id), 10)
        self.create_subscription(Bool, '/planner_pause', lambda m: self.row('pause', int(m.data)), 10)
        self.create_subscription(Twist, '/cmd_vel', lambda m: self.row('cmd_vel', m.linear.x, m.angular.z), 10)
        self.create_subscription(Image, '/camera/image_raw', self.img, qos_profile_sensor_data)
        self.create_timer(0.1, self.tf)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def row(self, topic, *v):
        self.w.writerow([f'{self.now():.3f}', topic] + [f'{x:.4f}' if isinstance(x, float) else x for x in v])

    def tf(self):
        try:
            t = self.tfb.lookup_transform('base_link', 'gripper_link', rclpy.time.Time()).transform.translation
            self.row('grip_tf', t.x, t.y, t.z)
        except Exception:
            pass

    def img(self, m):
        t = self.now()
        if t - self.last_img < 0.5 or self.nimg >= 600:
            return
        self.last_img = t; self.nimg += 1
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        cv2.imwrite(os.path.join(OUT, 'cam', f'{t:08.2f}.png'), a[:, :, ::-1] if m.encoding == 'rgb8' else a)


def main():
    rclpy.init(); n = Rec()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.f.close(); n.destroy_node(); rclpy.try_shutdown()


if __name__ == '__main__':
    main()
