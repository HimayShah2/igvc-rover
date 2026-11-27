"""Camera ground-speed node: phase correlation of consecutive bird's-eye floor frames -> /vo_speed.

/vo_speed (geometry_msgs/Vector3Stamped): x = forward m/s, y = lateral m/s (+ = rover moves left), z = quality 0..1
(0 = no texture / no reference: consumers must ignore the sample). header.stamp = the middle of the two frames' interval
(the value is the mean speed over it), so a consumer can compare it with its own estimate at that time.

The bird's-eye window must lie fully inside the camera view and must not contain any part of the rover (the gripper is
visible at the bottom of the simulated image for x < 0.92 m): a static object in the window pulls the measured shift toward
zero. /imu/data yaw (interpolated to the image stamp) is used to de-rotate the reference frame in turns.
"""
import bisect
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu

import cv2
from igvc_perception.ground_speed import GroundSpeed
from igvc_perception.lane_geometry import GroundProjector


class VisualOdometryNode(Node):
    def __init__(self):
        super().__init__('visual_odometry_node')
        # window on the floor (base frame, m): x 0.95-2.2, y +-0.5 is inside the view at every column and clear of the arm.
        # Tuned on recorded Gazebo frames (scale within +-1 % on straights and arcs, tools/validation/robust/vo_probe.py)
        self.declare_parameter('x_min', 0.95)
        self.declare_parameter('x_max', 2.2)
        self.declare_parameter('y_half', 0.5)
        self.declare_parameter('res', 0.01)
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('enabled', True)           # run-time switch (camera dropout tests, or to turn the camera term off)
        res = float(self.get_parameter('res').value)
        self.proj = None
        self.gs = GroundSpeed(res=res)
        self.res = res
        self.yaws = []              # (stamp s, unwrapped yaw) from /imu/data, for de-rotation in turns
        self.create_subscription(Image, '/camera/image_raw', self.image_cb, qos_profile_sensor_data)
        if bool(self.get_parameter('use_imu_yaw').value):
            self.create_subscription(Imu, '/imu/data', self.imu_cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(Vector3Stamped, '/vo_speed', 10)
        self.get_logger().info('VisualOdometryNode running (phase correlation on the floor plane).')

    def imu_cb(self, msg):
        q = msg.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.yaws:
            if t <= self.yaws[-1][0]:
                return
            yaw = self.yaws[-1][1] + math.atan2(math.sin(yaw - self.yaws[-1][1]), math.cos(yaw - self.yaws[-1][1]))
        self.yaws.append((t, yaw))
        if len(self.yaws) > 400:
            del self.yaws[:100]

    def yaw_at(self, t):
        """IMU yaw interpolated to time t, or None when t is not covered (no IMU, or stamps more than 0.1 s apart)."""
        if len(self.yaws) < 2:
            return None
        ts = [a for a, _ in self.yaws]
        i = bisect.bisect_left(ts, t)
        if i == 0 or i >= len(ts):
            if i >= len(ts) and t - ts[-1] < 0.05:
                return self.yaws[-1][1]
            return None
        (t0, y0), (t1, y1) = self.yaws[i - 1], self.yaws[i]
        if t1 - t0 > 0.1:
            return None
        return y0 + (y1 - y0) * (t - t0) / (t1 - t0)

    def image_cb(self, msg):
        if msg.encoding not in ('rgb8', 'bgr8'):
            return
        if not self.get_parameter('enabled').value:
            self.gs.reset()
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        if self.proj is None or (self.proj.w, self.proj.h) != (msg.width, msg.height):
            self.proj = GroundProjector(width=msg.width, height=msg.height)
            self.proj.make_bev(x_min=self.get_parameter('x_min').value, x_max=self.get_parameter('x_max').value,
                               y_half=self.get_parameter('y_half').value, res=self.res)
            b = self.proj.bev
            self.gs.set_geometry(b['xs'][0], b['ys'][0], b['valid'])
            if not b['valid'].all():
                self.get_logger().warn(f"/vo_speed: {100.0 * (1.0 - b['valid'].mean()):.0f} % of the floor window is outside "
                                       'the camera view; narrow x_min / y_half')
            self.gs.reset()
        gray = cv2.cvtColor(self.proj.to_bev(img), cv2.COLOR_RGB2GRAY if msg.encoding == 'rgb8' else cv2.COLOR_BGR2GRAY)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        out = self.gs.update(gray, t, self.yaw_at(t))
        if out is None:
            return
        m = Vector3Stamped()
        m.header = msg.header
        # the value is the mean speed between the reference frame and this one: stamp it at the middle of that interval
        mid = t - 0.5 * self.gs.last_gap
        m.header.stamp.sec = int(math.floor(mid))
        m.header.stamp.nanosec = int((mid - math.floor(mid)) * 1e9) % 1000000000
        m.vector.x, m.vector.y, m.vector.z = float(out[0]), float(out[1]), float(out[2])
        self.pub.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = VisualOdometryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
