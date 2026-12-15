"""zone_edge_node: bottom-camera detector of the NAV STOP / PARK box edge (optional, launch arg zone_detect, default off).

Subscribes /camera_down/image_raw and /zone_edge_arm (Bool from task_state_machine_node: true only within ~3 m of a NAV STOP / PARK waypoint),
publishes /zone_edge (geometry_msgs/PointStamped, frame base_link: x = ground distance ahead of base_link of the edge, y = 0) when the edge is seen.
NEEDS OWNER OK: /zone_edge and /zone_edge_arm are new topics (not in CLAUDE.md section 3). Service ~/learn_colour (std_srvs/Trigger): put the marker
in view, call it, and the colour range is learned from this frame (it is also logged: copy it into zone_hsv_low / zone_hsv_high).
"""
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

try:
    import cv2
    import numpy as np
    from igvc_perception.zone_edge import ZoneEdgeDetector, learn_hsv_range
except ImportError:  # pragma: no cover
    cv2 = None
from igvc_description.geometry import geo


class ZoneEdgeNode(Node):
    def __init__(self):
        super().__init__('zone_edge_node')
        self.declare_parameter('image_topic', '/camera_down/image_raw')
        self.declare_parameter('zone_hsv_low', [0])     # empty / one value = contrast-only mode; else [h, s, v] (OpenCV 0-179, 0-255, 0-255)
        self.declare_parameter('zone_hsv_high', [0])
        self.declare_parameter('zone_row_fraction', 0.55)
        self.declare_parameter('zone_min_rows', 3)
        self.declare_parameter('zone_contrast_lab', 28.0)
        self.declare_parameter('zone_frame_stride', 2)
        self.declare_parameter('always_armed', False)   # true = detect the whole mission (pose_fix_node edge fixes); /zone_edge_arm is then ignored
        lo = list(self.get_parameter('zone_hsv_low').value)
        hi = list(self.get_parameter('zone_hsv_high').value)
        use_hsv = len(lo) == 3 and len(hi) == 3
        self.det = ZoneEdgeDetector(
            lo if use_hsv else None, hi if use_hsv else None,
            float(self.get_parameter('zone_row_fraction').value), int(self.get_parameter('zone_min_rows').value),
            float(self.get_parameter('zone_contrast_lab').value),
            hfov_rad=geo('camera_down_hfov', 1.4), cam_x=geo('camera_down_x', 0.40), cam_z=geo('camera_down_z', 0.30), pitch_rad=geo('camera_down_pitch', 0.611))
        self.armed = bool(self.get_parameter('always_armed').value)
        self.frame_i = 0
        self.last = None
        self.pub = self.create_publisher(PointStamped, '/zone_edge', 10)
        self.create_subscription(Bool, '/zone_edge_arm', self._arm_cb, 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self._img_cb, qos_profile_sensor_data)
        self.create_service(Trigger, '~/learn_colour', self._learn_cb)
        self.get_logger().info(f'zone_edge_node: {"colour" if use_hsv else "contrast-only"} mode; idle until /zone_edge_arm is true')

    def _arm_cb(self, msg):
        if self.get_parameter('always_armed').value:
            return
        if bool(msg.data) != self.armed:
            self.get_logger().info('zone edge detection ' + ('ARMED' if msg.data else 'idle'))
        self.armed = bool(msg.data)

    @staticmethod
    def _to_bgr(msg):
        a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(a, cv2.COLOR_RGB2BGR)
        return a[:, :, :3].copy()

    def _img_cb(self, msg):
        self.frame_i += 1
        self.last = msg
        if not self.armed or self.frame_i % int(self.get_parameter('zone_frame_stride').value):
            return
        r = self.det.detect(self._to_bgr(msg))
        if r is None:
            return
        out = PointStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.point.x, out.point.y = float(r['x_m']), 0.0
        self.pub.publish(out)

    def _learn_cb(self, req, res):
        if self.last is None:
            res.success, res.message = False, 'no image yet'
            return res
        rng = learn_hsv_range(self._to_bgr(self.last))
        if rng is None:
            res.success, res.message = False, 'nothing differs from the floor in this frame: put the marker in view'
            return res
        self.det.hsv_low, self.det.hsv_high = np.array(rng[0], np.uint8), np.array(rng[1], np.uint8)
        res.success, res.message = True, f'zone_hsv_low={rng[0]} zone_hsv_high={rng[1]}'
        self.get_logger().info(res.message)
        return res


def main(args=None):
    rclpy.init(args=args)
    node = ZoneEdgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
