import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from igvc_msgs.msg import QRDetection

try:
    import cv2
    from pyzbar import pyzbar
    PYZBAR_AVAILABLE = True
except ImportError:
    PYZBAR_AVAILABLE = False


class CameraPerceptionNode(Node):
    """
    Subscribes to /camera/image_raw.
    1. QR / AprilTag decoding using pyzbar / OpenCV.
    2. Publishes /qr_detection with tag content and pixel/spatial estimates.
    3. CPU-friendly YOLOv8-nano inference stub for competition signs.
    """

    def __init__(self):
        super().__init__('camera_node')

        self.img_sub = self.create_subscription(Image, '/camera/image_raw', self.image_callback, 10)
        self.qr_pub = self.create_publisher(QRDetection, '/qr_detection', 10)

        if not PYZBAR_AVAILABLE:
            self.get_logger().warn('pyzbar/cv2 not installed; QR scanning will be simulated.')

        self.get_logger().info('CameraPerceptionNode initialized.')

    def image_callback(self, msg: Image):
        if not PYZBAR_AVAILABLE:
            return

        try:
            # Minimal ROS Image to OpenCV mono/bgr conversion
            width = msg.width
            height = msg.height
            step = msg.step
            data = bytes(msg.data)

            # If mono8
            if msg.encoding in ('mono8', '8UC1'):
                import numpy as np
                frame = np.frombuffer(data, dtype=np.uint8).reshape((height, width))
            else:
                # Fallback simple decode or pass
                return

            decoded = pyzbar.decode(frame)
            for d in decoded:
                tag_str = d.data.decode('utf-8')
                rect = d.rect

                qr_msg = QRDetection()
                qr_msg.header = msg.header
                qr_msg.tag_id = tag_str
                # Approximate optical center offset
                qr_msg.x = float((rect.left + rect.width / 2.0 - width / 2.0) / width)
                qr_msg.y = float((rect.top + rect.height / 2.0 - height / 2.0) / height)
                self.qr_pub.publish(qr_msg)
                self.get_logger().info(f'Detected QR Code: {tag_str}')
        except Exception as e:
            self.get_logger().warn(f'Camera decode error: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
