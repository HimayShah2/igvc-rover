import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from igvc_msgs.msg import QRDetection
from cv_bridge import CvBridge

try:
    import cv2
    import numpy as np
    from pyzbar import pyzbar
    CV_AVAILABLE = True
except ImportError:
    CV_AVAILABLE = False


class CameraPerceptionNode(Node):
    """
    IGVC Camera Perception Node.
    1. Converts incoming ROS2 Image (/camera/image_raw) to OpenCV BGR format via CvBridge.
    2. Decodes QR codes / AprilTags using pyzbar (primary) and cv2.QRCodeDetector (fallback).
    3. Detects directional navigation signs / arrows (Left vs Right) in the decision zone.
    4. Publishes detected tags to /qr_detection.
    5. Publishes /camera/image_annotated for real-time visualization and debugging.
    """

    def __init__(self):
        super().__init__('camera_node')

        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector() if CV_AVAILABLE else None

        # Parameters
        self.declare_parameter('enable_sign_detection', True)
        self.declare_parameter('publish_debug_image', True)
        self.enable_sign_detection = self.get_parameter('enable_sign_detection').value
        self.publish_debug_image = self.get_parameter('publish_debug_image').value

        # Subscriptions & Publishers
        self.img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.qr_pub = self.create_publisher(
            QRDetection, '/qr_detection', 10)

        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(
                Image, '/camera/image_annotated', 10)

        self.last_detected_tag = None
        self.tag_cooldown_counter = 0

        self.get_logger().info('CameraPerceptionNode active with CvBridge, pyzbar, and OpenCV QR/Sign detection.')

    def image_callback(self, msg: Image):
        if not CV_AVAILABLE:
            return

        try:
            # Handle standard Gazebo and camera formats: rgb8, bgr8, mono8, 8UC3
            if msg.encoding in ('bgr8', 'rgb8'):
                cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            elif msg.encoding in ('mono8', '8UC1'):
                gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
                cv_image = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            else:
                cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().debug(f'CvBridge conversion error: {e}')
            return

        height, width = cv_image.shape[:2]
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        annotated = cv_image.copy() if self.publish_debug_image else None

        detected_any = False

        # --- 1. QR Code Detection via pyzbar ---
        try:
            decoded_objs = pyzbar.decode(gray)
            for obj in decoded_objs:
                tag_str = obj.data.decode('utf-8').strip()
                rect = obj.rect

                # Center offset normalized to [-1.0, 1.0]
                cx = (rect.left + rect.width / 2.0 - width / 2.0) / (width / 2.0)
                cy = (rect.top + rect.height / 2.0 - height / 2.0) / (height / 2.0)

                self.publish_detection(msg.header, tag_str, cx, cy)
                detected_any = True

                if annotated is not None:
                    pts = obj.polygon
                    if len(pts) > 4:
                        hull = cv2.convexHull(np.array([point for point in pts], dtype=np.int32))
                        cv2.polylines(annotated, [hull], True, (0, 255, 0), 3)
                    else:
                        cv2.rectangle(annotated, (rect.left, rect.top),
                                      (rect.left + rect.width, rect.top + rect.height), (0, 255, 0), 3)
                    cv2.putText(annotated, f'QR: {tag_str}', (rect.left, max(rect.top - 10, 20)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        except Exception as e:
            self.get_logger().debug(f'pyzbar decode error: {e}')

        # --- 2. Fallback QR Code Detection via OpenCV QRCodeDetector ---
        if not detected_any and self.qr_detector is not None:
            try:
                data, bbox, _ = self.qr_detector.detectAndDecode(gray)
                if data and bbox is not None:
                    tag_str = data.strip()
                    pts = bbox.reshape(-1, 2)
                    centroid = np.mean(pts, axis=0)
                    cx = (centroid[0] - width / 2.0) / (width / 2.0)
                    cy = (centroid[1] - height / 2.0) / (height / 2.0)

                    self.publish_detection(msg.header, tag_str, float(cx), float(cy))
                    detected_any = True

                    if annotated is not None:
                        pts_int = pts.astype(np.int32)
                        cv2.polylines(annotated, [pts_int], True, (255, 0, 0), 3)
                        cv2.putText(annotated, f'QR (CV): {tag_str}',
                                    (int(centroid[0]), int(centroid[1])),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 0, 0), 2)
            except Exception as e:
                self.get_logger().debug(f'OpenCV QR decode error: {e}')

        # --- 3. Directional Sign / Arrow Detection (Decision Zone) ---
        if not detected_any and self.enable_sign_detection:
            sign_tag = self.detect_directional_arrow(cv_image, annotated)
            if sign_tag:
                self.publish_detection(msg.header, sign_tag, 0.0, 0.0)

        # Publish debug visualization if enabled
        if self.publish_debug_image and annotated is not None:
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
                debug_msg.header = msg.header
                self.debug_pub.publish(debug_msg)
            except Exception:
                pass

    def detect_directional_arrow(self, bgr_image, annotated=None):
        """
        Detects prominent left or right arrow shapes/signboards using color & contour moments.
        Returns 'ARROW_LEFT', 'ARROW_RIGHT', or None.
        """
        try:
            hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)

            # Detect high-contrast blue/red navigation signs in arena
            # Blue mask [100, 150, 0] to [140, 255, 255]
            lower_blue = np.array([100, 120, 70])
            upper_blue = np.array([140, 255, 255])
            mask = cv2.inRange(hsv, lower_blue, upper_blue)

            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in contours:
                area = cv2.contourArea(cnt)
                if area < 1200:  # Ignore small noise
                    continue

                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
                x, y, w, h = cv2.boundingRect(cnt)

                # Arrows typically have 5 to 8 vertices
                if 5 <= len(approx) <= 8:
                    M = cv2.moments(cnt)
                    if M['m00'] > 0:
                        cx = M['m10'] / M['m00']
                        box_cx = x + w / 2.0
                        # In an arrow polygon, the tail and wings have more area than the pointed tip.
                        # Therefore, if the tip points LEFT, the mass center cx > box_cx (tail is to the right).
                        # If the tip points RIGHT, cx < box_cx (tail is to the left).
                        direction = 'ARROW_LEFT' if cx > box_cx else 'ARROW_RIGHT'

                        if annotated is not None:
                            cv2.drawContours(annotated, [approx], -1, (0, 255, 255), 3)
                            cv2.putText(annotated, f'SIGN: {direction}', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        return direction
        except Exception:
            pass
        return None

    def publish_detection(self, header, tag_id: str, x: float, y: float):
        qr_msg = QRDetection()
        qr_msg.header = header
        qr_msg.tag_id = tag_id
        qr_msg.x = float(x)
        qr_msg.y = float(y)

        # Map tag string to checkpoint index if numerical
        if tag_id.startswith('CP_'):
            try:
                qr_msg.checkpoint_id = int(tag_id.split('_')[1])
            except ValueError:
                qr_msg.checkpoint_id = 0
        elif tag_id.isdigit():
            qr_msg.checkpoint_id = int(tag_id)
        else:
            qr_msg.checkpoint_id = 0

        self.qr_pub.publish(qr_msg)
        self.get_logger().info(f'Perception Event: "{tag_id}" (norm_x={x:.2f}, norm_y={y:.2f})')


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
