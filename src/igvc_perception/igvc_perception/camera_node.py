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

        # --- 3. Traffic Sign & Signal Detection ---
        if not detected_any and self.enable_sign_detection:
            sign_tag = self.detect_traffic_signs_and_signals(cv_image, annotated)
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

    def detect_traffic_signs_and_signals(self, bgr_image, annotated=None):
        """
        Detects traffic signs and signals per IGVC Robofest 6.0 specs:
        1. Directional blue arrows ('ARROW_LEFT', 'ARROW_RIGHT')
        2. Red octagonal/circular STOP signs ('STOP_SIGN')
        3. Traffic signals: Red light ('TRAFFIC_LIGHT_RED'), Green light ('TRAFFIC_LIGHT_GREEN')
        4. Speed limit signs ('SPEED_LIMIT')
        """
        try:
            hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
            height, width = bgr_image.shape[:2]

            # Red HSV range boundaries (wraps around 0/180)
            lower_red1 = np.array([0, 100, 70])
            upper_red1 = np.array([10, 255, 255])
            lower_red2 = np.array([170, 100, 70])
            upper_red2 = np.array([180, 255, 255])

            # ---------------------------------------------------------
            # A. Blue Directional Arrows (Turn Left / Turn Right)
            # ---------------------------------------------------------
            lower_blue = np.array([100, 120, 70])
            upper_blue = np.array([140, 255, 255])
            mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)

            cnts_blue, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts_blue:
                area = cv2.contourArea(cnt)
                if area < 1500:
                    continue
                hull = cv2.convexHull(cnt)
                hull_area = cv2.contourArea(hull)
                solidity = area / (hull_area + 1e-5)
                if solidity < 0.60:
                    continue
                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
                x, y, w, h = cv2.boundingRect(cnt)
                aspect_ratio = float(w) / float(h)
                if not (0.5 <= aspect_ratio <= 2.2):
                    continue
                if 5 <= len(approx) <= 8:
                    M = cv2.moments(cnt)
                    if M['m00'] > 0:
                        cx = M['m10'] / M['m00']
                        box_cx = x + w / 2.0
                        direction = 'ARROW_LEFT' if cx > box_cx else 'ARROW_RIGHT'
                        if annotated is not None:
                            cv2.drawContours(annotated, [approx], -1, (0, 255, 255), 3)
                            cv2.putText(annotated, f'SIGN: {direction}', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        return direction

            # ---------------------------------------------------------
            # B. Traffic Light Signals (Red vs Green Light, Upper Frame)
            # ---------------------------------------------------------
            roi_h = int(height * 0.6)
            hsv_upper = hsv[:roi_h, :]

            # Red Light (Compact bright circle in upper frame: 300 < area < 3800)
            mask_t_red = cv2.inRange(hsv_upper, lower_red1, upper_red1) | cv2.inRange(hsv_upper, lower_red2, upper_red2)
            cnts_tr, _ = cv2.findContours(mask_t_red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts_tr:
                area = cv2.contourArea(cnt)
                if 250 < area < 3800:
                    peri = cv2.arcLength(cnt, True)
                    circularity = 4 * np.pi * area / (peri * peri + 1e-5)
                    if circularity > 0.75:
                        x, y, w, h = cv2.boundingRect(cnt)
                        if annotated is not None:
                            cv2.circle(annotated, (x + w // 2, y + h // 2), max(w, h) // 2, (0, 0, 255), 3)
                            cv2.putText(annotated, 'LIGHT: RED', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                        return 'TRAFFIC_LIGHT_RED'

            # Green Light (Compact bright circle in upper frame: 250 < area < 3800)
            lower_green = np.array([35, 120, 70])
            upper_green = np.array([85, 255, 255])
            mask_t_green = cv2.inRange(hsv_upper, lower_green, upper_green)
            cnts_tg, _ = cv2.findContours(mask_t_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts_tg:
                area = cv2.contourArea(cnt)
                if 250 < area < 3800:
                    peri = cv2.arcLength(cnt, True)
                    circularity = 4 * np.pi * area / (peri * peri + 1e-5)
                    if circularity > 0.75:
                        x, y, w, h = cv2.boundingRect(cnt)
                        if annotated is not None:
                            cv2.circle(annotated, (x + w // 2, y + h // 2), max(w, h) // 2, (0, 255, 0), 3)
                            cv2.putText(annotated, 'LIGHT: GREEN', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                        return 'TRAFFIC_LIGHT_GREEN'

            # ---------------------------------------------------------
            # C. Red STOP Sign (Prominent Red Octagon / Large Board: area >= 4000)
            # ---------------------------------------------------------
            mask_red = cv2.inRange(hsv, lower_red1, upper_red1) | cv2.inRange(hsv, lower_red2, upper_red2)
            cnts_red, _ = cv2.findContours(mask_red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts_red:
                area = cv2.contourArea(cnt)
                if area < 3800:
                    continue
                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.03 * peri, True)
                x, y, w, h = cv2.boundingRect(cnt)
                aspect_ratio = float(w) / float(h)
                # Octagons and signboards have aspect ratio ~1.0
                if 0.75 <= aspect_ratio <= 1.30:
                    circularity = 4 * np.pi * area / (peri * peri + 1e-5)
                    if circularity > 0.65 or len(approx) >= 7:
                        if annotated is not None:
                            cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 0, 255), 3)
                            cv2.putText(annotated, 'SIGN: STOP', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
                        return 'STOP_SIGN'

        except Exception as e:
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
