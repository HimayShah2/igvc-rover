import collections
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
    IGVC Robust Camera Perception Node (Robofest 6.0 Sections 4.5 & 4.6):
    1. Multi-Stage QR & AprilTag Decoding (pyzbar + OpenCV + CLAHE + Multi-scale pyramid + Otsu).
    2. Largest-Bounding-Box Tie-Break when multiple codes are visible (Section 4.5.2).
    3. Multi-Aspect Traffic Sign & Signal Recognition:
       - Red STOP Sign (prominent octagon/circle, area >= 3800, circularity > 0.65)
       - Directional Turn Arrows (ARROW_LEFT, ARROW_RIGHT) via contour moments & solidity
       - Traffic Signal Lights: RED (Stop), AMBER (Caution), GREEN (Proceed)
       - Speed Limit Signs (Red circular ring with inner white disc)
    4. Rolling Temporal Consensus Buffer (Section 4.6.2):
       - Sliding window consensus filtering eliminates transient classification glitches.
       - Per-class thresholding (Section 4.6.1): STOP signs react fast, turn signs require higher consensus.
    5. Real-Time Annotated Debug Stream (/camera/image_annotated).
    """

    def __init__(self):
        super().__init__('camera_node')

        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector() if CV_AVAILABLE else None
        self.clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8)) if CV_AVAILABLE else None

        # Parameters
        self.declare_parameter('enable_sign_detection', True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('enable_consensus_filter', True)
        self.declare_parameter('consensus_window_size', 5)

        self.enable_sign_detection = self.get_parameter('enable_sign_detection').value
        self.publish_debug_image = self.get_parameter('publish_debug_image').value
        self.enable_consensus = self.get_parameter('enable_consensus_filter').value
        self.window_size = self.get_parameter('consensus_window_size').value

        # Subscriptions & Publishers
        self.img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, 10)
        self.qr_pub = self.create_publisher(
            QRDetection, '/qr_detection', 10)

        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(
                Image, '/camera/image_annotated', 10)

        # Rolling consensus buffer (Section 4.6.2)
        self.consensus_buffer = collections.deque(maxlen=self.window_size)
        self.last_emitted_event = None
        self.cooldown_counter = 0

        self.get_logger().info(
            'CameraPerceptionNode active: Multi-Stage CLAHE/Otsu QR engine, consensus buffer, & multi-class sign detection.'
        )

    def image_callback(self, msg: Image):
        if not CV_AVAILABLE:
            return

        try:
            # Handle standard camera & Gazebo encodings: bgr8, rgb8, mono8, 8UC3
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

        # --- 1. Multi-Stage QR & Checkpoint Tag Decoding ---
        tag_str, norm_x, norm_y, bbox_pts = self.decode_qr_multi_tier(gray, width, height)
        if tag_str:
            self.publish_detection(msg.header, tag_str, norm_x, norm_y)
            detected_any = True
            if annotated is not None and bbox_pts is not None:
                cv2.polylines(annotated, [bbox_pts], True, (0, 255, 0), 3)
                cv2.putText(annotated, f'QR: {tag_str}',
                            (int(bbox_pts[0][0]), max(int(bbox_pts[0][1]) - 10, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # --- 2. Traffic Sign & Signal Detection with Consensus Filtering ---
        if not detected_any and self.enable_sign_detection:
            raw_sign = self.detect_traffic_signs_and_signals(cv_image, annotated)
            if raw_sign:
                confirmed_sign = self.filter_sign_consensus(raw_sign)
                if confirmed_sign:
                    self.publish_detection(msg.header, confirmed_sign, 0.0, 0.0)

        # --- 3. Publish Debug Annotated Image ---
        if self.publish_debug_image and annotated is not None:
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
                debug_msg.header = msg.header
                self.debug_pub.publish(debug_msg)
            except Exception:
                pass

    def decode_qr_multi_tier(self, gray, width: int, height: int):
        """
        Robust multi-stage QR decoding pipeline (Section 4.5.1):
        Tier 1: Fast raw grayscale pyzbar.
        Tier 2: OpenCV QRCodeDetector fallback.
        Tier 3: Contrast-Limited Adaptive Histogram Equalization (CLAHE) for outdoor shadows/glare.
        Tier 4: Otsu dynamic binary thresholding.
        Tier 5: Scale pyramid (1.5x upscaling for distant tags).
        Tie-break: Returns largest-area bounding box when multiple tags are visible (Section 4.5.2).
        """
        candidates = []

        # Helper to extract pyzbar results
        def harvest_pyzbar(img, scale_factor=1.0, offset_x=0, offset_y=0):
            try:
                decoded = pyzbar.decode(img)
                for obj in decoded:
                    data = obj.data.decode('utf-8').strip()
                    r = obj.rect
                    area = (r.width * scale_factor) * (r.height * scale_factor)
                    cx = (offset_x + r.left * scale_factor + (r.width * scale_factor) / 2.0 - width / 2.0) / (width / 2.0)
                    cy = (offset_y + r.top * scale_factor + (r.height * scale_factor) / 2.0 - height / 2.0) / (height / 2.0)
                    pts = np.array([
                        [offset_x + r.left * scale_factor, offset_y + r.top * scale_factor],
                        [offset_x + (r.left + r.width) * scale_factor, offset_y + r.top * scale_factor],
                        [offset_x + (r.left + r.width) * scale_factor, offset_y + (r.top + r.height) * scale_factor],
                        [offset_x + r.left * scale_factor, offset_y + (r.top + r.height) * scale_factor],
                    ], dtype=np.int32)
                    candidates.append((area, data, float(cx), float(cy), pts))
            except Exception:
                pass

        # Tier 1: Fast direct pyzbar
        harvest_pyzbar(gray)

        # Tier 2: Direct OpenCV QRCodeDetector fallback
        if not candidates and self.qr_detector is not None:
            try:
                data, bbox, _ = self.qr_detector.detectAndDecode(gray)
                if data and bbox is not None:
                    pts = bbox.reshape(-1, 2)
                    x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
                    cx = (x + w / 2.0 - width / 2.0) / (width / 2.0)
                    cy = (y + h / 2.0 - height / 2.0) / (height / 2.0)
                    candidates.append((w * h, data.strip(), float(cx), float(cy), pts.astype(np.int32)))
            except Exception:
                pass

        # Tier 3: CLAHE Equalization for shadow/glare enhancement
        if not candidates and self.clahe is not None:
            enhanced = self.clahe.apply(gray)
            harvest_pyzbar(enhanced)
            if not candidates and self.qr_detector is not None:
                try:
                    data, bbox, _ = self.qr_detector.detectAndDecode(enhanced)
                    if data and bbox is not None:
                        pts = bbox.reshape(-1, 2)
                        x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
                        cx = (x + w / 2.0 - width / 2.0) / (width / 2.0)
                        cy = (y + h / 2.0 - height / 2.0) / (height / 2.0)
                        candidates.append((w * h, data.strip(), float(cx), float(cy), pts.astype(np.int32)))
                except Exception:
                    pass

        # Tier 4: Otsu dynamic thresholding
        if not candidates:
            _, otsu = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
            harvest_pyzbar(otsu)

        # Tier 5: Multi-Scale Pyramid (Upscaling center RoI for distant tags)
        if not candidates and height >= 200 and width >= 200:
            roi_y1, roi_y2 = height // 4, 3 * height // 4
            roi_x1, roi_x2 = width // 4, 3 * width // 4
            roi = gray[roi_y1:roi_y2, roi_x1:roi_x2]
            upscaled = cv2.resize(roi, None, fx=1.5, fy=1.5, interpolation=cv2.INTER_CUBIC)
            harvest_pyzbar(upscaled, scale_factor=1.0/1.5, offset_x=roi_x1, offset_y=roi_y1)

        if not candidates:
            return None, 0.0, 0.0, None

        # Section 4.5.2: Largest-bbox tie-break
        candidates.sort(key=lambda c: c[0], reverse=True)
        best = candidates[0]
        return best[1], best[2], best[3], best[4]

    def detect_traffic_signs_and_signals(self, bgr_image, annotated=None):
        """
        Multi-aspect traffic sign and signal detection:
        1. Blue Directional Arrows (Turn Left / Turn Right) via contour mass centers
        2. Traffic Signals: RED light, AMBER light, GREEN light in upper 60% of frame
        3. Red STOP Sign: Large red octagon/circle (area >= 3800, circularity > 0.65)
        4. Speed Limit Sign: Red circular border with inner white disc
        """
        try:
            hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
            height, width = bgr_image.shape[:2]

            # Red HSV boundaries (hue wraps around 0 and 180)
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
                        # Tail has greater area than pointed tip:
                        # cx > box_cx -> tip points LEFT; cx < box_cx -> tip points RIGHT
                        direction = 'ARROW_LEFT' if cx > box_cx else 'ARROW_RIGHT'
                        if annotated is not None:
                            cv2.drawContours(annotated, [approx], -1, (0, 255, 255), 3)
                            cv2.putText(annotated, f'SIGN: {direction}', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        return direction

            # ---------------------------------------------------------
            # B. Traffic Light Signals (Red, Amber, Green in Upper 60%)
            # ---------------------------------------------------------
            roi_h = int(height * 0.6)
            hsv_upper = hsv[:roi_h, :]

            # B.1 Red Light (Bright circular red light: 250 < area < 3800)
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

            # B.2 Amber / Yellow Caution Light [15, 120, 150] to [32, 255, 255]
            lower_amber = np.array([15, 120, 150])
            upper_amber = np.array([32, 255, 255])
            mask_t_amber = cv2.inRange(hsv_upper, lower_amber, upper_amber)
            cnts_ta, _ = cv2.findContours(mask_t_amber, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts_ta:
                area = cv2.contourArea(cnt)
                if 250 < area < 3800:
                    peri = cv2.arcLength(cnt, True)
                    circularity = 4 * np.pi * area / (peri * peri + 1e-5)
                    if circularity > 0.75:
                        x, y, w, h = cv2.boundingRect(cnt)
                        if annotated is not None:
                            cv2.circle(annotated, (x + w // 2, y + h // 2), max(w, h) // 2, (0, 255, 255), 3)
                            cv2.putText(annotated, 'LIGHT: AMBER', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        return 'TRAFFIC_LIGHT_AMBER'

            # B.3 Green Light [35, 120, 70] to [85, 255, 255]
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
            # C. Red STOP Sign (Prominent Red Octagon / Large Board: area >= 3800)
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

            # ---------------------------------------------------------
            # D. Speed Limit Sign (Circular Red Border with White Center)
            # ---------------------------------------------------------
            for cnt in cnts_red:
                area = cv2.contourArea(cnt)
                if 1800 < area < 15000:
                    x, y, w, h = cv2.boundingRect(cnt)
                    aspect_ratio = float(w) / float(h)
                    if 0.8 <= aspect_ratio <= 1.2:
                        # Check if center contains white disc (low saturation, high value)
                        cx, cy = x + w // 2, y + h // 2
                        r_core = min(w, h) // 4
                        roi_core = hsv[max(0, cy - r_core):min(height, cy + r_core),
                                       max(0, cx - r_core):min(width, cx + r_core)]
                        if roi_core.size > 0:
                            mean_s = np.mean(roi_core[:, :, 1])
                            mean_v = np.mean(roi_core[:, :, 2])
                            # White has low saturation (<60) and high value (>160)
                            if mean_s < 60 and mean_v > 160:
                                if annotated is not None:
                                    cv2.circle(annotated, (cx, cy), max(w, h) // 2, (0, 165, 255), 3)
                                    cv2.putText(annotated, 'SIGN: SPEED_LIMIT', (x, max(y - 10, 20)),
                                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 165, 255), 2)
                                return 'SPEED_LIMIT'

        except Exception:
            pass
        return None

    def filter_sign_consensus(self, candidate_tag: str):
        """
        Rolling consensus buffer per Section 4.6.1 & 4.6.2:
        - STOP_SIGN: requires 2 confirmations in recent window (react fast).
        - ARROW_LEFT / ARROW_RIGHT: requires 3 confirmations (higher confidence).
        - Signals: requires 2 confirmations.
        """
        if not self.enable_consensus:
            return candidate_tag

        self.consensus_buffer.append(candidate_tag)
        counts = collections.Counter(self.consensus_buffer)
        count = counts[candidate_tag]

        # Section 4.6.1 per-class thresholds
        if 'STOP' in candidate_tag:
            required = 2
        elif 'ARROW' in candidate_tag:
            required = 3
        elif 'LIGHT' in candidate_tag:
            required = 2
        elif 'SPEED' in candidate_tag:
            required = 2
        else:
            required = 2

        if count >= required:
            # Emit confirmed classification
            return candidate_tag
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
