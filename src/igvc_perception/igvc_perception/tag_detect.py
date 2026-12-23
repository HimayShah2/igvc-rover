"""AprilTag detection for the decision zone (pure: numpy + cv2, no rclpy). Block 3, 2026-12-23.

OpenCV's aruco module ships the AprilTag dictionaries (DICT_APRILTAG_36h11 by default): no extra dependency on the Pi 5 (pupil_apriltags /
apriltag_ros are NOT installed). Works with the OpenCV 4.6 API (detectMarkers) and the 4.7+ API (ArucoDetector).
The result is the tag ID and its image centre; the route meaning of an ID comes from the state machine parameter decision_apriltag_routes.
"""
import cv2
import numpy as np

_DET = {}


def _detector(dict_name):
    if dict_name not in _DET:
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
        # OpenCV 4.6: DetectorParameters() builds an object detectMarkers crashes on (segfault 2026-12-23); use the _create() factory there
        p = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
        try:
            p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        except AttributeError:
            pass
        det = cv2.aruco.ArucoDetector(d, p) if hasattr(cv2.aruco, 'ArucoDetector') else None
        _DET[dict_name] = (d, p, det)
    return _DET[dict_name]


def detect_apriltags(gray, dict_name='DICT_APRILTAG_36h11'):
    """[(id, cx, cy, corners 4x2)] of every tag in a grayscale image."""
    d, p, det = _detector(dict_name)
    if det is not None:
        corners, ids, _ = det.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=p)
    out = []
    if ids is None:
        return out
    for c, i in zip(corners, ids.flatten()):
        c = np.asarray(c, np.float32).reshape(-1, 2)
        out.append((int(i), float(c[:, 0].mean()), float(c[:, 1].mean()), c))
    return out


def tag_image(tag_id, side_px=200, border_px=40, dict_name='DICT_APRILTAG_36h11'):
    """White-bordered tag image (for tests and the Gazebo board textures)."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    m = cv2.aruco.generateImageMarker(d, tag_id, side_px) if hasattr(cv2.aruco, 'generateImageMarker') else cv2.aruco.drawMarker(d, tag_id, side_px)
    return cv2.copyMakeBorder(m, border_px, border_px, border_px, border_px, cv2.BORDER_CONSTANT, value=255)


def tag_ray(cx, img_w, fx):
    """(x, y) ray of /qr_detection for an image column: x = 1, y = left offset per metre; the state machine uses only atan2(y, x)."""
    return 1.0, -(cx - img_w / 2.0) / float(fx)
