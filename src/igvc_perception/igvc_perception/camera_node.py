import collections
import math
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import Bool
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped, Vector3
from igvc_msgs.msg import QRDetection, ArmFeedback
from cv_bridge import CvBridge
from igvc_perception.arm_view import (arm_points_base, project_base_point, arm_mask_polygon, point_in_polygon, body_self_polygons,  # noqa: F401
                                       rect_touches_polys, payload_visibility, box_polygon, DeckLoad)
from igvc_perception.payload_shape import CameraModel, PayloadParams, detect_payloads
from igvc_perception import sign_detect
from igvc_perception import camera_exposure_calib as expcal
from igvc_perception import tag_detect
try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default

try:
    import cv2
    import numpy as np
    CV_AVAILABLE = True
except ImportError:
    CV_AVAILABLE = False

try:
    from pyzbar import pyzbar
    PYZBAR_AVAILABLE = True
except (ImportError, Exception):
    PYZBAR_AVAILABLE = False
    pyzbar = None


# ---------------------------------------------------------------------------------------------------------------------
# Grasp gates (pure functions, no ROS): a shape candidate (payload_shape.py, no colour) is only a CANDIDATE; it must also have the payload's physical size
# and stay put for several frames before /payload_target is published.
# ---------------------------------------------------------------------------------------------------------------------
def blob_size_m(w_px, h_px, depth_m, fx):
    """Pinhole model: metres = pixels * depth / focal length. depth_m is the range along the optical axis to the object."""
    return float(w_px) * depth_m / fx, float(h_px) * depth_m / fx


def size_gate(w_m, h_m, want_w, want_h, tol, opening_m=0.0):
    """True when the blob is the right size: width and height each within +-tol (relative) of the wanted size.
    opening_m > 0: also reject a width larger than the gripper opening. 0 = not set, check skipped.
    Returns (ok, reason)."""
    if abs(w_m - want_w) > tol * want_w:
        return False, f'width {w_m:.3f} m, wanted {want_w:.3f} m +-{100 * tol:.0f}%'
    if abs(h_m - want_h) > tol * want_h:
        return False, f'height {h_m:.3f} m, wanted {want_h:.3f} m +-{100 * tol:.0f}%'
    if opening_m > 0.0 and w_m > opening_m:
        return False, f'width {w_m:.3f} m exceeds gripper opening {opening_m:.3f} m'
    return True, ''


def size_gate_range(w_m, h_m, w_range, h_range, opening_m=0.0):
    """True when the blob size lies in the payload size class: width in w_range, height in h_range (m, inclusive).
    Several different objects can stand at the station (a 6 x 6 x 10 cm box, a 7 cm wide x 6 cm high cylinder): a single wanted size
    +-30% rejected the low ones. opening_m > 0: also reject a width larger than the gripper opening. Returns (ok, reason)."""
    if not (w_range[0] <= w_m <= w_range[1]):
        return False, f'width {w_m:.3f} m, wanted {w_range[0]:.3f} to {w_range[1]:.3f} m'
    if not (h_range[0] <= h_m <= h_range[1]):
        return False, f'height {h_m:.3f} m, wanted {h_range[0]:.3f} to {h_range[1]:.3f} m'
    if opening_m > 0.0 and w_m > opening_m:
        return False, f'width {w_m:.3f} m exceeds gripper opening {opening_m:.3f} m'
    return True, ''


class StabilityTracker:
    """Counts consecutive frames in which the candidate stays within tol_m of the previous one.
    update(pos) with pos = (x, y, z) in metres or None (no candidate this frame). Returns True once the count reaches frames."""

    def __init__(self, frames=5, tol_m=0.05):
        self.frames = int(frames)
        self.tol_m = float(tol_m)
        self.count = 0
        self.last = None

    def reset(self):
        self.count = 0
        self.last = None

    def update(self, pos, slack_m=0.0):
        """slack_m: extra allowance on top of tol_m, for the range quantisation of one image row (grows with range squared)."""
        if pos is None:
            self.reset()
            return False
        if self.last is not None and math.dist(pos, self.last) <= self.tol_m + slack_m:
            self.count += 1
        else:
            self.count = 1
        self.last = tuple(pos)
        return self.count >= self.frames


# ---------------------------------------------------------------------------------------------------------------------
# Payload modes and arm mask (pure functions, no ROS).
# IDLE = cheap coarse payload check (small image, 1 frame in N); ARMED = full-resolution check with the gates, while the planner is paused.
# ---------------------------------------------------------------------------------------------------------------------
ARM_STOWED = tuple(math.radians(a) for a in geo('arm_stow_deg', [0.0, 75.0, -110.0, 35.0]))   # arm_manipulator_node POSTURE_HOME (robot_geometry.yaml)
CAMERA_HFOV = geo('camera_hfov', 1.2290)   # rad, used only when camera_focal_length_px is not set


def qr_range_bearing(h_px, cx_norm, img_w, focal_px, side_m):
    """QR code range (m, optical axis) and left offset (m) from its pixel height and centre (cx_norm in [-1, 1], + = right).
    Pinhole model: range from the code's pixel height, left offset from its pixel column."""
    fwd = side_m * float(focal_px) / max(float(h_px), 1.0)
    return fwd, -float(cx_norm) * (img_w / 2.0) * fwd / float(focal_px)


def payload_mode(planner_paused):
    return 'ARMED' if planner_paused else 'IDLE'


def arm_is_stowed(joint_positions, rest_positions, tol_rad=0.10):
    """True while the arm is still where it was when the camera went ARMED (its rest pose; the simulator rests at all zeros,
    the arm manipulator stows at ARM_STOWED, so the rest pose is read, not assumed). Unknown rest pose = stowed."""
    if rest_positions is None:
        return True
    return all(abs(float(q) - float(r)) <= tol_rad for q, r in zip(joint_positions, rest_positions))


class CameraPerceptionNode(Node):
    """
    IGVC Ultra-Robust Camera Perception Node (Robofest Gujarat 6.0 Sections 4.5 & 4.6):
    Engineered for WORST-CASE real-world outdoor conditions:
    1. Illumination-Adaptive Preprocessing:
       - Extreme underexposure / tunnel lighting (adaptive gamma + LAB CLAHE)
       - Direct sunlight glare & specular blooming (highlight suppression)
       - Harsh partial shadows & high-contrast transitions
    2. Motion Blur & Jitter Mitigation:
       - Laplacian sharpness assessment + unsharp masking filter
       - Morphological closing to bridge broken edge gradients
    3. Perspective Homography Rectification:
       - Quadrilateral contour detection + 4-point perspective warp for oblique viewing (up to 60°)
    4. Multi-Stage QR & Checkpoint Tag Engine:
       - pyzbar multi-scale pyramid (1.0x, 1.5x, 0.75x) + OpenCV QRCodeDetector fallback
       - Largest-bounding-box tie-break when multiple tags are visible
    5. Multi-Class Symbolic Sign & Signal Classification:
       - Red STOP Sign (octagon/circle with internal contrast / text check)
       - Directional Turn Arrows (ARROW_LEFT, ARROW_RIGHT) on Blue/Yellow/White boards
       - Traffic Signal Lights (RED, AMBER, GREEN) with circularity & hue isolation
       - Speed Limit Signs (Red annular ring with inner white disc)
       - Parking Bay & 'P' Sign Recognition (SIGN_PARKING / PARKING_BAY)
       - Zebra Pedestrian Crossing Pattern (transverse alternating stripes)
       - Grasping Payload Target Object (cylindrical/canister colored payload en-route)
       - Traffic Cones (orange vertical triangular profile)
    6. Rolling Temporal Consensus Buffer with Class-Specific Thresholds:
       - Fast-latch safety cues (STOP, RED: 2 frames) vs high-confidence route cues (ARROWS: 3 frames)
    7. Real-Time Annotated Telemetry Stream (/camera/image_annotated).
    """

    def __init__(self):
        super().__init__('camera_node')

        self.bridge = CvBridge()
        self.qr_detector = cv2.QRCodeDetector() if CV_AVAILABLE else None
        self.clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8)) if CV_AVAILABLE else None

        # Node Parameters
        self.declare_parameter('enable_sign_detection', True)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('enable_consensus_filter', True)
        self.declare_parameter('consensus_window_size', 5)
        self.declare_parameter('enable_homography_warp', True)
        self.declare_parameter('qr_code_side_m', 0.221)   # ASSUMED printed QR code side (no quiet zone): sim board texture 324/512 of 0.35 m
        self.qr_code_side_m = float(self.get_parameter('qr_code_side_m').value)
        self.declare_parameter('camera_focal_length_px', geo('camera_focal_px', 453.4))  # 640px @ hfov=1.2290 rad (78 deg diagonal, ASSUMED)
        # Payload (grasp target). Size and colour are NOT in any rulebook document: sim assumes a 0.12 m tall red cylinder.
        # Hue ranges are OpenCV HSV (H 0-179), flat list [h_lo, h_hi, ...]; red wraps round 0, so it needs two ranges.
        self.declare_parameter('payload_height_m', geo('payload_height', 0.12))
        self.declare_parameter('payload_min_area_px', 600)     # px^2 of the colour blob: small enough to see the payload from ~1.2 m
        self.declare_parameter('payload_radius_m', geo('payload_radius', 0.035))      # the bottom edge seen is the NEAR side: add this to reach the axis
        self.declare_parameter('payload_base_z_m', geo('payload_base_z', 0.33))       # height of the surface the payload stands on (sim: pedestal top)
        # The payload is found by SHAPE and SIZE (payload_shape.py), not by colour. Colour is an optional weak prior:
        # payload_colour_weight 0 (default) = off; > 0 scales a candidate's score by (1 - w) + w * (share of pixels in these hue ranges).
        self.declare_parameter('payload_hue_ranges', [0, 5, 170, 179, 35, 85])     # prior hue ranges (red, neon green); unused at weight 0
        self.declare_parameter('payload_min_sat', 90)
        self.declare_parameter('payload_colour_weight', 0.0)
        self.declare_parameter('payload_w_range_m', [0.03, 0.14])     # plausible payload width (shape gate), m
        self.declare_parameter('payload_h_range_m', [0.05, 0.25])     # plausible payload height (shape gate), m
        self.declare_parameter('payload_ped_max_w_m', 0.18)           # widest support allowed under the payload (rejects barrels, cones, crates)
        self.declare_parameter('payload_ground_thr', 16.0)            # Lab distance from the ground palette that makes a pixel an object
        self.declare_parameter('payload_min_score', 0.30)
        self.declare_parameter('payload_tape_width_m', 0.05)    # ASSUMED ground-marking width; thinner-than-that runs are removed from the mask (0 = off)
        self.declare_parameter('camera_x_m', geo('camera_x', 0.24))            # camera_link x in base_link (tape-measured 2026-12-17)
        self.declare_parameter('camera_y_m', geo('camera_y', 0.145))              # camera_link y in base_link (+ = left; the URDF mounts it here)
        self.declare_parameter('payload_self_mask', True)       # own-body occlusion (deck edge, rim walls) in the payload detector: arm_view.body_self_polygons
        self.declare_parameter('camera_yaw_rad', geo('camera_yaw', 0.0))        # camera_link yaw in base_link
        self.declare_parameter('camera_z_m', geo('camera_z', 0.40))             # camera_link z in base_link
        self.declare_parameter('camera_pitch_rad', geo('camera_pitch', 0.0))       # nose-down pitch
        # Red mask is blanked below the row where flat ground this far ahead appears (floor tape). 1.39 m was 'bottom 35 %' of the 85 deg
        # 640x480 view; the 65 deg 640x360 camera sees ground only from ~0.96 m and a STOP sign 1.2 m away reaches down to row ~300, so the
        # cut must sit near the nearest visible ground or the sign is clipped (wrong aspect, short height, range read too far).
        self.declare_parameter('sign_red_ground_cut_m', 1.0)
        # Shape-first sign / lamp detector (sign_detect.py). STOP, speed limit and lamps run independently on every frame.
        self.declare_parameter('sign_red_min_val', 30)
        self.declare_parameter('sign_min_px', 14)
        self.declare_parameter('sign_min_dist_m', 0.3)
        self.declare_parameter('sign_max_dist_m', 8.0)
        self.declare_parameter('sign_height_min_m', 0.05)
        self.declare_parameter('sign_height_max_m', 2.2)
        self.declare_parameter('sign_range_basis_m', 0.35)
        self.declare_parameter('stop_size_m', 0.45)
        self.declare_parameter('stop_min_score', 0.55)
        self.declare_parameter('stop_min_solidity', 0.85)
        self.declare_parameter('stop_min_red_fill', 0.45)
        self.declare_parameter('stop_min_white', 0.03)
        self.declare_parameter('speed_size_m', 0.35)
        self.declare_parameter('ring_min_circularity', 0.82)
        self.declare_parameter('ring_max_red_fill', 0.6)
        self.declare_parameter('ring_min_white', 0.4)
        self.declare_parameter('speed_digit_min_px', 36)
        self.declare_parameter('speed_digit_min_corr', 0.35)
        self.declare_parameter('speed_digit_margin', 0.04)
        self.declare_parameter('light_min_sat', 100)
        self.declare_parameter('light_min_val', 100)
        self.declare_parameter('light_lens_m', 0.15)
        self.declare_parameter('light_min_lens_px', 5)
        self.declare_parameter('light_max_dist_m', 12.0)
        self.declare_parameter('light_height_min_m', 0.15)
        self.declare_parameter('light_height_max_m', 2.5)
        self.declare_parameter('light_housing_dark_v', 110)
        self.declare_parameter('light_housing_dark_frac', 0.55)
        self.declare_parameter('light_slot_check', True)
        self.declare_parameter('light_max_cross', 2.8)
        self.declare_parameter('light_min_fill', 0.55)
        self.declare_parameter('light_lens_min_v', 120)
        self.declare_parameter('light_min_contrast', 2.0)
        self.declare_parameter('sign_stage1_scale', 0.5)
        self.declare_parameter('sign_track_match_px', 60.0)
        self.declare_parameter('sign_track_expire', 3)
        self.declare_parameter('sign_annotate_rejects', True)
        self.declare_parameter('sign_idle_every_n', 2)         # nothing tracked: sign / lamp detection runs on 1 frame in N (every frame while something is tracked)
        self.declare_parameter('qr_full_every_n', 10)          # QR: whole-frame decode every N frames when no QR candidate box was found (candidates: every frame, inside their box)
        self.declare_parameter('sign_arm_mask_pad_px', 40)     # arm mask pad for sign detection (gripper palm ~64 px wide near the camera)
        self.declare_parameter('sign_arm_hist_s', 2.5)         # sign detection masks every arm pose reported in this window (servo lag)
        self.declare_parameter('sign_ground_obj_max_h_m', 1.5)  # a blue blob that fits a ground-standing object this tall is not an arrow board
        self.declare_parameter('arm_base_x_m', geo('arm_base_x', 0.275))          # arm_base_link in base_link
        self.declare_parameter('arm_base_z_m', geo('arm_base_z', 0.35))
        # Grasp gates: a colour blob is published on /payload_target only when it also has the payload's size and holds still.
        # Defaults = the SIM payload (red 7 cm x 12 cm cylinder). The real payload size must be set by the owner.
        self.declare_parameter('grasp_object_width_m', 2 * geo('payload_radius', 0.035))   # payload diameter
        self.declare_parameter('grasp_object_height_m', geo('payload_height', 0.12))
        self.declare_parameter('grasp_size_tol', 0.30)         # relative tolerance on width and on height
        self.declare_parameter('grasp_size_w_range_m', [0.045, 0.10])   # size gate for a lock: width range (m); box 6 cm seen corner-on measures up to 0.094
        self.declare_parameter('grasp_size_h_range_m', [0.05, 0.16])    # size gate for a lock: height range (m); covers a 6 cm cylinder to the 12 cm payload
        # Real gripper opening is NOT known. OWNER MUST SET IT from the built gripper. 0.0 = not set: the check is skipped.
        # SIMULATION TEST VALUE ONLY (2026-11-28), not the real gripper: the real opening is still unknown (owner to measure).
        # Gate: reject when blob width > gripper_opening_m (no tolerance). 0.0 = check off (default).
        # Sim test: IGVC_SIM_GRIPPER_OPENING_M=0.05 sets the default for one run without changing other runs.
        self.declare_parameter('gripper_opening_m', float(os.environ.get('IGVC_SIM_GRIPPER_OPENING_M', '0.0')))
        self.declare_parameter('grasp_stable_frames', 5)       # same object in this many consecutive frames
        self.declare_parameter('grasp_stable_tol_m', 0.05)     # and within this distance between frames

        # Payload modes (see payload_mode): IDLE is coarse and cheap, ARMED is the full pipeline.
        self.declare_parameter('payload_idle_every_n', 5)      # IDLE: payload check on 1 frame in N
        # Blob area at depth d (fx 350.5, old 85 deg camera): 0.07 * 0.12 * fx^2 / d^2 = 1032 / d^2 px^2 at full size, so 2.5 m (payload_trigger_range_m) gives
        # ~165 px^2, ~41 px^2 at scale 0.5 (only ~10 px^2 at 0.25: noise). payload_idle_min_area_px is in FULL-resolution px^2 and is
        # multiplied by scale^2: 100 -> 25 px^2 in the scaled image.
        self.declare_parameter('payload_idle_scale', 0.5)      # IDLE: image scale of the payload check
        self.declare_parameter('payload_idle_min_area_px', 100)  # IDLE: minimum blob area (full-resolution px^2, scaled by scale^2)
        self.declare_parameter('payload_roi_margin_px', 80)    # ARMED: search window around the last detection
        self.declare_parameter('arm_mask_pad_px', 15)          # ARMED: arm links are grown by this many pixels before masking
        self.planner_paused = False
        self.declare_parameter('payload_lock_hold_s', 2.5)     # a lock survives this long without a detection (a slow camera pipeline delivers 1-2 frames/s with several objects in view)
        self.declare_parameter('skip_qr_while_paused', False)   # experiment: no QR decoding while the vision grasp drives
        self.skip_qr_while_paused = bool(self.get_parameter('skip_qr_while_paused').value)
        # lane_enabled false (launch argument down_camera true): this camera does signs, traffic light and QR only; the lane / tape comes from the
        # downward camera (lane_estimator_node). No /lane_offset is computed or published and no lane is drawn.
        self.lane_enabled = bool(self.declare_parameter('lane_enabled', True).value)
        # Detector switches (owner request 2026-12-19). Code default True = simulator and tests unchanged; the real rover sets them in
        # rover_params.yaml (STOP sign only). A False switch skips that detector's compute and publish. Read every frame (live tuning).
        for _sw in self._DETECT_SWITCHES:
            self.declare_parameter(_sw, True)
        # STOP confidence = the detector's own score in [0, 1] (octagon shape, red fill, letters, solidity; NOT pixel size or range).
        # QRDetection has no confidence field (frozen contract), so a STOP below this is not published at all.
        self.declare_parameter('stop_min_confidence', 0.6)
        self.arm_enabled = bool(self.declare_parameter('arm_enabled', False).value)   # False (PoC round): no arm in view, no arm mask, no payload check
        self.arm_joints = None                                  # last /arm_feedback joint_positions
        self.deck_load = None                                   # payloads set down on the own deck (arm_view.DeckLoad), made on the first feedback
        self._arm_hist = collections.deque(maxlen=40)          # (monotonic t, rounded joints) of recent /arm_feedback, for the sign arm mask
        self._arm_rest = None                                   # joint_positions when the camera went ARMED (the stowed pose)
        self._last_box = None                                   # last payload object incl. support (x, y, w, h) in full-image pixels
        self._payload_cands = []                                # all candidates of the last payload check, best first
        self._frame_count = 0
        self._tm = {'IDLE': [0.0, 0], 'ARMED': [0.0, 0]}        # payload-branch time (s) and run count per mode
        self._tm_frames = {'IDLE': 0, 'ARMED': 0}               # frames seen per mode
        self._tm_t0 = time.monotonic()
        self._cb_last, self._cb_gap_max, self._cb_tot, self._cb_n, self._cb_max = None, 0.0, 0.0, 0, 0.0
        self.grasp_lock = None      # (position, time) of the last object that passed the gates
        self.grasp_tracker = StabilityTracker(int(self.get_parameter('grasp_stable_frames').value),
                                              float(self.get_parameter('grasp_stable_tol_m').value))
        # Start-of-run exposure / colour calibration of the TOP camera for sign and signal detection (camera_exposure_calib.py, Block 1
        # 2026-12-23, owner OK): the first camera_calib_s of frames -> a fixed gain + white balance for the run (white / grey card in the centre
        # = exact reference), then a mild per-frame correction. lock_camera_device (set by sensors.launch.py lock_camera:=true): after the
        # calibration the webcam's auto exposure and auto white balance are frozen at their settled values with v4l2-ctl.
        self.declare_parameter('apriltag_dict', 'DICT_APRILTAG_36h11')   # cv2.aruco dictionary name of the decision-zone tags (ASSUMED family)
        self.declare_parameter('camera_calib_at_start', True)
        self.declare_parameter('camera_calib_s', 1.0)
        self.declare_parameter('camera_calib_target_luma', 110.0)
        self.declare_parameter('camera_calib_adaptive', True)
        self.declare_parameter('lock_camera_device', '')
        self._calib = expcal.StartCalibration(float(self.get_parameter('camera_calib_s').value),
                                              float(self.get_parameter('camera_calib_target_luma').value)) \
            if bool(self.get_parameter('camera_calib_at_start').value) else None
        self._calib_corr = None
        self.enable_sign_detection = self.get_parameter('enable_sign_detection').value
        self.publish_debug_image = self.get_parameter('publish_debug_image').value
        self.enable_consensus = self.get_parameter('enable_consensus_filter').value
        self.window_size = self.get_parameter('consensus_window_size').value
        self.enable_homography = self.get_parameter('enable_homography_warp').value
        self.focal_length = self.get_parameter('camera_focal_length_px').value

        # Subscriptions & Publishers
        self.img_sub = self.create_subscription(
            Image, '/camera/image_raw', self.image_callback, qos_profile_sensor_data)
        self.qr_pub = self.create_publisher(
            QRDetection, '/qr_detection', 10)
        self.lane_pub = self.create_publisher(
            Vector3, '/lane_offset', 10) if self.lane_enabled else None
        # grasp target in the arm_base_link frame (x forward, y left, z up): input of /arm/target_pose
        self.payload_pub = self.create_publisher(PointStamped, '/payload_target', 10)
        # ARMED while the state machine owns the grasp (latched, same QoS as the publisher); arm pose for the arm mask
        self.pause_sub = self.create_subscription(Bool, '/planner_pause', self.pause_cb, QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.arm_sub = self.create_subscription(ArmFeedback, '/arm_feedback', self.arm_fb_cb, 10) if self.arm_enabled else None

        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(
                Image, '/camera/image_annotated', 10)

        # Rolling consensus buffer (Section 4.6.2)
        self.consensus_buffer = collections.deque(maxlen=self.window_size)
        self.last_emitted_event = None
        self.sign_tracker = sign_detect.SignTracker(match_px=60.0, expire=3)
        self._tracked_dets = []          # (Det, frames since seen) of the last detections: their grown boxes are searched first
        self._sign_stats = [0, 0.0]      # frames run, summed share of the frame that stage 2 looked at
        self._sign_frame_n = 0
        self._qr_frame_n = 0
        self._qr_stats = [0, 0, 0.0]     # frames, frames with candidate boxes, summed share of pixels decoded
        self._sign_err_warned = 0.0
        self.cooldown_counter = 0

        self.get_logger().info(
            'CameraPerceptionNode initialized: Ultra-robust multi-stage perception engine active.'
        )

    _DETECT_SWITCHES = ('detect_stop_sign', 'detect_turn_signs', 'detect_speed_signs', 'detect_traffic_lights',
                        'detect_zebra', 'detect_cones', 'detect_qr', 'detect_payload', 'detect_apriltag', 'detect_parking_sign')

    def _sw(self, name):
        return bool(self.get_parameter(name).value)

    def pause_cb(self, msg: Bool):
        mode_before = payload_mode(self.planner_paused)
        self.planner_paused = bool(msg.data)
        mode = payload_mode(self.planner_paused)
        if mode != mode_before:
            self.grasp_tracker.reset()
            self.grasp_lock = None
            self._last_box = None
            self._arm_rest = list(self.arm_joints) if (self.planner_paused and self.arm_joints is not None) else None
            self.get_logger().info(f'Payload mode: {mode}')

    def arm_fb_cb(self, msg: ArmFeedback):
        self.arm_joints = [float(q) for q in msg.joint_positions]
        if self.deck_load is None:
            gp = self.get_parameter
            self.deck_load = DeckLoad(geo('chassis_length', 0.75), geo('chassis_width', 0.45), float(gp('payload_radius_m').value),
                                      float(gp('payload_height_m').value), (float(gp('arm_base_x_m').value), 0.0, float(gp('arm_base_z_m').value)))
        if self.deck_load.update(self.arm_joints, msg.gripper_state, msg.grip_current, msg.current_valid, msg.grip_contact):
            b = self.deck_load.boxes[-1]
            self.get_logger().info(f'Payload set down on the deck at ({0.5 * (b[0] + b[1]):.2f}, {0.5 * (b[2] + b[3]):.2f}) m (base_link): masked as own body.')
        self._arm_hist.append((time.monotonic(), tuple(round(q, 2) for q in self.arm_joints)))
        if self.planner_paused and self._arm_rest is None:
            self._arm_rest = list(self.arm_joints)

    def _log_payload_timing(self):
        if time.monotonic() - self._tm_t0 < 10.0:
            return
        parts = []
        for m in ('IDLE', 'ARMED'):
            tot, runs = self._tm[m]
            frames = self._tm_frames[m]
            if frames:
                parts.append(f'{m}: {1e3 * tot / max(runs, 1):.2f} ms/run ({runs} runs), {1e3 * tot / frames:.2f} ms/frame ({frames} frames)')
        el = time.monotonic() - self._tm_t0
        self.get_logger().info(f'payload branch timing, {el:.0f} s, {sum(self._tm_frames.values()) / el:.1f} frames/s | ' + ' | '.join(parts) +
                               f' | whole callback {1e3 * self._cb_tot / max(self._cb_n, 1):.1f} ms avg, {1e3 * self._cb_max:.0f} ms max, longest gap between frames {self._cb_gap_max:.2f} s')
        self._cb_gap_max, self._cb_tot, self._cb_n, self._cb_max = 0.0, 0.0, 0, 0.0
        self._tm = {'IDLE': [0.0, 0], 'ARMED': [0.0, 0]}
        self._tm_frames = {'IDLE': 0, 'ARMED': 0}
        self._tm_t0 = time.monotonic()

    # V4L2 control names of current UVC kernels (Linux 6.8+; the old exposure_auto / white_balance_temperature_auto are 'unknown control').
    # UNVERIFIED on the Pi webcams: check with `v4l2-ctl -d /dev/video_top --list-ctrls`.
    LOCK_GET = ('exposure_time_absolute', 'white_balance_temperature')

    def _lock_camera(self):
        dev = str(self.get_parameter('lock_camera_device').value).strip()
        if not dev:
            return
        import subprocess
        import threading

        def run():
            try:
                cur = {}
                out = subprocess.run(['v4l2-ctl', '-d', dev, '--get-ctrl=' + ','.join(self.LOCK_GET)], capture_output=True, text=True, timeout=3)
                for ln in out.stdout.splitlines():
                    if ':' in ln:
                        k, v = ln.split(':', 1)
                        cur[k.strip()] = v.strip().split()[0]
                sets = ['auto_exposure=1', 'white_balance_automatic=0']          # 1 = Manual Mode (UVC menu), 0 = auto white balance off
                sets += [f'{k}={cur[k]}' for k in self.LOCK_GET if k in cur]
                res = subprocess.run(['v4l2-ctl', '-d', dev, '--set-ctrl=' + ','.join(sets)], capture_output=True, text=True, timeout=3)
                msg = f'camera lock on {dev}: {",".join(sets)} -> rc {res.returncode} {res.stderr.strip()[:120]}'
                (self.get_logger().info if res.returncode == 0 else self.get_logger().warn)(msg)
            except Exception as e:      # v4l2-ctl missing (sim) or the device busy: the run goes on with the camera's auto modes
                self.get_logger().warn(f'camera lock on {dev} failed: {e}')
        threading.Thread(target=run, daemon=True).start()

    def image_callback(self, msg: Image):
        """Times the WHOLE frame callback (all branches) and the gap between frames; both go into the 10 s timing log."""
        t0 = time.monotonic()
        gap = t0 - self._cb_last if self._cb_last is not None else 0.0
        self._cb_last = t0
        self._cb_gap_max = max(self._cb_gap_max, gap)
        try:
            self._image_callback(msg)
        finally:
            dt = time.monotonic() - t0
            self._cb_tot += dt
            self._cb_n += 1
            self._cb_max = max(self._cb_max, dt)

    def _image_callback(self, msg: Image):
        if not CV_AVAILABLE:
            return
        self._frame_count += 1
        self._img_stamp = msg.header.stamp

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
        annotated = cv_image.copy() if self.publish_debug_image else None
        if self._calib is not None and not self._calib.done:
            if self._calib.add(time.monotonic(), cv_image) is not None:
                self._calib_corr = self._calib.result
                self.get_logger().info(self._calib_corr.summary())
                self._lock_camera()

        # 1. Illumination-Adaptive Preprocessing & De-blurring
        proc_bgr, proc_gray, illum_status = self.preprocess_adaptive(cv_image)

        detected_any = False

        # 2. Multi-Stage QR & AprilTag Decoding with Homography Unwarping
        # No QR decoding while the vision grasp drives the rover (/planner_pause): a checkpoint reset would move the odom frame under the tracked
        # payload, and the multi-tier decode costs ~130 ms per frame, which starved the payload detector (1-3 frames/s with 2-3 objects in view).
        qr_hits = [] if (not self._sw('detect_qr') or (self.planner_paused and self.skip_qr_while_paused)) else self._decode_qr_roi(
            proc_gray, width, height, cv_image if self.enable_homography else None
        )
        # 2b. AprilTags (Block 3 decision zone, cv2.aruco DICT_APRILTAG_36h11 by default) on the calibrated frame: tag_id 'APRILTAG_<id>',
        # (x, y) = a bearing ray (x = 1), no range. The route meaning of an ID is the state machine table decision_apriltag_routes.
        if self._sw('detect_apriltag') and not (self.planner_paused and self.skip_qr_while_paused):
            tag_bgr = expcal.apply(cv_image, self._calib_corr) if self._calib_corr is not None else cv_image
            fx_t = float(self.focal_length) if self.focal_length > 1.0 else (width / 2.0) / math.tan(CAMERA_HFOV / 2.0)
            for tid, tcx, tcy, tc in tag_detect.detect_apriltags(cv2.cvtColor(tag_bgr, cv2.COLOR_BGR2GRAY),
                                                                 str(self.get_parameter('apriltag_dict').value)):
                tx, ty = tag_detect.tag_ray(tcx, width, fx_t)
                self.publish_detection(msg.header, f'APRILTAG_{tid}', tx, ty)
                if annotated is not None:
                    cv2.polylines(annotated, [tc.astype(np.int32).reshape(-1, 1, 2)], True, (255, 128, 0), 2)
                    cv2.putText(annotated, f'TAG {tid}', (int(tcx) - 20, int(tc[:, 1].min()) - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 128, 0), 1)
        for tag_str, norm_x, norm_y, bbox_pts in qr_hits:
            qx, qy = norm_x, norm_y
            if bbox_pts is not None:
                # QR range from the code's pixel HEIGHT (a side view squashes only the width) and bearing from its column:
                # x forward, y left, metres, camera frame (QRDetection.msg). apriltag_ros-style fixed tag size.
                pts_h = np.asarray(bbox_pts, dtype=np.float64).reshape(-1, 2)
                h_px = float(pts_h[:, 1].max() - pts_h[:, 1].min())
                fx_q = float(self.focal_length) if self.focal_length > 1.0 else (width / 2.0) / math.tan(CAMERA_HFOV / 2.0)
                if h_px >= 8.0:
                    qx, qy = qr_range_bearing(h_px, norm_x, width, fx_q, self.qr_code_side_m)
            self.publish_detection(msg.header, tag_str, qx, qy)
            detected_any = True
            if annotated is not None and bbox_pts is not None:
                pts_2d = np.asarray(bbox_pts, dtype=np.int32).reshape(-1, 2)
                cv2.polylines(annotated, [pts_2d], True, (0, 255, 0), 3)
                cv2.putText(annotated, f'QR: {tag_str}',
                            (int(pts_2d[0][0]), max(int(pts_2d[0][1]) - 10, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

        # 2.5 ARMED Payload Check runs on EVERY frame, independent of sign throttling or enable_sign_detection
        payload_armed = self.arm_enabled and self._sw('detect_payload') and payload_mode(self.planner_paused) == 'ARMED'
        armed_payload_res = None
        if payload_armed:
            try:
                armed_payload_res = self._payload_branch(proc_bgr, width, height, annotated)
            except Exception as e:  # noqa: BLE001
                self._warn_sign_error(e)

        # 3. Multi-Aspect Traffic Sign, Signal, Zebra, Parking, & Payload Recognition
        # Runs also when a QR board is in view: a decision/checkpoint board beside the lamp must not hide the light
        # (S9 e00: the rover held at RED for 60 s because two QR boards blocked every GREEN read at the stop pose).
        if self.enable_sign_detection:
            sign_bgr, sign_gray = self._mask_arm(proc_bgr, proc_gray)
            if self._calib_corr is not None:
                sign_bgr = expcal.apply(sign_bgr, self._calib_corr, bool(self.get_parameter('camera_calib_adaptive').value))
                sign_gray = cv2.cvtColor(sign_bgr, cv2.COLOR_BGR2GRAY)
            # Independent detectors (STOP, speed limit, lamps as lists), then the other features (arrows, parking, zebra, payload, cone: one
            # result). Each sign is confirmed on its own track (class + image position), so one cannot block another.
            # Nothing tracked: only 1 frame in sign_idle_every_n is searched (the whole detection is cheap but not free on the Pi).
            self._sign_frame_n += 1
            idle_n = max(1, int(self.get_parameter('sign_idle_every_n').value))
            busy = bool(self._tracked_dets) or self.sign_tracker.tracks or (armed_payload_res is not None)
            run_signs = busy or idle_n <= 1 or (self._sign_frame_n % idle_n == 0)
            sign_dets = []
            if run_signs:
                try:
                    if self._sw('detect_stop_sign') or self._sw('detect_speed_signs') or self._sw('detect_traffic_lights'):
                        sign_dets = self.detect_signs_and_lights(sign_bgr, sign_gray, annotated)
                except Exception as e:  # noqa: BLE001
                    self._warn_sign_error(e)
                    sign_dets = []
                self._tracked_dets = [(d, 0) for d in sign_dets] + [(d, a + 1) for d, a in self._tracked_dets if a < int(self.get_parameter('sign_track_expire').value)
                                                                    and not any(n.kind == d.kind and abs(n.cx - d.cx) < 60 for n in sign_dets)]
                other_tag, other_x, other_y = None, 0.0, 0.0
                if any(self._sw(n) for n in ('detect_turn_signs', 'detect_parking_sign', 'detect_zebra', 'detect_cones', 'detect_payload')):
                    other_tag, other_x, other_y = self._detect_other_features(
                        sign_bgr, sign_gray, annotated, armed_payload_res=armed_payload_res, payload_already_ran=payload_armed)
                if other_tag:
                    od = sign_detect.Det(other_tag, 'OTHER', 0.0, 0.0, 0.0, 0.0, 1.0, other_x, other_y)
                    od.anywhere = True                 # no image position: one track per tag
                    sign_dets = sign_dets + [od]
            if not run_signs:
                confirmed = []
            elif self.enable_consensus:
                self.sign_tracker.match_px = float(self.get_parameter('sign_track_match_px').value)
                self.sign_tracker.expire = int(self.get_parameter('sign_track_expire').value)
                confirmed = self.sign_tracker.update(sign_dets)
            else:
                confirmed = sign_dets
            stop_conf = float(self.get_parameter('stop_min_confidence').value)
            for d in confirmed:
                if d.tag == 'STOP_SIGN' and d.score < stop_conf:
                    continue
                self.publish_detection(msg.header, d.tag, d.dist_m, d.lat_m)
        else:
            self.sign_tracker.update([])
            if armed_payload_res is not None:
                self.publish_detection(msg.header, armed_payload_res[0], armed_payload_res[1], armed_payload_res[2])

        # 3.5 Robust Ground Plane Lane & Line Following Detection
        if self.lane_enabled:
            lane_res = self.detect_lane_and_path(proc_bgr, proc_gray, annotated)
            lane_msg = Vector3()
            lane_msg.x = float(lane_res['lateral_error'])
            lane_msg.y = float(math.radians(lane_res['heading_error_deg']))
            lane_msg.z = 1.0 if (lane_res['left_found'] and lane_res['right_found']) else (0.5 if lane_res['detected'] else 0.0)
            self.lane_pub.publish(lane_msg)

        # 4. Telemetry Overlay & Debug Annotation Stream
        if self.publish_debug_image and annotated is not None:
            # Add status watermark
            status_text = f'ENV: {illum_status} | TRACKS: {len(self.sign_tracker.tracks)}'
            cv2.putText(annotated, status_text, (10, height - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
                debug_msg.header = msg.header
                self.debug_pub.publish(debug_msg)
            except Exception:
                pass

    def preprocess_adaptive(self, bgr_image):
        """
        Illumination-adaptive normalization & motion blur compensation:
        - Tunnel under-exposure -> Adaptive Gamma + CLAHE
        - Blinding sun / glare -> Highlight clipping & tone mapping
        - Skid-steer motion blur -> Laplacian sharpness unsharp masking
        """
        height, width = bgr_image.shape[:2]
        gray = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY)

        # 1. Luminance statistics via LAB color space
        lab = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2LAB)
        l_chan, a_chan, b_chan = cv2.split(lab)
        mean_l = float(np.mean(l_chan))
        std_l = float(np.std(l_chan))

        illum_status = "NORMAL"
        processed_bgr = bgr_image.copy()

        # Severe Under-Exposure (Dark Tunnel / Underpass: mean_l < 65)
        if mean_l < 65.0:
            illum_status = "TUNNEL_DARK"
            # Adaptive gamma expansion: gamma < 1 lifts dark pixels toward mid-grey ((L/255)^gamma = 0.5)
            gamma = max(0.35, math.log(0.5) / math.log(max(mean_l, 10.0) / 255.0))
            table = np.array([round(((i / 255.0) ** gamma) * 255.0) for i in range(256)], dtype=np.uint8)
            l_boost = cv2.LUT(l_chan, table)
            if self.clahe is not None:
                l_boost = self.clahe.apply(l_boost)
            lab_boost = cv2.merge([l_boost, a_chan, b_chan])
            processed_bgr = cv2.cvtColor(lab_boost, cv2.COLOR_LAB2BGR)
            gray = cv2.cvtColor(processed_bgr, cv2.COLOR_BGR2GRAY)

        # Severe Over-Exposure / Specular Glare (Direct Outdoor Sun: mean_l > 195)
        elif mean_l > 195.0:
            illum_status = "OUTDOOR_GLARE"
            # Highlight suppression tone-mapping
            l_suppressed = np.clip(l_chan.astype(np.float32) * 0.82, 0, 255).astype(np.uint8)
            lab_sup = cv2.merge([l_suppressed, a_chan, b_chan])
            processed_bgr = cv2.cvtColor(lab_sup, cv2.COLOR_LAB2BGR)
            gray = cv2.cvtColor(processed_bgr, cv2.COLOR_BGR2GRAY)

        # Harsh Partial Shadows / High Contrast Transition (std_l > 65)
        elif std_l > 65.0 and self.clahe is not None:
            illum_status = "PARTIAL_SHADOW"
            l_eq = self.clahe.apply(l_chan)
            lab_eq = cv2.merge([l_eq, a_chan, b_chan])
            processed_bgr = cv2.cvtColor(lab_eq, cv2.COLOR_LAB2BGR)
            gray = cv2.cvtColor(processed_bgr, cv2.COLOR_BGR2GRAY)

        # 2. Motion Blur & Jitter Compensation
        # Compute Laplacian variance as focus/sharpness metric
        lap_var = cv2.Laplacian(gray, cv2.CV_64F).var()
        if lap_var < 50.0:  # Blurry / jittered frame
            # Unsharp masking filter to restore high-frequency edges
            blurred = cv2.GaussianBlur(gray, (0, 0), 2.5)
            gray_sharp = cv2.addWeighted(gray, 2.0, blurred, -1.0, 0)
            gray = np.clip(gray_sharp, 0, 255).astype(np.uint8)

        return processed_bgr, gray, illum_status

    def decode_qr_multi_tier(self, gray, width: int, height: int, bgr_raw=None):
        hits = self.decode_qr_all_multi_tier(gray, width, height, bgr_raw=bgr_raw)
        if not hits:
            return None, 0.0, 0.0, None
        return hits[0]

    def decode_qr_all_multi_tier(self, gray, width: int, height: int, bgr_raw=None, is_crop: bool = False):
        """
        Multi-tier QR & AprilTag decoding pipeline (returns all unique decoded tags):
        Tier 1: Fast raw grayscale pyzbar.
        Tier 2: OpenCV QRCodeDetector fallback.
        Tier 3: LAB-CLAHE enhanced pyzbar.
        Tier 4: Dynamic Otsu binary thresholding.
        Tier 5: Scale Pyramid (2.0x upscaling for distant tags).
        Tier 6: Quadrilateral perspective rectification for tilted/oblique tags (up to 60°).
        Returns list of (tag, norm_x, norm_y, bbox_pts) sorted by largest-bbox first.
        """
        candidates = []

        def harvest_pyzbar(img, scale_factor=1.0, offset_x=0, offset_y=0):
            if not PYZBAR_AVAILABLE or pyzbar is None:
                return
            try:
                decoded = pyzbar.decode(img, symbols=[pyzbar.ZBarSymbol.QRCODE])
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

        # Tier 1b: Contour-guided ROI harvesting (handles distant, elevated or small tags)
        try:
            edges = cv2.Canny(gray, 50, 150)
            cnts, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for c in cnts:
                bx, by, bw, bh = cv2.boundingRect(c)
                if 25 <= bw <= width * 0.8 and 25 <= bh <= height * 0.8:
                    pad = 12
                    x1 = max(0, bx - pad)
                    y1 = max(0, by - pad)
                    x2 = min(width, bx + bw + pad)
                    y2 = min(height, by + bh + pad)
                    roi = gray[y1:y2, x1:x2]
                    harvest_pyzbar(roi, scale_factor=1.0, offset_x=x1, offset_y=y1)
                    if bw < 80 or bh < 80:
                        roi_2x = cv2.resize(roi, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
                        harvest_pyzbar(roi_2x, scale_factor=0.5, offset_x=x1, offset_y=y1)
        except Exception:
            pass

        # Tier 2: OpenCV QRCodeDetector fallback
        if self.qr_detector is not None:
            try:
                data, bbox, _ = self.qr_detector.detectAndDecode(gray)
                if not data and height >= 200 and not is_crop:
                    data, bbox, _ = self.qr_detector.detectAndDecode(gray[0:self._ground_row(width, height, 1.09), :])
                if data and bbox is not None:
                    pts = bbox.reshape(-1, 2)
                    x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
                    cx = (x + w / 2.0 - width / 2.0) / (width / 2.0)
                    cy = (y + h / 2.0 - height / 2.0) / (height / 2.0)
                    candidates.append((w * h, data.strip(), float(cx), float(cy), pts.astype(np.int32)))
            except Exception:
                pass

        # Tier 3: CLAHE Equalization
        if self.clahe is not None:
            enhanced = self.clahe.apply(gray)
            harvest_pyzbar(enhanced)

        # Tier 4: Otsu dynamic thresholding
        _, otsu = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        harvest_pyzbar(otsu)

        # Tier 5: Multi-Scale Upper-Center Pyramid for distant/oblique tags
        if height >= 200 and width >= 200:
            roi_y1, roi_y2 = 0, height if is_crop else self._ground_row(width, height, 0.78)
            roi_x1, roi_x2 = (0, width) if is_crop else (width // 12, 11 * width // 12)
            roi = gray[roi_y1:roi_y2, roi_x1:roi_x2]
            upscaled = cv2.resize(roi, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
            harvest_pyzbar(upscaled, scale_factor=0.5, offset_x=roi_x1, offset_y=roi_y1)
            if self.clahe is not None:
                harvest_pyzbar(self.clahe.apply(upscaled), scale_factor=0.5, offset_x=roi_x1, offset_y=roi_y1)

        # Tier 6: Quadrilateral Perspective Rectification for Oblique Tags
        if not candidates and bgr_raw is not None and self.enable_homography:
            rectified_tag = self.rectify_and_decode_quads(gray, width, height)
            if rectified_tag:
                candidates.append(rectified_tag)

        if not candidates:
            return []

        # Deduplicate by tag string, keeping largest bbox per unique tag
        candidates.sort(key=lambda c: c[0], reverse=True)
        seen = set()
        out = []
        for area, data, cx, cy, pts in candidates:
            if data not in seen:
                seen.add(data)
                out.append((data, cx, cy, pts))
        return out

    def _decode_qr_roi(self, gray, width, height, bgr_raw=None):
        """QR decoding only inside candidate boxes (dense black/white texture blocks found on a reduced copy), not on the whole frame.
        When no candidate box gives a code, the whole frame is decoded on 1 frame in qr_full_every_n (a small or low-contrast code that stage 1
        misses is still found). Returns the same list as decode_qr_all_multi_tier, with positions normalised to the FULL frame."""
        self._qr_frame_n += 1
        self._qr_stats[0] += 1
        n_full = max(1, int(self.get_parameter('qr_full_every_n').value))
        boxes = sign_detect.qr_candidate_boxes(gray)
        hits = {}
        if boxes:
            self._qr_stats[1] += 1
            for x0, y0, x1, y1 in boxes:
                ch, cw = y1 - y0, x1 - x0
                if cw < 16 or ch < 16:
                    continue
                self._qr_stats[2] += cw * ch / float(width * height)
                crop_bgr = bgr_raw[y0:y1, x0:x1] if bgr_raw is not None else None
                for tag, nx, ny, pts in self.decode_qr_all_multi_tier(gray[y0:y1, x0:x1], cw, ch, crop_bgr, is_crop=True):
                    px = nx * cw / 2.0 + cw / 2.0 + x0
                    py = ny * ch / 2.0 + ch / 2.0 + y0
                    if pts is not None:
                        pts = np.asarray(pts, dtype=np.int32).reshape(-1, 2) + np.array([x0, y0], np.int32)
                    hits.setdefault(tag, (tag, (px - width / 2.0) / (width / 2.0), (py - height / 2.0) / (height / 2.0), pts))
        if not hits and self._qr_frame_n % n_full == 0:
            return self.decode_qr_all_multi_tier(gray, width, height, bgr_raw)
        return list(hits.values())

    def rectify_and_decode_quads(self, gray, width: int, height: int):
        """
        Finds perspective-distorted quadrilateral regions (e.g. tilted at 45°-60° angles)
        and warps them to canonical square coordinate frame before decoding.
        """
        if not PYZBAR_AVAILABLE or pyzbar is None:
            return None
        try:
            edges = cv2.Canny(gray, 50, 150)
            cnts, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts:
                area = cv2.contourArea(cnt)
                if area < 1600:
                    continue
                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)
                if len(approx) == 4 and cv2.isContourConvex(approx):
                    pts = approx.reshape(4, 2).astype(np.float32)
                    # Order corners: top-left, top-right, bottom-right, bottom-left
                    s = pts.sum(axis=1)
                    diff = np.diff(pts, axis=1)
                    tl = pts[np.argmin(s)]
                    br = pts[np.argmax(s)]
                    tr = pts[np.argmin(diff)]
                    bl = pts[np.argmax(diff)]
                    ordered = np.array([tl, tr, br, bl], dtype=np.float32)

                    # Canonical square 200x200
                    canonical = np.array([[0, 0], [200, 0], [200, 200], [0, 200]], dtype=np.float32)
                    M = cv2.getPerspectiveTransform(ordered, canonical)
                    warped = cv2.warpPerspective(gray, M, (200, 200))

                    # Attempt decode on canonical warped square
                    decoded = pyzbar.decode(warped, symbols=[pyzbar.ZBarSymbol.QRCODE])
                    for obj in decoded:
                        tag_str = obj.data.decode('utf-8').strip()
                        x, y, w, h = cv2.boundingRect(approx)
                        cx = (x + w / 2.0 - width / 2.0) / (width / 2.0)
                        cy = (y + h / 2.0 - height / 2.0) / (height / 2.0)
                        return (area, tag_str, float(cx), float(cy), approx.astype(np.int32))
        except Exception:
            pass
        return None

    def _sign_cfg(self):
        """SignConfig from the live parameters (read every frame: tuning takes effect at once)."""
        gp = self.get_parameter
        return sign_detect.SignConfig(
            sign_red_min_val=gp('sign_red_min_val').value,
            sign_min_px=gp('sign_min_px').value,
            sign_min_dist_m=gp('sign_min_dist_m').value,
            sign_max_dist_m=gp('sign_max_dist_m').value,
            sign_height_min_m=gp('sign_height_min_m').value,
            sign_height_max_m=gp('sign_height_max_m').value,
            sign_range_basis_m=gp('sign_range_basis_m').value,
            detect_stop_sign=self._sw('detect_stop_sign'),
            detect_speed_signs=self._sw('detect_speed_signs'),
            detect_traffic_lights=self._sw('detect_traffic_lights'),
            stop_size_m=gp('stop_size_m').value,
            stop_min_score=gp('stop_min_score').value,
            stop_min_solidity=gp('stop_min_solidity').value,
            stop_min_red_fill=gp('stop_min_red_fill').value,
            stop_min_white=gp('stop_min_white').value,
            speed_size_m=gp('speed_size_m').value,
            ring_min_circularity=gp('ring_min_circularity').value,
            ring_max_red_fill=gp('ring_max_red_fill').value,
            ring_min_white=gp('ring_min_white').value,
            speed_digit_min_px=gp('speed_digit_min_px').value,
            speed_digit_min_corr=gp('speed_digit_min_corr').value,
            speed_digit_margin=gp('speed_digit_margin').value,
            light_min_sat=gp('light_min_sat').value,
            light_min_val=gp('light_min_val').value,
            light_lens_m=gp('light_lens_m').value,
            light_min_lens_px=gp('light_min_lens_px').value,
            light_max_dist_m=gp('light_max_dist_m').value,
            light_height_min_m=gp('light_height_min_m').value,
            light_height_max_m=gp('light_height_max_m').value,
            light_housing_dark_v=gp('light_housing_dark_v').value,
            light_housing_dark_frac=gp('light_housing_dark_frac').value,
            light_slot_check=gp('light_slot_check').value,
            light_max_cross=gp('light_max_cross').value,
            light_min_fill=gp('light_min_fill').value,
            light_lens_min_v=gp('light_lens_min_v').value,
            light_min_contrast=gp('light_min_contrast').value,
            sign_stage1_scale=gp('sign_stage1_scale').value,
            sign_track_match_px=gp('sign_track_match_px').value,
            sign_track_expire=gp('sign_track_expire').value,
            sign_annotate_rejects=gp('sign_annotate_rejects').value,
        )

    def detect_signs_and_lights(self, bgr_image, gray_image, annotated=None):
        """STOP signs, speed-limit signs and traffic lights of one frame as a LIST of sign_detect.Det (every one with its own position).
        Two stages: cheap coloured candidate boxes on a half-size copy, then the shape / digit / housing tests only inside those boxes (full
        resolution crops). Boxes of last frame's detections are searched first (hints). Independent of the other features: a sign in view cannot
        hide a lamp. Draws candidate boxes (grey), rejected candidates (grey, reason) and detections on `annotated`."""
        cfg = self._sign_cfg()
        h, w = bgr_image.shape[:2]
        fx = float(self.focal_length) if self.focal_length > 1.0 else (w / 2.0) / math.tan(CAMERA_HFOV / 2.0)
        hints = [(d.kind, (max(0, int(d.cx - 0.9 * d.w - 10)), max(0, int(d.cy - 0.9 * d.h - 10)), min(w, int(d.cx + 0.9 * d.w + 10)),
                           min(h, int(d.cy + 0.9 * d.h + 10)))) for d, age in self._tracked_dets if age <= 1]
        info = {}
        dets, rejects = sign_detect.detect_signs_and_lights(
            bgr_image, cfg, fx, float(self.get_parameter('camera_pitch_rad').value), float(self.get_parameter('camera_z_m').value),
            self._ground_row(w, h, float(self.get_parameter('sign_red_ground_cut_m').value)), self._ground_row(w, h, 1.82), gray=gray_image,
            info=info, hints=hints)
        self._sign_stats[0] += 1
        self._sign_stats[1] += info.get('stage2_px', 0) / float(max(1, info.get('frame_px', 1)))
        if annotated is not None:
            for x0, y0, x1, y1 in info.get('red_boxes', []) + info.get('lamp_boxes', []):
                cv2.rectangle(annotated, (x0, y0), (x1, y1), (110, 110, 110), 1)
        sign_detect.draw(annotated, dets, rejects, cfg)
        return dets

    def detect_traffic_signs_and_signals(self, bgr_image, annotated=None):
        """Backward-compatible wrapper for verification suites returning just the sign string."""
        gray = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY)
        tag, _, _ = self.detect_traffic_features_and_signs(bgr_image, gray, annotated)
        return tag

    def detect_traffic_features_and_signs(self, bgr_image, gray_image, annotated=None):
        """One-result view (legacy): STOP, speed limit, lamp (best first), else the first of the other features."""
        try:
            dets = self.detect_signs_and_lights(bgr_image, gray_image, annotated)
        except Exception as e:  # noqa: BLE001
            self._warn_sign_error(e)
            dets = []
        order = {'STOP': 0, 'SPEED': 1, 'LIGHT': 2}
        if dets:
            d = sorted(dets, key=lambda q: (order[q.kind], -q.score))[0]
            return d.tag, d.dist_m, d.lat_m
        return self._detect_other_features(bgr_image, gray_image, annotated)

    def _warn_sign_error(self, e):
        now = time.monotonic()
        if now - self._sign_err_warned > 5.0:
            self._sign_err_warned = now
            self.get_logger().warn(f'sign detection raised {type(e).__name__}: {e} (this frame gives no sign events)')

    def _detect_other_features(self, bgr_image, gray_image, annotated=None, armed_payload_res=None, payload_already_ran=False):
        """
        Comprehensive multi-aspect traffic sign, signal, marker, & hazard detection:
        1. Directional Turn Arrows (ARROW_LEFT, ARROW_RIGHT) on Blue/Yellow/White boards
        2. Traffic Signal Lights (TRAFFIC_LIGHT_RED, TRAFFIC_LIGHT_AMBER, TRAFFIC_LIGHT_GREEN)
        3. Red STOP Sign (prominent octagon/circle with area >= 3800, circularity > 0.65)
        4. Speed Limit Sign (Red outer ring + inner white disc)
        5. Parking Bay & 'P' Sign (SIGN_PARKING, PARKING_BAY)
        6. Zebra Pedestrian Crossing (alternating high-contrast stripes on lower ground ROI)
        7. Grasping Payload Target Object (PAYLOAD_OBJECT) en-route for manipulator
        8. Traffic Cones (TRAFFIC_CONE)
        """
        try:
            hsv = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2HSV)
            height, width = bgr_image.shape[:2]
            # ARMED payload check runs FIRST, on every frame: it sits at the end of this chain, and any earlier return (a false STOP /
            # ZEBRA / lamp read) skipped it, which starved the lock to 1-3 frames/s with several objects in view (S4b 2 objects, 2026-12-02).
            payload_on = self.arm_enabled and self._sw('detect_payload')
            payload_armed = payload_on and payload_mode(self.planner_paused) == 'ARMED'
            if payload_already_ran:
                payload_first = armed_payload_res
            elif payload_armed:
                payload_first = self._payload_branch(bgr_image, width, height, annotated)
            else:
                payload_first = None

            # ---------------------------------------------------------
            # 1. Directional Turn Arrows (Turn Left / Turn Right)
            # ---------------------------------------------------------
            # Blue signboards
            lower_blue = np.array([95, 100, 40])     # V floor 60 -> 40: a shaded blue P board read V ~55 after the white balance (Block 4 sim)
            upper_blue = np.array([140, 255, 255])
            # Turn signs are KEPT but OFF on the real rover (detect_turn_signs false). To use them: detect_turn_signs: true in rover_params.yaml.
            # The 'P' parking sign shares this blue-board pass but has its own switch detect_parking_sign (Block 4, 2026-12-23).
            if self._sw('detect_turn_signs') or self._sw('detect_parking_sign'):
                mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)
                mask_blue[self._ground_row(width, height, 1.39):, :] = 0
                cnts_blue, _ = cv2.findContours(mask_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            else:
                cnts_blue = []
            cnts_blue = sorted(cnts_blue, key=cv2.contourArea, reverse=True)
            # A ground-standing blue object (barrel_1: phantom ARROW in S9 e00 2026-12-01, the rover left the carpet) is not a sign.
            # If the blob bottom is below the horizon, the ground range of that row gives the height an object standing there
            # would need for this blob; a plausible height (<= sign_ground_obj_max_h_m) = ground object. A pole-mounted board
            # (bottom above, or only just below, the camera) needs an implausible height and is kept.
            fx_s = float(self.focal_length) if self.focal_length > 1.0 else (width / 2.0) / math.tan(CAMERA_HFOV / 2.0)
            pitch_s = float(self.get_parameter('camera_pitch_rad').value)
            cam_z_s = float(self.get_parameter('camera_z_m').value)
            max_obj_h = float(self.get_parameter('sign_ground_obj_max_h_m').value)
            pole_blue_cnts = []
            for cnt in cnts_blue:
                area = cv2.contourArea(cnt)
                if area < 450:
                    continue
                x, y, w, h = cv2.boundingRect(cnt)
                aspect_ratio = float(w) / float(h)
                if not (0.50 <= aspect_ratio <= 2.2):
                    continue
                below = pitch_s + math.atan((y + h - height / 2.0) / fx_s)      # ray to the blob bottom, rad below horizontal
                if below > 1e-3 and h * (cam_z_s / math.tan(below)) / fx_s <= max_obj_h:
                    continue
                pole_blue_cnts.append((cnt, area, x, y, w, h, aspect_ratio))

            for cnt, area, x, y, w, h, aspect_ratio in (pole_blue_cnts if self._sw('detect_turn_signs') else []):
                norm_x = (x + w / 2.0 - width / 2.0) / (width / 2.0)
                norm_y = (y + h / 2.0 - height / 2.0) / (height / 2.0)

                hull = cv2.convexHull(cnt)
                solidity = area / (cv2.contourArea(hull) + 1e-5)
                peri = cv2.arcLength(cnt, True)
                approx = cv2.approxPolyDP(cnt, 0.04 * peri, True)

                # Case A: Cut-out arrow silhouette (polygon concavity)
                if area >= 1500 and (0.60 <= solidity <= 0.88) and (5 <= len(approx) <= 9):
                    M = cv2.moments(cnt)
                    if M['m00'] > 0:
                        cx = M['m10'] / M['m00']
                        box_cx = x + w / 2.0
                        direction = 'ARROW_LEFT' if cx > box_cx else 'ARROW_RIGHT'
                        if annotated is not None:
                            cv2.drawContours(annotated, [approx], -1, (0, 255, 255), 3)
                            cv2.putText(annotated, f'SIGN: {direction}', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                        dist_m, lat_m = self._estimate_sign_distance(0.35, h, norm_x, width)
                        return direction, dist_m, lat_m

                # Case B: Solid blue square/board enclosing a horizontal hole-free white arrow symbol (distinct from tall/holed 'P')
                if 0.68 <= solidity <= 1.0 and 0.60 <= aspect_ratio <= 1.55:
                    pad_x, pad_y = max(2, int(w * 0.12)), max(2, int(h * 0.12))
                    if w > 2 * pad_x + 4 and h > 2 * pad_y + 4:
                        inner_hsv = hsv[y + pad_y:y + h - pad_y, x + pad_x:x + w - pad_x]
                        # White symbol on blue board stays low-saturation even when shaded (V >= 65)
                        mask_inner_w = cv2.inRange(inner_hsv, np.array([0, 0, 65]), np.array([180, 90, 255]))
                        cnts_iw, hier_iw = cv2.findContours(mask_inner_w, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
                        if cnts_iw and hier_iw is not None:
                            top_indices = [idx for idx, hr in enumerate(hier_iw[0]) if hr[3] == -1]
                            if top_indices:
                                best_idx = max(top_indices, key=lambda idx: cv2.contourArea(cnts_iw[idx]))
                                has_hole = (hier_iw[0][best_idx][2] != -1)
                                c_iw = cnts_iw[best_idx]
                                area_iw = cv2.contourArea(c_iw)
                                sol_iw = area_iw / (cv2.contourArea(cv2.convexHull(c_iw)) + 1e-5)
                                approx_iw = cv2.approxPolyDP(c_iw, 0.03 * cv2.arcLength(c_iw, True), True)
                                ix, iy, iw, ih = cv2.boundingRect(c_iw)
                                if (
                                    not has_hole
                                    and iw >= ih * 0.90
                                    and area_iw > 0.08 * (w * h)
                                    and (0.45 <= sol_iw <= 0.88)
                                    and (4 <= len(approx_iw) <= 10)
                                ):
                                    M_iw = cv2.moments(c_iw)
                                    if M_iw['m00'] > 0:
                                        cx_iw = M_iw['m10'] / M_iw['m00']
                                        third = max(1, iw // 3)
                                        l_col = mask_inner_w[iy:iy + ih, ix:ix + third]
                                        r_col = mask_inner_w[iy:iy + ih, ix + iw - third:ix + iw]
                                        l_span = int((l_col > 0).any(axis=1).sum())
                                        r_span = int((r_col > 0).any(axis=1).sum())
                                        left_score = ((l_span - r_span) / max(1.0, float(ih))) + 2.0 * (
                                            (cx_iw - (ix + iw / 2.0)) / max(1.0, float(iw))
                                        )
                                        direction = 'ARROW_LEFT' if left_score > 0.0 else 'ARROW_RIGHT'
                                        if annotated is not None:
                                            cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 255), 3)
                                            cv2.putText(annotated, f'SIGN: {direction}', (x, max(y - 10, 20)),
                                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                                        dist_m, lat_m = self._estimate_sign_distance(0.35, h, norm_x, width)
                                        return direction, dist_m, lat_m

            # STOP / speed-limit signs and traffic lights are detected by sign_detect.py (independent of this chain, every frame).

            # ---------------------------------------------------------
            # 4. Parking Zone Sign ('P' on a blue square board; Block 4 2026-12-23: own switch, letter with a counter hole, bearing ray)
            # ---------------------------------------------------------
            for cnt, area, x, y, w, h, aspect_ratio in (pole_blue_cnts if self._sw('detect_parking_sign') else []):
                if 900 < area < 40000 and 0.75 <= aspect_ratio <= 1.30:
                    if sign_detect.parking_letter(gray_image[y:y + h, x:x + w]):
                        if annotated is not None:
                            cv2.rectangle(annotated, (x, y), (x + w, y + h), (255, 100, 0), 3)
                            cv2.putText(annotated, 'SIGN: PARKING', (x, max(y - 10, 20)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 100, 0), 2)
                        # (x, y) = bearing ray (x = 1): the state machine takes the range from the LiDAR pole (no image-size range)
                        return 'SIGN_PARKING', 1.0, -(x + w / 2.0 - width / 2.0) / fx_s

            # ---------------------------------------------------------
            # 5. Zebra Pedestrian Crossing (Alternating Stripes in Lower ROI)
            # ---------------------------------------------------------
            ground_y = int(height * 0.60)
            cnts_ground = []
            if self._sw('detect_zebra'):
                ground_gray = gray_image[ground_y:, :]
                _, ground_bin = cv2.threshold(ground_gray, 175, 255, cv2.THRESH_BINARY)
                cnts_ground, _ = cv2.findContours(ground_bin, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            stripe_count = 0
            for cnt in cnts_ground:
                area = cv2.contourArea(cnt)
                if 600 < area < 25000:
                    x, y, w, h = cv2.boundingRect(cnt)
                    aspect = float(w) / float(h)
                    if aspect > 1.8:  # Horizontal transverse stripe
                        stripe_count += 1
            if stripe_count >= 3:
                if annotated is not None:
                    cv2.putText(annotated, 'FEATURE: ZEBRA_CROSSING', (width // 4, height - 30),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
                return 'ZEBRA_CROSSING', 0.0, 0.8

            # ---------------------------------------------------------
            # 7. Grasping Payload Target Object (IDLE: coarse and cheap, ARMED: full pipeline; see _payload_branch)
            # ---------------------------------------------------------
            res_payload = payload_first if payload_armed else (self._payload_branch(bgr_image, width, height, annotated) if payload_on else None)
            if res_payload is not None:
                return res_payload

            # ---------------------------------------------------------
            # 8. Traffic Cones (Orange Vertical Triangular Profile)
            # ---------------------------------------------------------
            lower_orange = np.array([6, 140, 100])
            upper_orange = np.array([24, 255, 255])
            cnts_cone = []
            if self._sw('detect_cones'):
                mask_cone = cv2.inRange(hsv, lower_orange, upper_orange)
                cnts_cone, _ = cv2.findContours(mask_cone, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for cnt in cnts_cone:
                area = cv2.contourArea(cnt)
                if 1500 < area < 20000:
                    x, y, w, h = cv2.boundingRect(cnt)
                    aspect = float(h) / float(w)
                    if 1.1 <= aspect <= 2.8:
                        norm_x = (x + w / 2.0 - width / 2.0) / (width / 2.0)
                        norm_y = (y + h / 2.0 - height / 2.0) / (height / 2.0)
                        if annotated is not None:
                            cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 140, 255), 2)
                            cv2.putText(annotated, 'CONE', (x, max(y - 5, 15)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 140, 255), 2)
                        return 'TRAFFIC_CONE', norm_x, norm_y

        except Exception as e:  # noqa: BLE001
            self._warn_sign_error(e)       # was a silent pass: an exception here meant zero sign events with no trace in the log
        return None, 0.0, 0.0

    def _payload_branch(self, bgr_image, width, height, annotated):
        """Payload shape check (payload_shape.py), timed per mode. IDLE runs on 1 frame in payload_idle_every_n; ARMED runs on every frame."""
        mode = payload_mode(self.planner_paused)
        self._tm_frames[mode] += 1
        res = None
        if mode == 'ARMED' or self._frame_count % max(1, int(self.get_parameter('payload_idle_every_n').value)) == 0:
            t0 = time.perf_counter()
            try:
                res = self._payload_run(mode, bgr_image, width, height, annotated)
            finally:
                self._tm[mode][0] += time.perf_counter() - t0
                self._tm[mode][1] += 1
        self._log_payload_timing()
        return res

    def _payload_run(self, mode, bgr_image, width, height, annotated):
        armed = mode == 'ARMED'
        scale = 1.0 if armed else float(self.get_parameter('payload_idle_scale').value)
        gp = self.get_parameter
        win = None
        if armed:
            work, img_w, img_h = bgr_image, width, height
            if self._last_box is not None:
                m = int(gp('payload_roi_margin_px').value)
                bx, by, bw, bh = self._last_box
                win = (max(0, bx - m), max(0, by - m), min(width, bx + bw + m), min(height, by + bh + m))
        else:
            work = cv2.resize(bgr_image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            img_h, img_w = work.shape[:2]
        arm_polys = []
        ex_polys = None
        if self.arm_joints is not None:          # IDLE too: the stowed arm is red and, straight ahead, can hide the payload at range
            arm_polys = arm_mask_polygon(self.arm_joints, self._cam_params(width, height)) or []
            ex_polys = [np.asarray(pl) * scale for pl in arm_polys] or None
        self_polys = self._self_polys(width, height, scale)
        fx_w = float(self.focal_length) * scale if self.focal_length > 1.0 else (img_w / 2.0) / math.tan(CAMERA_HFOV / 2.0)
        cam = CameraModel(fx=fx_w, img_w=img_w, img_h=img_h, pitch=float(gp('camera_pitch_rad').value),
                          cam_z=float(gp('camera_z_m').value), cam_x=float(gp('camera_x_m').value),
                          cam_y=float(gp('camera_y_m').value), cam_yaw=float(gp('camera_yaw_rad').value),
                          arm_base_x=float(gp('arm_base_x_m').value), arm_base_z=float(gp('arm_base_z_m').value))
        prm = PayloadParams(
            radius_m=float(gp('payload_radius_m').value), height_m=float(gp('payload_height_m').value),
            base_z_m=float(gp('payload_base_z_m').value), w_range_m=tuple(gp('payload_w_range_m').value),
            h_range_m=tuple(gp('payload_h_range_m').value), ped_max_w_m=float(gp('payload_ped_max_w_m').value),
            min_area_px=float(gp('payload_min_area_px' if armed else 'payload_idle_min_area_px').value) * scale * scale,
            ground_thr=float(gp('payload_ground_thr').value), min_score=float(gp('payload_min_score').value),
            hue_ranges=tuple(int(v) for v in gp('payload_hue_ranges').value), hue_min_sat=int(gp('payload_min_sat').value),
            colour_weight=float(gp('payload_colour_weight').value), tape_width_m=float(gp('payload_tape_width_m').value))
        # ALL accepted candidates, best score first (multi-object pick uses the whole list); the best one is published as before
        cands_all = detect_payloads(work, cam, prm, roi=win, exclude_polys=ex_polys, self_polys=self_polys,
                                    deck_polys=None if self_polys is None else getattr(self, '_deck_polys_cache', None))
        if armed and self.grasp_lock is not None and len(cands_all) > 1:
            # one object at a time: while a lock is fresh only the candidate at the locked position counts; every other object in view is
            # ignored (it must not move the lock, the search window or the published target)
            now_l = self.get_clock().now().nanoseconds * 1e-9
            if now_l - self.grasp_lock[1] < float(self.get_parameter('payload_lock_hold_s').value):
                gate = float(self.get_parameter('grasp_stable_tol_m').value) + 0.10
                near = [c for c in cands_all if math.dist(c['pos'], self.grasp_lock[0]) <= gate + c['row_m']]
                self.get_logger().info(f'Payload: {len(cands_all)} candidates in view, {len(near)} at the locked object, others ignored.', throttle_duration_sec=3.0)
                cands_all = near
        self._payload_cands = cands_all
        payload_seen = False
        found = False
        for cand in cands_all:
            x, y, w, h = cand['payload_box']
            norm_x = (x + w / 2.0 - img_w / 2.0) / (img_w / 2.0)
            norm_y = (y + h / 2.0 - img_h / 2.0) / (img_h / 2.0)
            found = True
            fx0, fy0, fw0, fh0 = cand['full_box']                     # object incl. its support: the next ARMED window must reach the foot
            cand_box = (int(fx0 / scale), int(fy0 / scale), int(fw0 / scale), int(fh0 / scale))
            if not armed:
                # IDLE: coarse detection only, no size or stability gate, no lock
                self._publish_payload_target(cand)
                return 'PAYLOAD_OBJECT', norm_x, norm_y
            self.get_logger().info(
                f"Payload candidate: blob {w}x{h} px at row {y + h}, depth {cand['depth_m']:.2f} m, "
                f"size {cand['w_m']:.3f} x {cand['h_m']:.3f} m", throttle_duration_sec=1.0)
            # Latch: an object that already passed size + stability stays the target while it keeps the same position.
            # The raised arm merges with the blob during the last 0.5 m and spoils the measured size, not the position.
            now_s = self.get_clock().now().nanoseconds * 1e-9
            if (self.grasp_lock is not None and now_s - self.grasp_lock[1] < float(self.get_parameter('payload_lock_hold_s').value) and
                    math.dist(cand['pos'], self.grasp_lock[0]) <=
                    float(self.get_parameter('grasp_stable_tol_m').value) + cand['row_m'] + 0.05):
                self.grasp_lock = (cand['pos'], now_s)
                self._last_box = cand_box
                self._publish_payload_target(cand)
                return 'PAYLOAD_OBJECT', norm_x, norm_y
            # A new lock forms only while the predicted arm mask stays clear of the blob (from the measured joint angles, camera mount and
            # pinhole projection): arm pixels next to the blob merge with it and spoil its size. Any arm pose is allowed otherwise.
            if arm_polys and rect_touches_polys((x, y, w, h), arm_polys, margin_px=6.0):
                self.get_logger().info('Payload lock refused: the arm is next to the blob in the image.', throttle_duration_sec=2.0)
                continue
            ok, why = size_gate_range(cand['w_m'], cand['h_m'],
                                      tuple(self.get_parameter('grasp_size_w_range_m').value),
                                      tuple(self.get_parameter('grasp_size_h_range_m').value),
                                      float(self.get_parameter('gripper_opening_m').value))
            if not ok:
                self.get_logger().info(f'Payload candidate rejected (size): {why}', throttle_duration_sec=2.0)
                continue
            payload_seen = True
            self._last_box = cand_box        # the search window follows only an object that passed the size gate (a rejected one must not hide the others)
            if not self.grasp_tracker.update(cand['pos'], cand['row_m']):
                self.get_logger().info(
                    f'Payload candidate not stable yet ({self.grasp_tracker.count}/{self.grasp_tracker.frames} frames)',
                    throttle_duration_sec=2.0)
                break
            self.get_logger().info(f"Payload locked at ({cand['pos'][0]:.2f}, {cand['pos'][1]:.2f}) m, arm stowed.", throttle_duration_sec=2.0)
            self.grasp_lock = (cand['pos'], now_s)
            self._publish_payload_target(cand)
            if annotated is not None:
                cv2.rectangle(annotated, (x, y), (x + w, y + h), (0, 255, 128), 3)
                cv2.putText(annotated, 'TARGET: PAYLOAD_OBJECT', (x, max(y - 10, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 128), 2)
            return 'PAYLOAD_OBJECT', norm_x, norm_y
        if not payload_seen and not (found and self.grasp_lock is not None):
            self._last_box = None
        if armed and not payload_seen:
            self.grasp_tracker.reset()
        return None

    def _mask_arm(self, bgr, gray):
        """Copies of the frame with the predicted arm (forward kinematics of /arm_feedback) painted neutral grey, so the red
        gripper/link in view is never read as a sign or a lamp (S9 2026-12-01: the unstowed arm read as SPEED_LIMIT_50 at 2.2 m).
        No arm feedback yet = the frame unchanged."""
        if self.arm_joints is None:
            return bgr, gray
        h, w = bgr.shape[:2]
        # The servos (and the Gazebo joint controllers) lag the reported angles, so a moving arm is still in view after its
        # reported pose has left it: mask every pose of the last sign_arm_hist_s, widened by sign_arm_mask_pad_px (the gripper
        # palm is wider than the link model).
        cp = self._cam_params(w, h)
        cp['pad_px'] = int(self.get_parameter('sign_arm_mask_pad_px').value)
        t_min = time.monotonic() - float(self.get_parameter('sign_arm_hist_s').value)
        poses = {j for t, j in self._arm_hist if t >= t_min} or {tuple(self.arm_joints)}
        polys = [pl for j in poses for pl in (arm_mask_polygon(list(j), cp) or [])]
        if not polys:
            return bgr, gray
        bgr, gray = bgr.copy(), gray.copy()
        for pl in polys:                     # one call per polygon: a single fillPoly of overlapping polygons leaves the overlaps unfilled
            pts = [np.round(np.asarray(pl)).astype(np.int32)]
            cv2.fillPoly(bgr, pts, (128, 128, 128))
            cv2.fillPoly(gray, pts, 128)
        return bgr, gray

    def _self_polys(self, width, height, scale):
        """Image polygons (working-image px) of the rover's own deck and rim walls in the top camera view, or None when the parameter is off;
        also sets _deck_polys_cache (where the payloads set down on the deck may appear). Cached per (image size, scale, camera mount, deck load)."""
        if not self.get_parameter('payload_self_mask').value:
            return None
        cp = self._cam_params(width, height)
        load = tuple(self.deck_load.boxes) if self.deck_load is not None else ()
        key = (width, height, scale, cp['fx'], cp['pitch'], cp['cam_pos'], cp['yaw'], load)
        if getattr(self, '_self_polys_key', None) != key:
            rim = None
            if geo('deck_rim_enabled', True):
                rim = {'height': geo('deck_rim_height', 0.03), 'front_height': geo('deck_rim_front_height', 0.015),
                       'thickness': geo('deck_rim_thickness', 0.005), 'x_min': geo('deck_rim_x_min', 0.255),
                       'x_max': geo('deck_rim_x_max', 0.375), 'y_inner': geo('deck_rim_y_inner', 0.11)}
            polys = body_self_polygons(cp, geo('chassis_length', 0.75), geo('chassis_width', 0.45), cp['arm_base'][2], rim)
            self._deck_polys_cache = [np.asarray(pl) * scale for pl in (box_polygon(cp, *b) for b in load) if pl]
            self._self_polys_cache = [np.asarray(pl) * scale for pl in polys] or None
            self._self_polys_key = key
        return self._self_polys_cache

    def _cam_params(self, width, height):
        gp = self.get_parameter
        fx = float(self.focal_length) if self.focal_length > 1.0 else (width / 2.0) / math.tan(CAMERA_HFOV / 2.0)
        return {'fx': fx, 'cx': width / 2.0, 'cy': height / 2.0, 'pitch': float(gp('camera_pitch_rad').value),
                'cam_pos': (float(gp('camera_x_m').value), float(gp('camera_y_m').value), float(gp('camera_z_m').value)),
                'yaw': float(gp('camera_yaw_rad').value),
                'arm_base': (float(gp('arm_base_x_m').value), 0.0, float(gp('arm_base_z_m').value)),
                'pad_px': int(gp('arm_mask_pad_px').value)}

    def _publish_payload_target(self, cand):
        msg = PointStamped()
        st = getattr(self, '_img_stamp', None)      # the stamp of the image the target comes from (not the publish time: the frame is late)
        msg.header.stamp = st if (st is not None and (st.sec or st.nanosec)) else self.get_clock().now().to_msg()
        msg.header.frame_id = 'arm_base_link'
        msg.point.x, msg.point.y, msg.point.z = [float(v) for v in cand['pos']]
        self.payload_pub.publish(msg)

    def _ground_row(self, width, height, dist_m):
        """Image row where flat ground `dist_m` ahead of the camera appears (clamped to the image). Rows below it show ground nearer than
        dist_m. Row cut-offs are set by ground distance, not by a fraction of the image height, so they follow the camera's FOV and pitch:
        the old fractions 0.80 / 0.70 / 0.65 / 0.60 were ground at 0.78 / 1.09 / 1.39 / 1.82 m for the 85 deg 640x480 camera, and at
        640x360 / 65 deg 0.65 of the height cut the STOP sign (down to 1.2 m) in two."""
        fx = float(self.focal_length) if self.focal_length > 1.0 else (width / 2.0) / math.tan(CAMERA_HFOV / 2.0)
        below = math.atan2(float(self.get_parameter('camera_z_m').value), max(dist_m, 1e-3))
        row = height / 2.0 + fx * math.tan(below - float(self.get_parameter('camera_pitch_rad').value))
        return int(max(0, min(height, round(row))))

    def _estimate_sign_distance(self, phys_height_m: float, px_h: int, norm_x: float, img_w: int):
        """Estimate forward distance (m) and lateral offset (m) using pinhole camera geometry."""
        fx = float(self.focal_length) if self.focal_length > 1.0 else (img_w / 2.0) / math.tan(CAMERA_HFOV / 2.0)
        dist_m = (phys_height_m * fx) / max(float(px_h), 1.0)
        lat_m = -float(norm_x) * dist_m * (img_w / (2.0 * fx))
        return round(dist_m, 3), round(lat_m, 3)

    def _classify_speed_limit(self, gray_roi) -> str:
        """Distinguish SPEED_LIMIT_20, SPEED_LIMIT_30, SPEED_LIMIT_50 from inner digit quadrant density."""
        if gray_roi is None or gray_roi.size == 0:
            return 'SPEED_LIMIT'
        rh, rw = gray_roi.shape[:2]
        if rh < 16 or rw < 16:
            return 'SPEED_LIMIT'
        if min(rh, rw) < 48:
            # Digit area under ~14 x 20 px: a 20 sign reads as 30 / 50 / nothing (clean texture at 40 px, 0.87 squeeze: 30; at 28 px: 50).
            # 48 px = 2.6 m, the state machine's max_speed_dist_m is 2.5 m, so no read inside the action range is lost.
            return 'SPEED_LIMIT'
        inner = gray_roi[int(rh * 0.25):int(rh * 0.75), int(rw * 0.22):int(rw * 0.78)]
        if inner.size == 0:
            return 'SPEED_LIMIT'
        dark = (inner < 115).astype(np.uint8)
        ys, xs = np.nonzero(dark)
        if len(xs) < 12:
            return 'SPEED_LIMIT'
        dbox = dark[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
        lh, lw = dbox.shape
        if lh < 6 or lw < 8:
            return 'SPEED_LIMIT'
        d1 = dbox[:, :lw // 2]
        dh, dw = d1.shape
        tl = float(np.mean(d1[:dh // 2, :dw // 2]))
        tr = float(np.mean(d1[:dh // 2, dw // 2:]))
        bl = float(np.mean(d1[dh // 2:, :dw // 2]))
        br = float(np.mean(d1[dh // 2:, dw // 2:]))
        if tl > tr + 0.04:
            return 'SPEED_LIMIT_50'
        if bl > br - 0.04:           # real frames: 20 has bl-br +0.05..+0.13, 30 has -0.13..-0.16; the old +0.03 sat inside the 20 margin (4.5 m, 30 deg read 30)
            return 'SPEED_LIMIT_20'
        if tr > tl + 0.04 and br > bl + 0.04:
            return 'SPEED_LIMIT_30'
        return 'SPEED_LIMIT'

    def filter_sign_consensus(self, candidate_tag: str):
        """
        Rolling consensus buffer per Section 4.6.1 & 4.6.2 (consecutive frames to reject flicker):
        - Critical Safety Cues (STOP_SIGN, TRAFFIC_LIGHT_RED): requires 2 consecutive frames.
        - Dynamic Resume (TRAFFIC_LIGHT_GREEN, TRAFFIC_LIGHT_AMBER): requires 2 consecutive frames.
        - Route Steering Cues (ARROW_LEFT, ARROW_RIGHT): requires 3 consecutive frames.
        - Informational Cues (SPEED_LIMIT*, SIGN_PARKING, ZEBRA_CROSSING, PAYLOAD_OBJECT): requires 2 consecutive frames.
        """
        if not self.enable_consensus:
            return candidate_tag

        self.consensus_buffer.append(candidate_tag)
        if candidate_tag is None:
            return None

        if 'STOP' in candidate_tag or 'RED' in candidate_tag:
            required = 2
        elif 'ARROW' in candidate_tag:
            required = 3
        elif 'GREEN' in candidate_tag or 'AMBER' in candidate_tag:
            required = 2
        elif 'SPEED' in candidate_tag or 'PARKING' in candidate_tag:
            required = 2
        elif 'ZEBRA' in candidate_tag or 'PAYLOAD' in candidate_tag or 'CONE' in candidate_tag:
            required = 2
        else:
            required = 2

        if len(self.consensus_buffer) >= required and all(
            t == candidate_tag for t in list(self.consensus_buffer)[-required:]
        ):
            return candidate_tag
        return None

    def detect_lane_and_path(self, bgr, gray, annotated):
        """
        Vision-based Line Following & Path Navigation:
        - Extracts ground plane ROI (lower 55% of image)
        - HSV white (V>175, S<65) and yellow (H 16-38, S>50, V>90) color isolation
        - Morphological filtering to bridge grass/pavement breaks
        - Centroid histogram tracking for left & right boundary markers
        - Computes lateral cross-track error (ey) and heading deviation (theta_e)
        - Draws drivable lane corridor & steering target vector on annotated image
        """
        h, w = bgr.shape[:2]
        roi_top = self._ground_row(w, h, 1.39)
        roi_bgr = bgr[roi_top:h, 0:w]
        h_roi = h - roi_top

        hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)

        # White line mask (high brightness, low saturation — excludes pale green grass even under glare)
        lower_white = np.array([0, 0, 205], dtype=np.uint8)
        upper_white = np.array([180, 42, 255], dtype=np.uint8)
        mask_white = cv2.inRange(hsv, lower_white, upper_white)

        # Yellow line mask (warm hue, excludes orange traffic cones H=6..17)
        lower_yellow = np.array([18, 50, 90], dtype=np.uint8)
        upper_yellow = np.array([38, 255, 255], dtype=np.uint8)
        mask_yellow = cv2.inRange(hsv, lower_yellow, upper_yellow)

        # Blue/Cyan boundary tape mask
        lower_blue = np.array([95, 70, 80], dtype=np.uint8)
        upper_blue = np.array([130, 255, 255], dtype=np.uint8)
        mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)

        # Red boundary tape mask (strict red H<=5 or H>=168 so orange cones H=7..17 are excluded)
        mask_red1 = cv2.inRange(hsv, np.array([0, 80, 80], dtype=np.uint8), np.array([5, 255, 255], dtype=np.uint8))
        mask_red2 = cv2.inRange(hsv, np.array([168, 80, 80], dtype=np.uint8), np.array([180, 255, 255], dtype=np.uint8))

        # Orange traffic-cone exclusion mask (bright saturated orange H=6..17, S>=180, V>=160, small ROI footprint)
        mask_orange_cone = cv2.inRange(hsv, np.array([6, 180, 160], dtype=np.uint8), np.array([17, 255, 255], dtype=np.uint8))
        if np.count_nonzero(mask_orange_cone) >= 0.12 * float(h_roi * w):
            mask_orange_cone[:] = 0

        # Background-invariant tape isolation: discard any color mask covering >30% of ROI (that color is the floor!)
        roi_area = float(h_roi * w)
        combined_mask = np.zeros((h_roi, w), dtype=np.uint8)
        for m in (mask_white, mask_yellow, mask_blue, cv2.bitwise_or(mask_red1, mask_red2)):
            if np.count_nonzero(m) < 0.30 * roi_area:
                combined_mask = cv2.bitwise_or(combined_mask, m)

        # Clean noise with morphological opening and closing
        kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
        clean_mask = cv2.morphologyEx(combined_mask, cv2.MORPH_OPEN, kernel)
        clean_mask = cv2.morphologyEx(clean_mask, cv2.MORPH_CLOSE, kernel)

        # Split into left and right half histograms
        mid_x = w // 2
        left_half = clean_mask[:, :mid_x]
        right_half = clean_mask[:, mid_x:]

        m_left = cv2.moments(left_half)
        m_right = cv2.moments(right_half)

        # Surface-contrast fallback (CIELAB chromaticity + strong luminance) when inside != outside color (ignores shadows!)
        if m_left['m00'] <= 15000 or m_right['m00'] <= 15000:
            roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
            patch = roi_lab[int(h_roi * 0.55):, int(w * 0.38):int(w * 0.62)]
            med_lab = np.median(patch.reshape(-1, 3), axis=0)
            delta_ab = np.linalg.norm(roi_lab[:, :, 1:] - med_lab[1:], axis=2)
            delta_l = np.abs(roi_lab[:, :, 0] - med_lab[0])
            outside_mask = ((delta_ab > 18.0) | (delta_l > 60.0)).astype(np.uint8) * 255
            k3 = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
            outside_mask = cv2.morphologyEx(outside_mask, cv2.MORPH_OPEN, k3)
            # Do not let orange traffic cones inside the lane generate fake contrast edges
            cone_dil = cv2.dilate(mask_orange_cone, k3, iterations=2)
            outside_mask = cv2.bitwise_and(outside_mask, cv2.bitwise_not(cone_dil))
            edge_mask = cv2.morphologyEx(outside_mask, cv2.MORPH_GRADIENT, k3)
            edge_mask = cv2.bitwise_and(edge_mask, cv2.bitwise_not(cone_dil))
            if m_left['m00'] <= 15000:
                m_l_edge = cv2.moments(edge_mask[:, :mid_x])
                if m_l_edge['m00'] > 15000:
                    clean_mask[:, :mid_x] = cv2.bitwise_or(clean_mask[:, :mid_x], edge_mask[:, :mid_x])
                    left_half = clean_mask[:, :mid_x]
                    m_left = cv2.moments(left_half)
            if m_right['m00'] <= 15000:
                m_r_edge = cv2.moments(edge_mask[:, mid_x:])
                if m_r_edge['m00'] > 15000:
                    clean_mask[:, mid_x:] = cv2.bitwise_or(clean_mask[:, mid_x:], edge_mask[:, mid_x:])
                    right_half = clean_mask[:, mid_x:]
                    m_right = cv2.moments(right_half)

        left_x = int(m_left['m10'] / (m_left['m00'] + 1e-5)) if m_left['m00'] > 15000 else None
        left_y = int(m_left['m01'] / (m_left['m00'] + 1e-5)) + roi_top if left_x is not None else None

        right_x = int(m_right['m10'] / (m_right['m00'] + 1e-5)) + mid_x if m_right['m00'] > 15000 else None
        right_y = int(m_right['m01'] / (m_right['m00'] + 1e-5)) + roi_top if right_x is not None else None

        # Near vs Far band center estimation to identify Left/Right turns without walls
        split_y = h_roi // 2
        def _band_center(y0, y1):
            ml = cv2.moments(clean_mask[y0:y1, :mid_x])
            mr = cv2.moments(clean_mask[y0:y1, mid_x:])
            lx = int(ml['m10'] / (ml['m00'] + 1e-5)) if ml['m00'] > 2500 else None
            rx = int(mr['m10'] / (mr['m00'] + 1e-5)) + mid_x if mr['m00'] > 2500 else None
            if lx is not None and rx is not None:
                return (lx + rx) // 2
            if lx is not None:
                return min(w - 1, lx + 190)
            if rx is not None:
                return max(0, rx - 190)
            return None

        near_cx = _band_center(split_y, h_roi)
        far_cx = _band_center(0, split_y)

        detected = False
        path_x = mid_x
        lat_err = 0.0
        hdg_err_deg = 0.0
        turn_dir = 'STRAIGHT'

        if left_x is not None and right_x is not None:
            detected = True
            path_x = near_cx if near_cx is not None else (left_x + right_x) // 2
            look_cx = far_cx if far_cx is not None else (left_x + right_x) // 2
            lat_err = round((path_x - mid_x) / (w * 0.5), 3)
            turn_dx = look_cx - path_x
            hdg_err_deg = round(math.degrees(math.atan2((look_cx - mid_x) * 0.65 + turn_dx * 0.65, max(1, split_y))), 1)
            if turn_dx < -18:
                turn_dir = 'TURN_LEFT'
            elif turn_dx > 18:
                turn_dir = 'TURN_RIGHT'

            if annotated is not None:
                corridor_pts = np.array([
                    [left_x, left_y],
                    [right_x, right_y],
                    [min(w - 1, right_x + 30), h - 1],
                    [max(0, left_x - 30), h - 1]
                ], dtype=np.int32)
                overlay = annotated.copy()
                cv2.fillPoly(overlay, [corridor_pts], (40, 180, 80))
                cv2.addWeighted(overlay, 0.35, annotated, 0.65, 0, annotated)

                cv2.circle(annotated, (left_x, left_y), 6, (255, 200, 0), -1)
                cv2.circle(annotated, (right_x, right_y), 6, (255, 200, 0), -1)
                cv2.line(annotated, (mid_x, h - 5), (look_cx, roi_top + split_y // 2), (0, 240, 255), 2)
                cv2.circle(annotated, (path_x, (left_y + right_y) // 2), 7, (0, 240, 255), -1)

        elif left_x is not None:
            detected = True
            path_x = near_cx if near_cx is not None else min(w - 1, left_x + 190)
            look_cx = far_cx if far_cx is not None else path_x
            lat_err = round((path_x - mid_x) / (w * 0.5), 3)
            turn_dx = look_cx - path_x
            hdg_err_deg = round(math.degrees(math.atan2((look_cx - mid_x) * 0.65 + turn_dx * 0.65, max(1, split_y))), 1)
            if turn_dx < -18:
                turn_dir = 'TURN_LEFT'
            elif turn_dx > 18:
                turn_dir = 'TURN_RIGHT'
            if annotated is not None:
                cv2.circle(annotated, (left_x, left_y), 6, (255, 200, 0), -1)
                cv2.line(annotated, (mid_x, h - 5), (look_cx, left_y), (0, 240, 255), 2)

        elif right_x is not None:
            detected = True
            path_x = near_cx if near_cx is not None else max(0, right_x - 190)
            look_cx = far_cx if far_cx is not None else path_x
            lat_err = round((path_x - mid_x) / (w * 0.5), 3)
            turn_dx = look_cx - path_x
            hdg_err_deg = round(math.degrees(math.atan2((look_cx - mid_x) * 0.65 + turn_dx * 0.65, max(1, split_y))), 1)
            if turn_dx < -18:
                turn_dir = 'TURN_LEFT'
            elif turn_dx > 18:
                turn_dir = 'TURN_RIGHT'
            if annotated is not None:
                cv2.circle(annotated, (right_x, right_y), 6, (255, 200, 0), -1)
                cv2.line(annotated, (mid_x, h - 5), (look_cx, right_y), (0, 240, 255), 2)

        if annotated is not None:
            lane_str = f"LANE: {'TRACKED' if detected else 'SEARCH'} ({turn_dir}) | e_y: {lat_err:+.2f} | hdg: {hdg_err_deg:+.1f} deg"
            cv2.putText(annotated, lane_str, (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 240, 255) if detected else (180, 180, 180), 1, cv2.LINE_AA)

        return {
            'detected': detected,
            'lateral_error': lat_err,
            'heading_error_deg': hdg_err_deg,
            'turn_direction': turn_dir,
            'left_found': left_x is not None,
            'right_found': right_x is not None
        }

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
        self.get_logger().info(f'Perception Event: "{tag_id}" (x={x:.2f}, y={y:.2f}; QR: forward/left m in the camera frame, sign: dist_m/lat_m)')


def main(args=None):
    rclpy.init(args=args)
    node = CameraPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
