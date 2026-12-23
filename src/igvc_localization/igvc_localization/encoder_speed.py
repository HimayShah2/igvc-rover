"""HOOK ONLY, NOT IMPLEMENTED (Block 6, 2026-12-23): wheel-encoder speed source for pose_estimator_node.

The owner may fit AS5600 magnetic encoders on the two MIDDLE wheels. Until then the rover has NO wheel encoders and speed_source is
'flow' or 'fused' (pose_estimator_node raises on anything else). When the encoders exist:
  1. firmware: the Mega reads both AS5600 (I2C 0x36: one bus each or a mux, the address is fixed) and fills the tick fields of frame 0x01
     (they are 0 today); serial_bridge_node already publishes them on /encoder_state.
  2. implement EncoderSpeedSource.update below (pure, unit-tested): ticks -> wheel speeds -> v = (v_L + v_R) / 2 (section 4.B). Heading
     stays the IMU yaw: never integrate the wheel speed difference (skid-steer scrub).
  3. pose_estimator_node: accept speed_source 'encoders' (or feed `measurement()` into flow_imu_fusion as a third update with its sigma)
     and subscribe to /encoder_state. Calibrate wheel_radius on the floor, not from CAD.
The finish-zone stop accuracy (finish_zone.expected_stop_error) improves with it: drift_frac drops from the ASSUMED 3 % of flow + IMU.
"""


class EncoderSpeedSource:
    """Interface for the future encoder speed source. Every method raises until the encoders are fitted."""

    def __init__(self, counts_per_rev=4096, wheel_radius_m=None, middle_track_m=None):
        self.counts_per_rev = int(counts_per_rev)        # AS5600: 12 bit
        self.wheel_radius_m = wheel_radius_m
        self.middle_track_m = middle_track_m

    def update(self, t, left_ticks, right_ticks):
        """New tick counts at time t (s). Returns nothing; measurement() gives the result."""
        raise NotImplementedError('no wheel encoders fitted (AS5600 on the middle wheels is a plan): use speed_source flow or fused')

    def measurement(self):
        """-> (v m/s forward, sigma m/s) or None while there is no valid pair of samples."""
        raise NotImplementedError('no wheel encoders fitted (AS5600 on the middle wheels is a plan): use speed_source flow or fused')
