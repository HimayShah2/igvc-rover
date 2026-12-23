# Actual joint positions in radians reported by the Arduino Mega
# [base_yaw, shoulder_pitch, elbow_pitch, wrist_pitch]
float32[4] joint_positions

# Gripper state: true = closed, false = open
bool gripper_state

# Gripper servo current draw (Amperes) for contact/stall detection
float32 grip_current

# ---- Added 2026-12-23 (Mega 0x02 v2, 34 B). With the old 21-byte frame these stay at their defaults (estimate_valid false).
# joint_positions above are the Mega's ESTIMATE: its rate-limited ramp state between the commanded waypoints (no servo feedback).
bool estimate_valid          # true = joint_positions are the Mega ramp estimate (v2 frame or the simulator mirror)
float32 gripper_position     # gripper pulse estimate as a fraction: 0 = fully open, 1 = fully closed
bool moving                  # the active waypoint is not reached yet
bool frozen                  # arm frozen (E-stop or Pi link lost): holds the estimate, gripper kept as it is
bool grip_contact            # closing stopped on a current stall (sensor fitted)
bool grip_held               # gripper closed and backed off (squeeze relieved)
bool current_valid           # a grip current sensor is fitted (else grip_current is NaN and the grip check uses time)
uint8 queue_pending          # waypoints queued behind the active one
uint8 waypoints_reached      # count of waypoints reached (mod 256)
uint32 mega_ms               # Mega millis() at the sample
