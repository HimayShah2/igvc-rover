# Actual joint positions in radians reported by ESP32 arm controller
# [base_yaw, shoulder_pitch, elbow_pitch, wrist_pitch]
float32[4] joint_positions

# Gripper state: true = closed, false = open
bool gripper_state

# Gripper servo current draw (Amperes) for contact/stall detection
float32 grip_current
