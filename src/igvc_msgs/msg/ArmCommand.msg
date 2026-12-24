# Target joint angles in radians, 4 slots (waist, shoulder, elbow, wrist). The real arm is 3-DOF + gripper with no wrist servo (ARM_HAS_WRIST 0)
# [base_yaw, shoulder_pitch, elbow_pitch, wrist_pitch]
float32[4] joint_angles

# End effector command: true = close / grasp, false = open
bool gripper_close
