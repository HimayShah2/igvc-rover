# Target joint angles in radians for 4-DOF manipulator
# [base_yaw, shoulder_pitch, elbow_pitch, wrist_pitch]
float32[4] joint_angles

# End effector command: true = close / grasp, false = open
bool gripper_close
