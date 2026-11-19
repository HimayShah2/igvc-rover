# QR code / AprilTag detection result from onboard camera
std_msgs/Header header

# Decoded string content / identifier
string tag_id

# Estimated position relative to camera frame or ground plane (meters)
float32 x
float32 y

# Numerical checkpoint index (mapped from tag_id)
uint8 checkpoint_id
