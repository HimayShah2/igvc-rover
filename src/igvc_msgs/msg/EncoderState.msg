# Cumulative quadrature encoder tick counts for 6 drive motors
# Indices:
# 0: Front-Left,  1: Middle-Left,  2: Rear-Left
# 3: Front-Right, 4: Middle-Right, 5: Rear-Right
int32[6] ticks

# Message sequence counter from ESP32 hardware timer
uint32 seq

# Hardware Emergency Stop switch status (True = E-STOP triggered / motors disarmed)
bool estop
