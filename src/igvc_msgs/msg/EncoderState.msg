# Cumulative encoder tick counts for 6 drive motors. Always 0: the rover has NO wheel encoders (Mega frame 0x01 carries seq and E-stop only)
# Indices:
# 0: Front-Left,  1: Middle-Left,  2: Rear-Left
# 3: Front-Right, 4: Middle-Right, 5: Rear-Right
int32[6] ticks

# Message sequence counter from the Arduino Mega
uint32 seq

# Hardware Emergency Stop switch status (True = E-STOP triggered / motors disarmed)
bool estop
