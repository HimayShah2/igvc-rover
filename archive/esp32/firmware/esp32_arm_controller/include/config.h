#ifndef CONFIG_H
#define CONFIG_H

// ================= ESP32 ARM CONTROLLER PINOUT CONFIG =================
// 5x MG996R Digital Metal-Gear Servos (50 Hz PWM, 500-2500 us pulse width)

#define PIN_SERVO_WAIST     18   // Joint 1: Waist Yaw (-90 to +90 deg)
#define PIN_SERVO_SHOULDER  19   // Joint 2: Shoulder Pitch (-90 to +90 deg)
#define PIN_SERVO_ELBOW     21   // Joint 3: Elbow Pitch (-115 to +115 deg)
#define PIN_SERVO_WRIST     22   // Joint 4: Wrist Pitch (-90 to +90 deg)
#define PIN_SERVO_GRIPPER   23   // Gripper: Open/Close (0 to 180 deg)

// ADC Pin for Gripper Current Sensing (ACS712 or Shunt Amplifier)
// GPIO 34 is strictly INPUT-ONLY, ideal for 12-bit ADC reading!
#define PIN_GRIP_CURRENT_ADC 34

// Pulse width limits for MG996R servos (microseconds)
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

// Safety watchdog timeout on incoming /arm_cmd frames (ms)
#define WATCHDOG_TIMEOUT_MS 500

#endif // CONFIG_H
