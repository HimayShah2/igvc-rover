# Subsystem 01: Power Bus & Serial Communication Bringup

## 1. Subsystem Scope
Before powering any motors or spinning sensors, the electrical power rails and USB-to-UART serial buses must be independently verified. This stage ensures that microcontrollers are correctly mapped, baud rates match, and logic power remains stable without brownouts.

---

## 2. Hardware Checklist
| Item | Expected Specification | Verification Method |
| :--- | :--- | :--- |
| **Logic Battery Rail** | 5.0V – 5.2V via isolated DC-DC buck | Multimeter probe at RPi 5 USB-C / 5V header |
| **Servo Battery Rail** | 5.0V – 6.0V via dedicated buck | Multimeter probe at arm power terminal block |
| **Motor Battery Rail**| 12.0V – 12.8V LiFePO4 direct bus | Multimeter probe across BTS7960 $V_{CC}$ / $GND$ |
| **Common Ground** | Unified GND reference across all rails | Resistance $< 0.1\ \Omega$ between all GND pins |
| **ESP32 Motor Bridge**| USB-Serial port `/dev/esp32_motors` | udev rule `99-igvc-rover.rules` |
| **ESP32 IMU Bridge**  | USB-Serial port `/dev/esp32_imu` | udev rule `99-igvc-rover.rules` |
| **ESP32 Arm Bridge**  | USB-Serial port `/dev/esp32_arm` | udev rule `99-igvc-rover.rules` |
| **RPLiDAR C1/M1/R2**  | USB-Serial port `/dev/rplidar` | udev rule `99-igvc-rover.rules` |

---

## 3. Step-by-Step Bringup Procedure

### Step 1: Install & Verify udev Rules
Run the udev installation script if symlinks are not already present:
```bash
sudo cp tools/99-igvc-rover.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Step 2: Run the Serial Port Scanner & Diagnostics Tool
Run the standalone diagnostic utility:
```bash
python3 subsystems/01_power_and_serial/check_serial_ports.py
```
This utility will:
1. Scan for all `/dev/ttyUSB*` and `/dev/ttyACM*` devices.
2. Confirm persistent symlinks (`/dev/esp32_motors`, `/dev/esp32_imu`, etc.).
3. Test UART ping response at 115200 baud for ESP32 and 460800 baud for RPLiDAR.
4. Verify little-endian packet framing (`[0xAA] [MSG_ID] [LEN] [PAYLOAD...] [CHECKSUM]`).

### Step 3: Verify Power Rail Integrity
```bash
python3 subsystems/01_power_and_serial/test_power_rails.py
```

---

## 4. Expected Outputs & Pass Criteria
- **Pass Criteria**:
  - All connected serial ports report **STATUS: OK**.
  - Checksum verification passes 100% with 0 frame corruption errors over 100 test packets.
  - Zero dropped frames or UART buffer overflows.
- **Fail Signs**:
  - `Permission Denied`: User is not in `dialout` group (`sudo usermod -a -G dialout $USER`).
  - `Device busy`: Another ROS node or serial terminal has locked the port.

---

## 5. Rollback & Isolation
If any device does not respond, unplug it from the USB hub and test it directly on a dedicated Raspberry Pi 5 USB 3.0 port.
