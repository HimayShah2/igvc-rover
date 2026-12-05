# Hardware Procurement & Technical Specifications Guide
**Project**: GUJCOST Robofest 6.0 IGVC Autonomous Rover  
**Target Architecture**: Raspberry Pi 5 (16GB RAM) + ESP32 Microcontrollers (FreeRTOS)  

---

## 1. Drive Motors & Quadrature Encoders

### Specifications
* **Motor Model**: Rhino / Robokits **RMCS-5030 / RMCS-5034 Planetary Geared DC Motor**
* **Operating Voltage**: 12V DC nominal (compatible with 3S/4S LiFePO4 or Li-ion battery pack)
* **No-Load Speed**: 60 RPM
* **Rated Torque**: 40–60 kgf·cm continuous (Stall torque > 120 kgf·cm)
* **Gearbox Type**: Multi-stage all-metal Planetary Gearbox (IG32 / IG42 series)
* **Encoder Specifications**:
  * **Type**: Rear-shaft optical/magnetic quadrature encoder with differential/TTL output
  * **Resolution**: **39,524 Counts Per Revolution (CPR)** on output gearbox shaft
  * **Channels**: Channel A, Channel B (90° phase shift for quadrature direction sensing)
  * **Encoder Supply**: 3.3V to 5V DC (connect to ESP32 3.3V/5V rail)

### Procurement Sources & Links
1. **Robokits India (Direct Manufacturer/Distributor)**:
   * Portal: [https://robokits.co.in](https://robokits.co.in)
   * Product Category: *Motors & Drivers > Planetary DC Geared Motors > Rhino RMCS Series*
   * Link: [Robokits Planetary Geared Motors with Quadrature Encoders](https://robokits.co.in/motors/planetary-geared-motors)
   * Search Keyword: `Rhino Planetary Geared DC Motor with Encoder` / `RMCS-5030` / `RMCS-5034`
2. **Robu.in**:
   * Portal: [https://robu.in](https://robu.in)
   * Product Category: *Motors > DC Geared Motors > Planetary Motors with Encoder*
   * Link: [Robu.in Planetary DC Motors](https://robu.in/category/motors/planetary-geared-motors/)

### Pinout & Wiring (Motor + Encoder)
| Color / Label | Description | Connection Destination |
| :--- | :--- | :--- |
| **M+ / Red** | Motor Positive Power | BTS7960 Output Terminal $M_1+$ |
| **M- / Black** | Motor Negative Power | BTS7960 Output Terminal $M_1-$ |
| **VCC / Red (Thin)** | Encoder Supply (3.3V–5V) | ESP32 `3V3` or `5V` |
| **GND / Black (Thin)**| Encoder Ground | ESP32 `GND` |
| **OUT_A / Yellow** | Quadrature Phase A | ESP32 GPIO Interrupt Pin (e.g., GPIO 32, 25, 27) |
| **OUT_B / Green** | Quadrature Phase B | ESP32 GPIO Interrupt Pin (e.g., GPIO 33, 26, 14) |

---

## 2. Motor Drivers (BTS7960 43A Dual H-Bridge)

### Specifications
* **Module**: **Double BTS7960 43A High-Power H-Bridge Motor Driver Module (IBT-2)**
* **Operating Voltage**: 6V to 27V DC
* **Peak Output Current**: 43A per channel (sustained 15–20A continuous with heatsink)
* **PWM Frequency**: Up to 25 kHz (ESP32 configured at 20 kHz LEDC to eliminate acoustic whine)
* **Logic Compatibility**: 3.3V and 5V inputs (direct connection to ESP32 without logic level shifters)
* **Built-in Protections**: Thermal shutdown, short-circuit protection, undervoltage lockout, and current-sense output pins ($IS_1, IS_2$).

### Procurement Sources & Links
1. **Robu.in**:
   * Link: [Double BTS7960 43A H-Bridge Motor Driver on Robu.in](https://robu.in/product/bts7960-43a-high-power-motor-driver-module/)
2. **Robocraze**:
   * Link: [BTS7960 43A Dual H-Bridge Motor Driver on Robocraze](https://robocraze.com/products/bts7960-43a-h-bridge-motor-driver-module)
3. **Amazon India**:
   * Search: `BTS7960 43A Motor Driver Module`

### Connection Mapping to ESP32 Motor Controller
* **RPWM**: Forward PWM input $\to$ ESP32 LEDC PWM GPIO
* **LPWM**: Reverse PWM input $\to$ ESP32 LEDC PWM GPIO
* **R_EN & L_EN**: Enable pins $\to$ Jumpered to 3.3V/5V for constant enable
* **VCC**: Logic supply $\to$ ESP32 5V
* **GND**: Common Ground $\to$ System Ground (star topology to battery negative)
* **$B+ / B-$**: Heavy-gauge silicone wire from main 12V LiFePO4 battery fuse block
* **$M+ / M-$**: To RMCS-5030 motor power leads

---

## 3. 4-DOF Manipulator Arm Servos (MG996R)

### Specifications
* **Model**: **TowerPro MG996R High-Torque Metal Gear Digital Servo**
* **Torque**: 11 kgf·cm at 6.0V
* **Speed**: 0.16 sec / 60°
* **Operating Voltage**: 4.8V – 6.6V (Use dedicated high-amp buck converter rail, e.g., LM2596 / XL4015 6V @ 5A; **never power servos directly from ESP32 5V pin!**)
* **Gears**: Full brass/aluminum metal gear train with dual ball bearings
* **PWM Signal**: Standard 50 Hz PWM ($1000\,\mu\text{s}$ to $2000\,\mu\text{s}$ nominal, $500\,\mu\text{s}$ to $2500\,\mu\text{s}$ full $180^\circ$ sweep)

### Procurement Sources & Links
1. **Robu.in**:
   * Link: [TowerPro MG996R Digital Metal Gear Servo on Robu.in](https://robu.in/product/towerpro-mg996r-metal-gear-servo-motor/)
2. **Flyrobo**:
   * Link: [MG996R High Torque Servo Motor on Flyrobo](https://www.flyrobo.in/mg996r-metal-gear-servo-motor)

---

## 4. RPLiDAR C1 / M1 / R2 (2D 360° LiDAR)

### Specifications
* **Model**: Slamtec RPLiDAR C1 (DToF) / RPLiDAR A2M12 / RPLiDAR S1
* **Range**: 0.12 m – 12.0 m (C1 DToF)
* **Scan Rate**: 8–12 Hz (10 Hz nominal, 360° field of view)
* **Sample Rate**: Up to 5,000 to 16,000 samples/sec
* **Interface**: USB Type-C / Micro-USB via CP2102 USB-to-UART bridge
* **Driver Installed**: `ros-jazzy-rplidar-ros` (Debian package verified on RPi 5)

### Procurement Sources & Links
1. **Robu.in**:
   * Link: [Slamtec RPLiDAR C1 360° Laser Range Scanner on Robu.in](https://robu.in/product/slamtec-rplidar-c1-360-degree-laser-range-scanner/)
2. **RhydoLABZ India**:
   * Link: [Slamtec RPLiDAR Series on RhydoLABZ](https://www.rhydolabz.com)

---

## 5. Camera & Vision Subsystem

### Recommendations
1. **Primary Camera: Raspberry Pi Camera Module 3 Wide**
   * **Sensor**: Sony IMX708 (11.9 Megapixel, back-illuminated)
   * **Field of View**: 120° diagonal / **102° horizontal FoV** (ultra-wide coverage essential for arena boundary & checkpoint QR acquisition)
   * **Interface**: 2-lane MIPI CSI-2 ribbon directly to RPi 5 CSI port (zero USB bus overhead)
   * **Focus**: High-speed Phase Detection Autofocus (PDAF)
   * **Procurement Link**: [Robu.in RPi Camera Module 3 Wide](https://robu.in/product/raspberry-pi-camera-module-3-wide/)

2. **Secondary / Interim USB Webcam**:
   * Any standard UVC-compliant USB webcam (Logitech C270, C920, or wide-angle UVC industrial camera module) supported out-of-the-box via installed `ros-jazzy-v4l2-camera`.

---

## 6. Power Distribution Rail Architecture

| Rail | Voltage | Source | Target Subsystems |
| :--- | :--- | :--- | :--- |
| **Main Traction Rail** | 12.8V (nominal) | 4S LiFePO4 (20Ah, 50A continuous discharge) | 3× BTS7960 Dual H-Bridges, 6× RMCS-5030 motors |
| **SBC Compute Rail** | 5.1V @ 5.0A | Dedicated buck converter (XT60 input) | Raspberry Pi 5 USB-C PD input |
| **MCU & Sensor Rail** | 5.0V @ 3.0A | Dedicated buck converter (LM2596/XL4015) | ESP32 controllers, RPLiDAR C1, BNO085 IMU |
| **Manipulator Servo Rail** | 6.0V @ 5.0A | Dedicated buck converter (XL4015) | 5× MG996R metal-gear servos |

> [!CAUTION]
> Common Ground: All 4 power rails MUST share a single, robust star-ground point at the battery negative terminal to prevent ground loops and erratic encoder counts.
