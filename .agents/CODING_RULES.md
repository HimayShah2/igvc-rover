# Agent Coding Rules — IGVC Rover Project

> **READ `CLAUDE.md` (repo root) FIRST, then `GROUND_TRUTH.md` in this folder.** If you haven't read them, stop and read them now.
> `CLAUDE.md` (byte-identical to `AGENTS.md`) is the master. If this file disagrees with it, `CLAUDE.md` wins. Decision history: `docs/DECISIONS.md`.
> Unknown fact (pin, datasheet value, rule)? Write **ASSUMED** or **not verified** and ask. Never invent hardware or an API.

## Rule 1: No Guessing Hardware Capabilities

- RPi 5 has **NO GPU/CUDA**. Never write CUDA code, never reference `torch.cuda`, never assume GPU inference.
- The low-level board is **one Arduino Mega 2560** (ATmega2560, 16 MHz, 8-bit AVR, **8 KB SRAM**, 5 V logic, 4 hardware UARTs). It is not Linux: no threads, no filesystem, no dynamic allocation, no large buffers, no ROS client library.
- Mega pins are 5 V logic and drive signal inputs only (MD20Amp PWM and DIR inputs, servo signal lines, divider into an analog pin). Never power a load from a pin. Level-shift any 3.3 V-only part (the MTF-02P goes through a level shifter).
- Mega `analogWrite()` runs at 490/980 Hz. The 20 kHz motor PWM needs timer register setup (Timer3/Timer4). The Servo library takes Timer5: keep motor PWM off pins 44-46. Timer0 (pins 4, 13) is `millis`.
- **There are NO wheel encoders.** Never write code that needs encoder ticks. Speed = MTF-02P flow sensor + IMU (`speed_source:=flow`); the heading is the BNO085 yaw only.
- The real arm is 3-DOF + gripper and the PoC runs without it (`arm_enabled` default `false`).
- Retired ESP32 facts (history, do NOT apply): 2 cores, 520 KB SRAM, GPIO34-39 input-only, boot-mode pins 0/2/5/12/15, `ledcWrite`.
- BNO085 uses **I2C** at 400kHz max (the Mega firmware runs it at 100 kHz). Not SPI. Not UART. Unless you rewire.

## Rule 2: ROS 2 Jazzy Syntax (Common Mistakes to Avoid)

### Package.xml
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>igvc_example</name>
  <version>0.1.0</version>
  <description>Example package</description>
  <maintainer email="24BEC129@nirmauni.ac.in">Himay Shah</maintainer>
  <license>MIT</license>

  <!-- For Python packages -->
  <buildtool_depend>ament_python</buildtool_depend>

  <!-- For C++ packages -->
  <!-- <buildtool_depend>ament_cmake</buildtool_depend> -->

  <depend>rclpy</depend>
  <depend>std_msgs</depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

### setup.py (Python package)
```python
from setuptools import find_packages, setup

package_name = 'igvc_example'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch files
        ('share/' + package_name + '/launch',
            ['launch/example.launch.py']),  # if you have launch files
        # Config files
        ('share/' + package_name + '/config',
            ['config/params.yaml']),  # if you have config files
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Himay Shah',
    maintainer_email='24BEC129@nirmauni.ac.in',
    description='Example package',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'example_node = igvc_example.example_node:main',
        ],
    },
)
```

### setup.cfg
```ini
[develop]
script_dir=$base/lib/igvc_example
[install]
install_scripts=$base/lib/igvc_example
```

### WRONG setup.py patterns (DO NOT USE):
```python
# WRONG: catkin_pkg is ROS 1
from catkin_pkg.python_setup import generate_distutils_setup

# WRONG: ament_python is a build type, not an import
from ament_python.setup import setup

# WRONG: missing resource marker
# Every ament_python package MUST have: resource/<package_name> (empty file)

# WRONG: using 'scripts' parameter instead of entry_points
setup(
    scripts=['scripts/my_node.py'],  # NO! Use entry_points instead
)
```

### Node Template (CORRECT)
```python
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class ExampleNode(Node):
    def __init__(self):
        super().__init__('example_node')
        # Declare parameters with defaults
        self.declare_parameter('my_param', 42)
        
        # Create publishers/subscribers with QoS
        self.pub = self.create_publisher(String, '/topic', 10)
        self.sub = self.create_subscription(String, '/input', self.callback, 10)
        
        # Create timers
        self.timer = self.create_timer(0.1, self.timer_callback)  # 10 Hz
        
        self.get_logger().info('ExampleNode started')

    def callback(self, msg):
        pass

    def timer_callback(self):
        pass

def main(args=None):
    rclpy.init(args=args)
    node = ExampleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Launch File Template (CORRECT)
```python
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_dir = get_package_share_directory('igvc_example')
    
    params_file = os.path.join(pkg_dir, 'config', 'params.yaml')
    
    return LaunchDescription([
        Node(
            package='igvc_example',
            executable='example_node',
            name='example_node',
            parameters=[params_file],
            output='screen',
        ),
    ])
```

### WRONG Launch patterns (DO NOT USE):
```python
# WRONG: ROS 1 roslaunch XML
<launch>
  <node pkg="..." type="..." name="..." />
</launch>

# WRONG: missing generate_launch_description function
# Every .launch.py MUST define generate_launch_description()

# WRONG: using 'type' instead of 'executable'
Node(package='pkg', type='node_name')  # 'type' is ROS 1

# WRONG: using node_executable (deprecated)
Node(package='pkg', node_executable='name')  # Use 'executable'
```

### CMakeLists.txt for Message Package (igvc_msgs)
```cmake
cmake_minimum_required(VERSION 3.8)
project(igvc_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/EncoderState.msg"
  "msg/Obstacle.msg"
  "msg/ObstacleList.msg"
  "msg/ArmCommand.msg"
  "msg/ArmFeedback.msg"
  "msg/QRDetection.msg"
  "msg/CheckpointCorrection.msg"
  "msg/SlipRatio.msg"
  DEPENDENCIES std_msgs
)

ament_package()
```

## Rule 3: Arduino Mega / PlatformIO Syntax

The firmware is `firmware/mega_controller` (PlatformIO, `board = megaatmega2560`, `framework = arduino`). Its pins are in `include/config.h` and are PROPOSED until the board is wired. The firmware compiles and its frame layer is tested on the host; it is NOT bench-verified.

### platformio.ini (as in the repo)
```ini
[env:megaatmega2560]
platform = atmelavr
board = megaatmega2560
framework = arduino
monitor_speed = 115200
lib_deps =
    sparkfun/SparkFun BNO080 Cortex Based IMU@^1.1.12
    arduino-libraries/Servo@^1.2.2
build_flags =
    -Wall
```

### WRONG patterns:
```cpp
// WRONG: ESP32 / FreeRTOS code on the Mega (std::thread, xTaskCreate, ledcAttach, ledcWrite, IRAM_ATTR, WiFi, SPIFFS)
// WRONG: dynamic allocation or big buffers (new, malloc, String, std::vector): 8 KB SRAM total
// WRONG: analogWrite() for the 20 kHz motor PWM: it runs at 490/980 Hz. Set Timer3/Timer4 registers (see config.h PWM_TOP).
// WRONG: motor PWM on pins 44-46 while the Servo library is used (Timer5)
// WRONG: wiring a 3.3 V-only part to a Mega pin without a level shifter
// WRONG: reading encoder ticks: there are none (frame 0x01 carries ticks = 0)
```
Interrupts on the Mega: use `attachInterrupt(digitalPinToInterrupt(pin), isr, mode)`; keep the ISR short and the shared variables `volatile`.
Retired: the ESP32 PlatformIO environment (`espressif32`, `esp32dev`) is in `archive/esp32/`.

## Rule 4: Python Version Gotchas (3.12 on Noble)

```python
# 3.12 removed distutils — do NOT import from distutils
# WRONG:
from distutils.core import setup

# CORRECT:
from setuptools import setup

# 3.12 PEP 701 changed f-string parsing — be aware of nested quotes
# Both work now:
f"{'hello'}"
f'{"hello"}'
```

## Rule 5: Serial Protocol Implementation Rules

1. **Always validate START_BYTE** before parsing
2. **Always validate CHECKSUM** before accepting frame
3. **Always validate MSG_ID** is known before processing (known IDs: `0x01`, `0x02`, `0x03`, `0x04`, `0x10`, `0x11`, `0x12`, `0x20`; see CLAUDE.md section 5)
4. **Always validate LEN** matches expected payload size for that MSG_ID
5. **Never assume a complete frame arrives in one read()** — implement buffered parsing
6. **Use struct.pack/unpack in Python** with '<' (little-endian) format
7. **Use memcpy or union in C++** for float ↔ byte conversion — NEVER use pointer casting on the Mega (use packed structs with `memcpy`; the AVR is little-endian, the same as the wire format)

```python
# Python serial frame packing example (CORRECT)
import struct

START_BYTE = 0xAA

def pack_motion_command(v: float, omega: float) -> bytes:
    msg_id = 0x10
    payload = struct.pack('<ff', v, omega)  # little-endian 2 floats
    length = len(payload)
    checksum = msg_id ^ length
    for b in payload:
        checksum ^= b
    return bytes([START_BYTE, msg_id, length]) + payload + bytes([checksum & 0xFF])

def parse_frame(buffer: bytes) -> tuple:
    """Returns (msg_id, payload) or None if invalid."""
    if len(buffer) < 4:  # minimum: START + ID + LEN + CHECKSUM
        return None
    if buffer[0] != START_BYTE:
        return None
    msg_id = buffer[1]
    length = buffer[2]
    if len(buffer) < 3 + length + 1:  # not enough data yet
        return None
    payload = buffer[3:3+length]
    checksum = buffer[3+length]
    computed = msg_id ^ length
    for b in payload:
        computed ^= b
    if (computed & 0xFF) != checksum:
        return None  # checksum mismatch
    return (msg_id, payload)
```

```cpp
// Mega serial frame packing example (CORRECT shape; the real code is firmware/mega_controller/include/protocol.h)
#define START_BYTE 0xAA

// Note: the real rover has no encoders, so the firmware sends ticks = 0 here.
void sendEncoderState(int32_t ticks[6], uint32_t seq, uint8_t estop) {
    uint8_t msg_id = 0x01;
    uint8_t len = 29;  // 6*4 + 4 + 1
    uint8_t buf[33];   // 29 payload + START + ID + LEN + CHECKSUM = 33
    
    buf[0] = START_BYTE;
    buf[1] = msg_id;
    buf[2] = len;
    
    // Copy tick data (little-endian native on the AVR)
    memcpy(&buf[3], ticks, 24);
    memcpy(&buf[27], &seq, 4);
    buf[31] = estop;
    
    // Compute XOR checksum over ID + LEN + PAYLOAD
    uint8_t checksum = 0;
    for (int i = 1; i < 32; i++) {
        checksum ^= buf[i];
    }
    buf[32] = checksum;
    
    Serial.write(buf, 33);
}
```

## Rule 6: Build & Test Commands (EXACT)

```bash
# Source ROS 2
source /opt/ros/jazzy/setup.bash

# Build entire workspace
cd ~/igvc-rover-master && colcon build --symlink-install   # the repo root (any path works)

# Build single package
colcon build --symlink-install --packages-select igvc_msgs

# Source workspace overlay
source ~/igvc-rover-master/install/setup.bash

# Run a node
ros2 run igvc_localization pose_estimator_node

# Launch everything
ros2 launch igvc_bringup rover_bringup.launch.py

# Check topics
ros2 topic list
ros2 topic echo /pose

# Check TF tree
ros2 run tf2_tools view_frames

# Flash the Mega (from the repo root; the udev alias is /dev/ttyMEGA)
cd firmware/mega_controller
pio run                                              # compile only
pio run --target upload --upload-port /dev/ttyMEGA

# Static checks before every commit (zero errors allowed)
python3 tools/validation/validate_workspace.py
```

## Rule 7: Git Commit Convention

```
feat(subsystem): short description     # New feature
fix(subsystem): short description      # Bug fix
refactor(subsystem): description       # Code restructure
docs(subsystem): description           # Documentation
test(subsystem): description           # Test additions
hw(subsystem): description             # Hardware config change

Subsystems: localization, perception, planning, control, firmware, bringup, description, msgs
```

## Rule 8: Safety-Critical Code Rules

1. **E-stop MUST work even if ROS crashes**: a normally-closed switch on Mega pin 30 to GND; an open circuit latches the E-stop in the firmware. The Pi can also latch it with frame `0x12`. Not bench-tested yet.
2. **cmd_vel timeout**: if no valid `0x10` frame arrives in 500 ms, the Mega sets all motor PWM (left pins 5/2, right pins 6/7) to 0.
3. **Maximum velocity clamp**: the Mega firmware must clamp v and omega to the configured limits (verify in `main.cpp`; not bench-verified).
4. **Watchdog**: the 500 ms command watchdog above is implemented. The AVR hardware watchdog is OFF (`USE_HW_WDT`); enable it only after checking that the bootloader clears it after reset.
5. **Never publish /cmd_vel without safety checks** — planner must verify pose is valid before commanding

---

**VIOLATIONS OF THESE RULES ARE BUGS. FIX THEM BEFORE PROCEEDING.**
