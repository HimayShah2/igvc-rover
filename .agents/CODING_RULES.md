# Agent Coding Rules — IGVC Rover Project

> **READ GROUND_TRUTH.md FIRST.** If you haven't read it, stop and read it now.

## Rule 1: No Guessing Hardware Capabilities

- RPi 5 has **NO GPU/CUDA**. Never write CUDA code, never reference `torch.cuda`, never assume GPU inference.
- ESP32-WROOM-32 has **2 cores**, **520KB SRAM**, **4MB flash** (typical). No Linux, no filesystem, no threads in the Python sense.
- ESP32 GPIOs 34-39 are **INPUT ONLY**. Never assign PWM output to these pins.
- ESP32 GPIO 0, 2, 5, 12, 15 have **boot-mode side effects**. Document any use.
- BNO085 uses **I2C** at 400kHz max. Not SPI. Not UART. Unless you rewire.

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

## Rule 3: ESP32 / PlatformIO Syntax

### platformio.ini (CORRECT)
```ini
[env:esp32]
platform = espressif32
board = esp32dev
framework = arduino
monitor_speed = 115200
upload_speed = 921600
lib_deps =
    # Add libraries here
```

### WRONG patterns:
```cpp
// WRONG: using std::thread on ESP32 Arduino — use FreeRTOS tasks
std::thread t(func);

// WRONG: using Serial.begin() with wrong baud for USB-CDC
// ESP32-WROOM uses CP2102/CH340 USB-UART, NOT native USB-CDC

// WRONG: assuming analogWrite exists on ESP32
analogWrite(pin, val);  // NOT available on ESP32 Arduino
// CORRECT: use ledcWrite
ledcAttach(pin, freq, resolution);
ledcWrite(pin, dutyCycle);

// WRONG: using attachInterrupt with just pin number
attachInterrupt(pin, isr, RISING);  // Works on Arduino Uno, not ESP32
// CORRECT on ESP32:
attachInterrupt(digitalPinToInterrupt(pin), isr, RISING);
// Actually on ESP32 Arduino core 3.x, attachInterrupt(pin, ...) works directly
// but the ISR MUST be declared with IRAM_ATTR:
void IRAM_ATTR encoderISR() { /* ... */ }
```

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
3. **Always validate MSG_ID** is known before processing
4. **Always validate LEN** matches expected payload size for that MSG_ID
5. **Never assume a complete frame arrives in one read()** — implement buffered parsing
6. **Use struct.pack/unpack in Python** with '<' (little-endian) format
7. **Use memcpy or union in C++** for float ↔ byte conversion — NEVER use pointer casting on ESP32 (alignment issues)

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
// ESP32 serial frame packing example (CORRECT)
#define START_BYTE 0xAA

void sendEncoderState(int32_t ticks[6], uint32_t seq, uint8_t estop) {
    uint8_t msg_id = 0x01;
    uint8_t len = 29;  // 6*4 + 4 + 1
    uint8_t buf[33];   // 29 payload + START + ID + LEN + CHECKSUM = 33
    
    buf[0] = START_BYTE;
    buf[1] = msg_id;
    buf[2] = len;
    
    // Copy tick data (little-endian native on ESP32)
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
cd ~/igvc_rover_ws && colcon build --symlink-install

# Build single package
colcon build --symlink-install --packages-select igvc_msgs

# Source workspace overlay
source ~/igvc_rover_ws/install/setup.bash

# Run a node
ros2 run igvc_localization pose_estimator_node

# Launch everything
ros2 launch igvc_bringup rover_bringup.launch.py

# Check topics
ros2 topic list
ros2 topic echo /pose

# Check TF tree
ros2 run tf2_tools view_frames

# Flash ESP32
cd ~/igvc_rover_ws/firmware/esp32_motor_controller
pio run --target upload --upload-port /dev/ttyUSB0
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

1. **E-stop MUST work even if ROS crashes** — implemented in ESP32 firmware, hardware interrupt
2. **cmd_vel timeout** — if no command received in 500ms, ESP32 sets all motor PWM to 0
3. **Maximum velocity clamp** — ESP32 firmware MUST clamp v and ω to configured limits
4. **Watchdog timer** — ESP32 must have a hardware watchdog; if main loop hangs, motors stop
5. **Never publish /cmd_vel without safety checks** — planner must verify pose is valid before commanding

---

**VIOLATIONS OF THESE RULES ARE BUGS. FIX THEM BEFORE PROCEEDING.**
