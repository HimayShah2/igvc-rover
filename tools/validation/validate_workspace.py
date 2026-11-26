#!/usr/bin/env python3
"""
IGVC Rover Workspace Validator
==============================
Run this BEFORE every commit and AFTER every code generation session.
Catches common AI-generated code errors that would cause build failures.

Usage:
    python3 tools/validation/validate_workspace.py

Exit codes:
    0 = all checks pass
    1 = one or more checks failed (details printed)
"""

import argparse
import ast
import os
import sys
import re
import xml.etree.ElementTree as ET
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parent.parent.parent
SRC_DIR = WORKSPACE / "src"
ERRORS = []
WARNINGS = []
INPUT_ONLY_GPIO_PINS = {34, 35, 36, 37, 38, 39}
# UART message ID -> expected payload byte size in live ROS bridge & firmware
UART_PAYLOAD_CONTRACT = {
    0x01: ("EncoderState", 29),
    0x02: ("ArmFeedback", 21),
    0x10: ("CmdVel", 8),
    0x11: ("ArmCommand", 17),
    0x20: ("IMUData", 40),
}


def error(msg: str):
    ERRORS.append(f"  ❌ {msg}")


def warn(msg: str):
    WARNINGS.append(f"  ⚠️  {msg}")


def ok(msg: str):
    print(f"  ✅ {msg}")


# ─── Check 1: Every Python package has required files ───────────────────────
def check_python_packages():
    print("\n📦 Checking Python package structure...")
    for pkg_dir in SRC_DIR.iterdir():
        if not pkg_dir.is_dir():
            continue
        pkg_xml = pkg_dir / "package.xml"
        if not pkg_xml.exists():
            error(f"{pkg_dir.name}: missing package.xml")
            continue

        # Parse package.xml to determine build type
        try:
            tree = ET.parse(pkg_xml)
            root = tree.getroot()
            build_type_elem = root.find(".//export/build_type")
            if build_type_elem is None:
                error(f"{pkg_dir.name}: package.xml missing <export><build_type>")
                continue
            build_type = build_type_elem.text
        except ET.ParseError as e:
            error(f"{pkg_dir.name}: package.xml XML parse error: {e}")
            continue

        if build_type == "ament_python":
            # Check required files for ament_python
            required = ["setup.py", "setup.cfg", "package.xml"]
            for f in required:
                if not (pkg_dir / f).exists():
                    error(f"{pkg_dir.name}: missing {f} (ament_python package)")

            # Check resource marker
            resource_dir = pkg_dir / "resource"
            resource_marker = resource_dir / pkg_dir.name
            if not resource_marker.exists():
                error(f"{pkg_dir.name}: missing resource/{pkg_dir.name} marker file")

            # Check __init__.py in package directory
            py_pkg = pkg_dir / pkg_dir.name
            if py_pkg.is_dir() and not (py_pkg / "__init__.py").exists():
                error(f"{pkg_dir.name}: missing {pkg_dir.name}/__init__.py")

            # Validate setup.py doesn't use catkin
            setup_py = pkg_dir / "setup.py"
            if setup_py.exists():
                content = setup_py.read_text()
                if "catkin_pkg" in content:
                    error(f"{pkg_dir.name}/setup.py: contains 'catkin_pkg' (ROS 1!)")
                if "from distutils" in content:
                    error(f"{pkg_dir.name}/setup.py: uses distutils (removed in Python 3.12!)")
                if "entry_points" not in content and "console_scripts" not in content:
                    warn(f"{pkg_dir.name}/setup.py: no console_scripts entry_points (no executable nodes?)")

            # Validate setup.cfg
            setup_cfg = pkg_dir / "setup.cfg"
            if setup_cfg.exists():
                cfg_content = setup_cfg.read_text()
                if pkg_dir.name not in cfg_content:
                    error(f"{pkg_dir.name}/setup.cfg: doesn't reference package name '{pkg_dir.name}'")

        elif build_type == "ament_cmake":
            if not (pkg_dir / "CMakeLists.txt").exists():
                error(f"{pkg_dir.name}: missing CMakeLists.txt (ament_cmake package)")

        ok(f"{pkg_dir.name}: structure OK ({build_type})")


# ─── Check 2: Message definitions syntax ────────────────────────────────────
def check_message_files():
    print("\n📨 Checking message definitions...")
    msgs_dir = SRC_DIR / "igvc_msgs" / "msg"
    if not msgs_dir.exists():
        error("igvc_msgs/msg/ directory not found")
        return

    valid_types = {
        "bool", "int8", "uint8", "int16", "uint16", "int32", "uint32",
        "int64", "uint64", "float32", "float64", "string",
        "byte", "char", "time", "duration",
    }
    # Also allow message references like std_msgs/Header, igvc_msgs/Obstacle
    msg_ref_pattern = re.compile(r'^[a-zA-Z_][a-zA-Z0-9_]*/[A-Z][a-zA-Z0-9]*$')
    array_pattern = re.compile(r'^(.+?)(\[\d*\])$')

    for msg_file in msgs_dir.glob("*.msg"):
        content = msg_file.read_text()
        for line_num, line in enumerate(content.splitlines(), 1):
            stripped = line.strip()
            if not stripped or stripped.startswith('#'):
                continue

            # Remove inline comment
            if '#' in stripped:
                stripped = stripped[:stripped.index('#')].strip()

            parts = stripped.split()
            if len(parts) < 2:
                error(f"{msg_file.name}:{line_num}: invalid line (need type + name): '{stripped}'")
                continue

            type_str = parts[0]
            field_name = parts[1]

            # Handle arrays like int32[6]
            base_type = type_str
            match = array_pattern.match(type_str)
            if match:
                base_type = match.group(1)

            # Handle dynamic arrays like Obstacle[]
            if base_type.endswith('[]'):
                base_type = base_type[:-2]

            # Validate type
            if base_type not in valid_types and not msg_ref_pattern.match(base_type) and not base_type[0].isupper():
                # Could be a local message reference
                if not (msgs_dir / f"{base_type}.msg").exists():
                    warn(f"{msg_file.name}:{line_num}: unknown type '{base_type}'")

            # Validate field name (snake_case)
            if not re.match(r'^[a-z_][a-z0-9_]*$', field_name):
                warn(f"{msg_file.name}:{line_num}: field name '{field_name}' should be snake_case")

        ok(f"{msg_file.name}: syntax OK")


# ─── Check 3: Launch files have generate_launch_description ─────────────────
def check_launch_files():
    print("\n🚀 Checking launch files...")
    for launch_file in SRC_DIR.rglob("*.launch.py"):
        content = launch_file.read_text()
        if "generate_launch_description" not in content:
            error(f"{launch_file.relative_to(SRC_DIR)}: missing generate_launch_description()")
        if "node_executable" in content:
            error(f"{launch_file.relative_to(SRC_DIR)}: uses deprecated 'node_executable' (use 'executable')")
        if 'type=' in content and 'build_type' not in content:
            warn(f"{launch_file.relative_to(SRC_DIR)}: might use ROS1-style 'type=' parameter")
        ok(f"{launch_file.relative_to(SRC_DIR)}: OK")


# ─── Check 4: Python nodes & workspace scripts (no ROS 1 / distutils) ───────
def _check_banned_python_imports(py_file: Path, label: str):
    content = py_file.read_text()
    try:
        tree = ast.parse(content, filename=str(py_file))
    except SyntaxError as exc:
        error(f"{label}: Python syntax error: {exc}")
        return

    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                root_mod = alias.name.split('.')[0]
                if root_mod == "rospy":
                    error(f"{label}:{node.lineno}: imports 'rospy' (ROS 1! Use rclpy)")
                elif root_mod == "distutils":
                    error(f"{label}:{node.lineno}: imports 'distutils' (removed in Python 3.12!)")
                elif root_mod in ("catkin", "catkin_pkg"):
                    error(f"{label}:{node.lineno}: imports '{root_mod}' (ROS 1!)")
        elif isinstance(node, ast.ImportFrom) and node.module:
            root_mod = node.module.split('.')[0]
            if root_mod == "rospy":
                error(f"{label}:{node.lineno}: imports from 'rospy' (ROS 1! Use rclpy)")
            elif root_mod == "distutils":
                error(f"{label}:{node.lineno}: imports from 'distutils' (removed in Python 3.12!)")
            elif root_mod in ("catkin", "catkin_pkg"):
                error(f"{label}:{node.lineno}: imports from '{root_mod}' (ROS 1!)")


def check_python_nodes():
    print("\n🐍 Checking Python nodes and workspace scripts...")
    for py_file in SRC_DIR.rglob("*_node.py"):
        content = py_file.read_text()
        rel = py_file.relative_to(SRC_DIR)

        if "def main(" not in content:
            error(f"{rel}: missing def main() function")

        if "rclpy.init" not in content:
            warn(f"{rel}: missing rclpy.init() call")

        if "rclpy.spin" not in content and "rclpy.spin_once" not in content:
            warn(f"{rel}: missing rclpy.spin() call")

        if "rclpy.shutdown" not in content:
            warn(f"{rel}: missing rclpy.shutdown() call")

        ok(f"{rel}: OK")

    # Enforce zero rospy / distutils imports across all Python files in src/ and tools/
    self_path = Path(__file__).resolve()
    for base_dir in (SRC_DIR, WORKSPACE / "tools"):
        if not base_dir.exists():
            continue
        for py_file in base_dir.rglob("*.py"):
            if py_file.resolve() == self_path:
                continue
            _check_banned_python_imports(py_file, str(py_file.relative_to(WORKSPACE)))


# ─── Check 5: ESP32 firmware sanity ─────────────────────────────────────────
def _strip_cpp_comments(text: str) -> str:
    text = re.sub(r'/\*.*?\*/', ' ', text, flags=re.DOTALL)
    text = re.sub(r'//[^\n]*', ' ', text)
    return text


def _collect_pin_definitions(fw_dir: Path) -> tuple[dict, list]:
    """Resolve integer #define / const pin constants and detect duplicate GPIO assignments."""
    pin_map = {}
    gpio_owners = {}
    duplicates = []
    for src_file in list(fw_dir.rglob("*.h")) + list(fw_dir.rglob("*.hpp")) + list(fw_dir.rglob("*.cpp")) + list(fw_dir.rglob("*.c")):
        cleaned = _strip_cpp_comments(src_file.read_text())
        entries = list(re.findall(r'^\s*#define\s+([A-Za-z_][A-Za-z0-9_]*)\s+(\d+)\b', cleaned, flags=re.MULTILINE))
        entries += list(re.findall(r'\b(?:constexpr|const)\s+(?:uint8_t|int|unsigned)\s+([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(\d+)\s*;', cleaned))
        for name, val_str in entries:
            val = int(val_str)
            pin_map[name] = val
            # Heuristic: track pin-like names so physical GPIO collisions (e.g. ENC6_B & ESTOP_PIN) surface
            if any(tok in name.upper() for tok in ("PIN", "PWM", "ENC", "ESTOP", "SERVO", "ADC")):
                prev = gpio_owners.get(val)
                if prev and prev[0] != name:
                    duplicates.append((val, prev[0], prev[1], name, src_file.name))
                else:
                    gpio_owners[val] = (name, src_file.name)
    return pin_map, duplicates


def _resolve_pin_expr(expr: str, pin_map: dict):
    token = expr.strip()
    if token.isdigit():
        return int(token)
    return pin_map.get(token)


def _report_firmware_hazard(msg: str, strict_firmware: bool):
    if strict_firmware:
        error(msg)
    else:
        warn(msg)


def _check_uart_framing_fw(name: str, all_fw: str, strict_firmware: bool):
    """Verify UART 0xAA start byte, XOR checksum, expected payload sizes, and safe RX parsing."""
    if not re.search(r'\b0xAA\b', all_fw, flags=re.IGNORECASE):
        error(f"firmware/{name}/: missing UART 0xAA START_BYTE framing constant")

    # Verify iterative XOR checksum against msg_id ^ len (literal or constant) and payload bytes
    has_xor_header = bool(
        re.search(
            r'(\^=\s*len|\b(?:id|msg_id|MSG_[A-Z0-9_]+|0x[0-9A-Fa-f]+)\s*\^\s*(?:len|length|\d+)\b)',
            all_fw,
        )
    )
    has_xor_payload = bool(re.search(r'\^\=\s*payload\s*\[', all_fw))
    if not (has_xor_header and has_xor_payload):
        error(f"firmware/{name}/: missing XOR checksum computation (MSG_ID ^ LEN ^ PAYLOAD[i])")

    # Check per-firmware message ID & payload length contract parity
    if name == "esp32_motor_controller":
        if not re.search(r'uint8_t\s+payload\s*\[\s*29\s*\]', all_fw):
            error("firmware/esp32_motor_controller/: EncoderState (0x01) payload size must be 29 bytes")
        if not re.search(r'id\s*==\s*MSG_CMD_VEL\s*&&\s*len\s*==\s*8\b', all_fw):
            error("firmware/esp32_motor_controller/: CmdVel (0x10) RX handler must check len == 8")
    elif name == "esp32_arm_controller":
        if not re.search(r'uint8_t\s+payload\s*\[\s*21\s*\]', all_fw):
            error("firmware/esp32_arm_controller/: ArmFeedback (0x02) payload size must be 21 bytes")
        if not re.search(r'(?:msg_id|rx_id)\s*==\s*MSG_ARM_CMD\s*&&\s*(?:len|rx_len)\s*(?:>=|==)\s*17\b', all_fw):
            error("firmware/esp32_arm_controller/: ArmCommand (0x11) RX handler must require >= 17 bytes")
    elif name == "esp32_imu_bridge":
        if not re.search(r'uint8_t\s+payload\s*\[\s*40\s*\]', all_fw):
            error("firmware/esp32_imu_bridge/: IMUData (0x20) payload size must be 40 bytes")

    # Static RX parser hazard checks (bounds guard against payload[N] overflow & split-frame header consume)
    buf_m = re.search(r'uint8_t\s+payload\s*\[\s*(\d+)\s*\][^;]*;[\s\S]{0,200}?Serial\.readBytes\s*\(\s*payload\s*,\s*([A-Za-z_]\w*)\s*\)', all_fw)
    if buf_m:
        buf_size, len_var = buf_m.group(1), buf_m.group(2)
        if not re.search(rf'\b{re.escape(len_var)}\s*(?:>|>=)\s*(?:{buf_size}|sizeof\s*\(\s*payload\s*\))', all_fw):
            _report_firmware_hazard(
                f"firmware/{name}/: Serial.readBytes(payload, {len_var}) lacks bounds guard for payload[{buf_size}]",
                strict_firmware,
            )

    if re.search(r'Serial\.read\s*\(\s*\)[\s\S]{0,160}?Serial\.available\s*\(\s*\)\s*<\s*\(?\s*(?:len|length)\s*\+\s*1', all_fw):
        _report_firmware_hazard(
            f"firmware/{name}/: Serial.read() consumes frame header before checking Serial.available() < len + 1 (split-frame desync risk)",
            strict_firmware,
        )


def _check_motor_watchdog(all_fw: str):
    """Verify strict 500 ms /cmd_vel watchdog initialization, refresh on 0x10 only, and zero cutoff."""
    has_500ms = (
        bool(re.search(r'#define\s+WATCHDOG_TIMEOUT_MS\s+500\b', all_fw))
        or bool(re.search(r'\bWATCHDOG_TIMEOUT_MS\s*=\s*500\b', all_fw))
    )
    has_setup_init = bool(re.search(r'void\s+setup\s*\([^)]*\)\s*\{[\s\S]*?last_cmd_time\s*=\s*millis\s*\(\s*\)\s*;', all_fw))
    cmd_handler = re.search(r'processIncomingPacket\s*\([^)]*\)\s*\{([\s\S]*?)^\}', all_fw, flags=re.MULTILINE)
    has_cmd_refresh = bool(
        cmd_handler
        and ("MSG_CMD_VEL" in cmd_handler.group(1) or "0x10" in cmd_handler.group(1))
        and "last_cmd_time = millis()" in cmd_handler.group(1)
    )
    timeout_block = re.search(
        r'if\s*\(\s*now\s*-\s*last_cmd_time\s*>\s*(?:WATCHDOG_TIMEOUT_MS|500)\s*\)\s*\{([^}]*)\}',
        all_fw,
    )
    has_zero_cutoff = bool(
        timeout_block
        and (
            "stopAllMotors" in timeout_block.group(1)
            or (
                re.search(r'target_v\s*=\s*0(?:\.0f?)?', timeout_block.group(1))
                and re.search(r'target_w\s*=\s*0(?:\.0f?)?', timeout_block.group(1))
            )
        )
    )
    if not (has_500ms and has_setup_init and has_cmd_refresh and has_zero_cutoff):
        error("firmware/esp32_motor_controller/: missing or incomplete 500 ms cmd_vel watchdog (setup init, 0x10-only refresh, or zero-velocity cutoff)")


def _check_arm_watchdog(all_fw: str):
    """Verify 500 ms /arm_cmd watchdog freezes joint slew if command stream drops."""
    has_500ms = bool(re.search(r'#define\s+(?:ARM_)?WATCHDOG_TIMEOUT_MS\s+500\b', all_fw))
    has_setup_init = bool(re.search(r'void\s+setup\s*\([^)]*\)\s*\{[\s\S]*?last_cmd_time\s*=\s*millis\s*\(\s*\)\s*;', all_fw))
    has_loop_check = bool(
        re.search(r'now\s*-\s*last_cmd_time\s*>\s*(?:ARM_)?WATCHDOG_TIMEOUT_MS', all_fw)
        and re.search(r'arm_target_angles\s*\[\s*i\s*\]\s*=\s*arm_current_angles\s*\[\s*i\s*\]', all_fw)
    )
    if not (has_500ms and has_setup_init and has_loop_check):
        error("firmware/esp32_arm_controller/: missing 500 ms arm_cmd watchdog (setup init or timeout target hold)")


def check_uart_serial_bridge():
    """Verify ROS 2 serial_bridge_node.py matches firmware 0xAA framing, XOR checksum, and payload lengths."""
    print("\n📡 Checking ROS 2 ↔ ESP32 UART serial bridge protocol...")
    bridge_py = SRC_DIR / "igvc_control" / "igvc_control" / "serial_bridge_node.py"
    if not bridge_py.exists():
        error("igvc_control/igvc_control/serial_bridge_node.py: missing")
        return

    text = bridge_py.read_text()
    if not re.search(r'START_BYTE\s*=\s*0xAA', text):
        error("serial_bridge_node.py: missing START_BYTE = 0xAA")
    if "msg_id ^ length" not in text:
        error("serial_bridge_node.py: missing XOR checksum (msg_id ^ length)")

    checks = [
        ("0x01 EncoderState (29B RX)", bool(re.search(r'msg_id\s*==\s*0x01\s+and\s+length\s*==\s*29', text))),
        ("0x02 ArmFeedback (21B RX)", bool(re.search(r'msg_id\s*==\s*0x02\s+and\s+length\s*==\s*21', text))),
        ("0x20 IMUData (40B RX)", bool(re.search(r'msg_id\s*==\s*0x20\s+and\s+length\s*==\s*40', text))),
        ("0x10 CmdVel (<ff TX)", "'<ff'" in text and "0x10" in text),
        ("0x11 ArmCommand (<ffffB TX)", "'<ffffB'" in text and "0x11" in text),
    ]
    for label, passed in checks:
        if passed:
            ok(f"serial_bridge_node.py: {label} OK")
        else:
            error(f"serial_bridge_node.py: {label} mismatch or missing")


def check_esp32_firmware(strict_firmware: bool = False):
    print("\n🔌 Checking ESP32 firmware...")
    fw_dirs = [
        WORKSPACE / "firmware" / "esp32_motor_controller",
        WORKSPACE / "firmware" / "esp32_imu_bridge",
        WORKSPACE / "firmware" / "esp32_arm_controller",
    ]

    for fw_dir in fw_dirs:
        name = fw_dir.name
        if not fw_dir.exists():
            error(f"firmware/{name}/: directory not found")
            continue

        if not (fw_dir / "platformio.ini").exists():
            error(f"firmware/{name}/platformio.ini: missing")

        if not (fw_dir / "src" / "main.cpp").exists():
            error(f"firmware/{name}/src/main.cpp: missing")

        ini_file = fw_dir / "platformio.ini"
        if ini_file.exists():
            ini_content = ini_file.read_text()
            if "esp32dev" not in ini_content and "esp32" not in ini_content.lower():
                warn(f"firmware/{name}/platformio.ini: doesn't target ESP32")

        pin_map, dup_pins = _collect_pin_definitions(fw_dir)
        for gpio, name_a, file_a, name_b, file_b in dup_pins:
            _report_firmware_hazard(
                f"firmware/{name}/: GPIO {gpio} assigned to both {name_a} ({file_a}) and {name_b} ({file_b})",
                strict_firmware,
            )

        combined_clean_src = []
        src_files = (
            list(fw_dir.rglob("*.cpp"))
            + list(fw_dir.rglob("*.c"))
            + list(fw_dir.rglob("*.h"))
            + list(fw_dir.rglob("*.hpp"))
        )
        for src_file in src_files:
            raw_content = src_file.read_text()
            cleaned = _strip_cpp_comments(raw_content)
            combined_clean_src.append(cleaned)

            if re.search(r'\banalogWrite\s*\(', cleaned):
                error(f"firmware/{name}/{src_file.name}: uses analogWrite (not available on ESP32! Use ledcWrite)")

            if src_file.suffix in (".cpp", ".c") and "std::thread" in cleaned:
                warn(f"firmware/{name}/{src_file.name}: uses std::thread (prefer FreeRTOS xTaskCreate on ESP32)")

            # Check every attachInterrupt handler has IRAM_ATTR
            for isr_fn in re.findall(r'attachInterrupt\s*\([^,]+,\s*([A-Za-z_][A-Za-z0-9_]*)\s*,', cleaned):
                if not re.search(rf'\bIRAM_ATTR\s+{re.escape(isr_fn)}\b', cleaned):
                    error(f"firmware/{name}/{src_file.name}: ISR '{isr_fn}' missing IRAM_ATTR attribute")

            # Check GPIO34-39 never configured or driven as outputs (ESP32 input-only pins)
            for pin_expr, mode_expr in re.findall(r'\bpinMode\s*\(\s*([^,()]+?)\s*,\s*(OUTPUT(?:_OPEN_DRAIN)?|INPUT_PULLUP|INPUT_PULLDOWN)\s*\)', cleaned):
                pin_num = _resolve_pin_expr(pin_expr, pin_map)
                if pin_num in INPUT_ONLY_GPIO_PINS:
                    if mode_expr.startswith("OUTPUT"):
                        error(f"firmware/{name}/{src_file.name}: GPIO {pin_num} ({pin_expr.strip()}) is input-only; cannot be {mode_expr}")
                    else:
                        _report_firmware_hazard(
                            f"firmware/{name}/{src_file.name}: GPIO {pin_num} ({pin_expr.strip()}) has no internal pull resistor; {mode_expr} is ineffective",
                            strict_firmware,
                        )

            for fn_name, pin_expr in re.findall(r'\b(digitalWrite|ledcAttach|ledcAttachPin|ledcWrite)\s*\(\s*([^,()]+?)\s*,', cleaned):
                pin_num = _resolve_pin_expr(pin_expr, pin_map)
                if pin_num in INPUT_ONLY_GPIO_PINS:
                    error(f"firmware/{name}/{src_file.name}: {fn_name} targets input-only GPIO {pin_num} ({pin_expr.strip()})")

            for pin_expr in re.findall(r'\.\s*attach\s*\(\s*([^,()]+?)(?:\s*,|\s*\))', cleaned):
                pin_num = _resolve_pin_expr(pin_expr, pin_map)
                if pin_num in INPUT_ONLY_GPIO_PINS:
                    error(f"firmware/{name}/{src_file.name}: servo/PWM attach targets input-only GPIO {pin_num} ({pin_expr.strip()})")

        all_fw = "\n".join(combined_clean_src)
        _check_uart_framing_fw(name, all_fw, strict_firmware)

        if name == "esp32_motor_controller":
            _check_motor_watchdog(all_fw)
        elif name == "esp32_arm_controller":
            _check_arm_watchdog(all_fw)

        ok(f"firmware/{name}/: OK")


# ─── Check 6: package.xml dependency consistency ────────────────────────────
def check_package_dependencies():
    print("\n🔗 Checking package.xml dependencies...")
    for pkg_dir in SRC_DIR.iterdir():
        if not pkg_dir.is_dir():
            continue
        pkg_xml = pkg_dir / "package.xml"
        if not pkg_xml.exists():
            continue

        try:
            tree = ET.parse(pkg_xml)
            root = tree.getroot()
        except ET.ParseError:
            continue  # Already caught in check 1

        # Check format version
        fmt = root.get("format")
        if fmt and int(fmt) < 3:
            warn(f"{pkg_dir.name}/package.xml: format version {fmt} (should be 3 for ROS 2)")

        # Check required elements
        for tag in ["name", "version", "description", "maintainer", "license"]:
            if root.find(tag) is None:
                error(f"{pkg_dir.name}/package.xml: missing <{tag}> element")

        # Cross-check: if Python files import igvc_msgs, package.xml must depend on it
        py_pkg_dir = pkg_dir / pkg_dir.name
        if py_pkg_dir.is_dir():
            for py_file in py_pkg_dir.rglob("*.py"):
                content = py_file.read_text()
                if "igvc_msgs" in content:
                    deps_text = ET.tostring(root, encoding='unicode')
                    if "igvc_msgs" not in deps_text:
                        error(f"{pkg_dir.name}: Python code imports igvc_msgs but package.xml doesn't depend on it")
                    break

        ok(f"{pkg_dir.name}/package.xml: dependencies OK")


# ─── Main ────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="Validate IGVC Rover workspace, firmware, and UART contracts.")
    parser.add_argument(
        "--strict-firmware",
        action="store_true",
        help="Treat firmware GPIO/UART buffer hazards as hard errors instead of warnings.",
    )
    args = parser.parse_args()

    print(f"🔍 Validating IGVC Rover workspace: {WORKSPACE}")
    print(f"   Source directory: {SRC_DIR}")

    if not SRC_DIR.exists():
        print(f"\n❌ FATAL: {SRC_DIR} does not exist!")
        sys.exit(1)

    check_python_packages()
    check_message_files()
    check_launch_files()
    check_python_nodes()
    check_esp32_firmware(strict_firmware=args.strict_firmware)
    check_uart_serial_bridge()
    check_package_dependencies()

    print("\n" + "=" * 60)
    if WARNINGS:
        print(f"\n⚠️  WARNINGS ({len(WARNINGS)}):")
        for w in WARNINGS:
            print(w)

    if ERRORS:
        print(f"\n❌ ERRORS ({len(ERRORS)}):")
        for e in ERRORS:
            print(e)
        print(f"\n💥 VALIDATION FAILED — {len(ERRORS)} error(s) found")
        sys.exit(1)
    else:
        print(f"\n✅ ALL CHECKS PASSED ({len(WARNINGS)} warning(s))")
        sys.exit(0)


if __name__ == "__main__":
    main()
