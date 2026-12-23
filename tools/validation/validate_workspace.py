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
# UART message ID -> expected payload byte size in live ROS bridge & firmware
UART_PAYLOAD_CONTRACT = {
    0x01: ("EncoderState", 29),
    0x02: ("ArmFeedback", 21),
    0x10: ("CmdVel", 8),
    0x11: ("ArmCommand", 17),
    0x05: ("Ultrasonic", 10),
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


# ─── Check 5: Arduino Mega firmware sanity ───────────────────────────────────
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


def _report_firmware_hazard(msg: str, strict_firmware: bool):
    if strict_firmware:
        error(msg)
    else:
        warn(msg)


def check_uart_serial_bridge():
    """Verify ROS 2 serial_bridge_node.py matches firmware 0xAA framing, XOR checksum, and payload lengths."""
    print("\n📡 Checking ROS 2 ↔ Arduino Mega UART serial bridge protocol...")
    bridge_py = SRC_DIR / "igvc_control" / "igvc_control" / "serial_bridge_node.py"
    if not bridge_py.exists():
        error("igvc_control/igvc_control/serial_bridge_node.py: missing")
        return

    text = bridge_py.read_text()
    codec_py = bridge_py.parent / 'arm_codec.py'
    arm_codec = codec_py.read_text() if codec_py.exists() else ''
    if not re.search(r'START_BYTE\s*=\s*0xAA', text):
        error("serial_bridge_node.py: missing START_BYTE = 0xAA")
    if "msg_id ^ length" not in text:
        error("serial_bridge_node.py: missing XOR checksum (msg_id ^ length)")

    checks = [
        ("0x01 EncoderState (29B RX)", bool(re.search(r'msg_id\s*==\s*0x01\s+and\s+length\s*==\s*29', text))),
        ("0x02 ArmFeedback (21B v1 / 34B v2 RX)", bool(re.search(r'msg_id\s*==\s*0x02\s+and\s+length\s+in\s+ARM_FB_LENGTHS', text))
         and "ARM_FB_LENGTHS = (ARM_FB_LEN_V1, ARM_FB_LEN_V2)" in arm_codec and "ARM_FB_LEN_V1 = 21" in arm_codec and "ARM_FB_LEN_V2 = 34" in arm_codec),
        ("0x05 Ultrasonic (10B RX)", bool(re.search(r'msg_id\s*==\s*0x05\s+and\s+length\s*==\s*10', text))),
        ("0x20 IMUData (40B RX)", bool(re.search(r'msg_id\s*==\s*0x20\s+and\s+length\s*==\s*40', text))),
        ("0x10 CmdVel (<ff TX)", "'<ff'" in text and "0x10" in text),
        ("0x11 ArmCommand (<4fB TX)", "'<4fB'" in arm_codec and "MSG_ARM_CMD = 0x11" in arm_codec and "encode_arm_cmd" in text),
        ("0x13 ArmConfig (<4HHBBB TX)", "'<4HHBBB'" in arm_codec and "MSG_ARM_CONFIG = 0x13" in arm_codec and "MSG_ARM_CONFIG" in text),
    ]
    for label, passed in checks:
        if passed:
            ok(f"serial_bridge_node.py: {label} OK")
        else:
            error(f"serial_bridge_node.py: {label} mismatch or missing")


def check_mega_firmware(strict_firmware: bool = False):
    """Arduino Mega 2560 firmware (the only low-level board; the ESP32 firmware is archived in archive/esp32/, 2026-12-04)."""
    print("\n🔌 Checking Arduino Mega firmware...")
    fw_dir = WORKSPACE / "firmware" / "mega_controller"
    name = fw_dir.name
    if not fw_dir.exists():
        error(f"firmware/{name}/: directory not found")
        return
    for rel in ("platformio.ini", "src/main.cpp", "include/config.h", "include/protocol.h"):
        if not (fw_dir / rel).exists():
            error(f"firmware/{name}/{rel}: missing")
    ini = fw_dir / "platformio.ini"
    if ini.exists() and "megaatmega2560" not in ini.read_text():
        error(f"firmware/{name}/platformio.ini: does not target megaatmega2560")
    for d in sorted((WORKSPACE / "firmware").iterdir()):
        if d.is_dir() and d.name != name:
            warn(f"firmware/{d.name}/: only firmware/{name} is expected (old boards belong in archive/)")

    _, dup_pins = _collect_pin_definitions(fw_dir / "include")
    for pin, name_a, file_a, name_b, file_b in dup_pins:
        _report_firmware_hazard(f"firmware/{name}/: pin {pin} assigned to both {name_a} ({file_a}) and {name_b} ({file_b})", strict_firmware)

    src = "\n".join(_strip_cpp_comments(f.read_text()) for f in sorted(list((fw_dir / "src").rglob("*.cpp")) + list((fw_dir / "include").rglob("*.h"))))
    if not re.search(r'\b0xAA\b', src, flags=re.IGNORECASE):
        error(f"firmware/{name}/: missing UART 0xAA start byte")
    if not re.search(r'\^=', src):
        error(f"firmware/{name}/: missing XOR checksum (MSG_ID ^ LEN ^ PAYLOAD[i])")
    if not re.search(r'#define\s+WATCHDOG_TIMEOUT_MS\s+500\b', src):
        error(f"firmware/{name}/: missing 500 ms /cmd_vel watchdog (WATCHDOG_TIMEOUT_MS 500)")
    if not re.search(r'#define\s+PIN_ESTOP\s+\d+', src):
        error(f"firmware/{name}/: missing hardware E-stop pin (PIN_ESTOP)")
    for pat, why in ((r'\bmalloc\s*\(', "malloc (8 KB SRAM: no dynamic allocation)"),
                     (r'\bnew\s+[A-Za-z_]', "operator new (8 KB SRAM: no dynamic allocation)"),
                     (r'\bledc(?:Attach|AttachPin|Write)\s*\(', "ESP32 LEDC API (not on the AVR Mega)"),
                     (r'\bxTaskCreate\b|\bIRAM_ATTR\b', "ESP32 / FreeRTOS API (not on the AVR Mega)")):
        if re.search(pat, src):
            error(f"firmware/{name}/: uses {why}")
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
    check_mega_firmware(strict_firmware=args.strict_firmware)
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
