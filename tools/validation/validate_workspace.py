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

import os
import sys
import re
import xml.etree.ElementTree as ET
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parent.parent.parent
SRC_DIR = WORKSPACE / "src"
ERRORS = []
WARNINGS = []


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


# ─── Check 4: Python nodes have main() and correct structure ────────────────
def check_python_nodes():
    print("\n🐍 Checking Python node files...")
    for py_file in SRC_DIR.rglob("*_node.py"):
        content = py_file.read_text()

        if "def main(" not in content:
            error(f"{py_file.relative_to(SRC_DIR)}: missing def main() function")

        if "rclpy.init" not in content:
            warn(f"{py_file.relative_to(SRC_DIR)}: missing rclpy.init() call")

        if "rclpy.spin" not in content and "rclpy.spin_once" not in content:
            warn(f"{py_file.relative_to(SRC_DIR)}: missing rclpy.spin() call")

        if "rclpy.shutdown" not in content:
            warn(f"{py_file.relative_to(SRC_DIR)}: missing rclpy.shutdown() call")

        # Check for ROS 1 patterns
        if "rospy" in content:
            error(f"{py_file.relative_to(SRC_DIR)}: uses 'rospy' (ROS 1! Use rclpy)")

        if "from catkin" in content:
            error(f"{py_file.relative_to(SRC_DIR)}: imports catkin (ROS 1!)")

        ok(f"{py_file.relative_to(SRC_DIR)}: OK")


# ─── Check 5: ESP32 firmware sanity ─────────────────────────────────────────
def check_esp32_firmware():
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

        # Check platformio.ini for correct board
        ini_file = fw_dir / "platformio.ini"
        if ini_file.exists():
            ini_content = ini_file.read_text()
            if "esp32dev" not in ini_content and "esp32" not in ini_content.lower():
                warn(f"firmware/{name}/platformio.ini: doesn't target ESP32")

        # Check for common ESP32 mistakes in source
        for cpp_file in fw_dir.rglob("*.cpp"):
            content = cpp_file.read_text()
            if "analogWrite" in content:
                error(f"firmware/{name}/{cpp_file.name}: uses analogWrite (not available on ESP32! Use ledcWrite)")
            if "std::thread" in content:
                warn(f"firmware/{name}/{cpp_file.name}: uses std::thread (prefer FreeRTOS xTaskCreate on ESP32)")

        for h_file in fw_dir.rglob("*.h"):
            content = h_file.read_text()
            # Check ISR functions have IRAM_ATTR
            if "attachInterrupt" in content and "IRAM_ATTR" not in content:
                warn(f"firmware/{name}/{h_file.name}: uses attachInterrupt but no IRAM_ATTR on ISR")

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
    print(f"🔍 Validating IGVC Rover workspace: {WORKSPACE}")
    print(f"   Source directory: {SRC_DIR}")

    if not SRC_DIR.exists():
        print(f"\n❌ FATAL: {SRC_DIR} does not exist!")
        sys.exit(1)

    check_python_packages()
    check_message_files()
    check_launch_files()
    check_python_nodes()
    check_esp32_firmware()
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
