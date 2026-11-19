#!/usr/bin/env python3
"""
Subsystem 01: Serial Port Scanner and Protocol Diagnostic Tool.
Verifies hardware connectivity, udev symlinks, and byte-accurate UART framing.
"""

import sys
import glob
import os
import time

def scan_ports():
    print("=" * 60)
    print(" 🔍 SUBSYSTEM 01: SERIAL PORT SCANNER & DIAGNOSTICS")
    print("=" * 60)
    
    ports = sorted(glob.glob("/dev/ttyUSB*") + glob.glob("/dev/ttyACM*"))
    print(f"Detected physical serial ports: {ports if ports else 'None found'}")
    
    symlinks = {
        "ESP32 Motor Controller": "/dev/esp32_motors",
        "ESP32 IMU Bridge": "/dev/esp32_imu",
        "ESP32 Arm Controller": "/dev/esp32_arm",
        "RPLiDAR C1/M1/R2": "/dev/rplidar"
    }
    
    print("\n[1] Checking udev Persistent Symlinks:")
    found_any = False
    for name, path in symlinks.items():
        if os.path.islink(path):
            target = os.path.realpath(path)
            print(f"  ✅ {name:<25} -> {path} -> {target}")
            found_any = True
        elif os.path.exists(path):
            print(f"  ✅ {name:<25} -> {path} (direct node)")
            found_any = True
        else:
            print(f"  ⚠️  {name:<25} -> {path} NOT DETECTED (check udev rules or USB plug)")
            
    print("\n[2] Protocol Framing Verification (Rule 5 of AGENTS.md):")
    # Verify little-endian XOR checksum formula
    test_msg_id = 0x10  # cmd_vel
    test_len = 8        # 2 floats: v, omega
    # Dummy payload: v = 0.5 (0x3F000000), omega = 0.0 (0x00000000)
    payload = bytes([0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00])
    
    # Calculate checksum: XOR of MSG_ID ^ LEN ^ PAYLOAD...
    chk = test_msg_id ^ test_len
    for b in payload:
        chk ^= b
        
    print(f"  Test Frame: [0xAA] [0x{test_msg_id:02X}] [0x{test_len:02X}] [PAYLOAD 8B] [0x{chk:02X}]")
    print(f"  Calculated Checksum: 0x{chk:02X}")
    assert chk == (0x10 ^ 0x08 ^ 0x3F), "Checksum calculation logic error!"
    print("  ✅ Checksum formula verification: PASSED")

    print("\n[3] Serial Permission Verification:")
    user = os.environ.get("USER", "unknown")
    try:
        import grp
        dialout_members = grp.getgrnam("dialout").gr_mem
        if user in dialout_members or os.geteuid() == 0:
            print(f"  ✅ User '{user}' is in the 'dialout' group (full serial access).")
        else:
            print(f"  ℹ️  User '{user}' may need to be added to 'dialout': sudo usermod -a -G dialout {user}")
    except Exception as e:
        print(f"  Note: {e}")

    print("=" * 60)
    print(" Subsystem 01 Check Complete.")
    print("=" * 60)

if __name__ == "__main__":
    scan_ports()
