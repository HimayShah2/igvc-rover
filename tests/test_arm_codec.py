"""igvc_control/arm_codec.py (pure): 0x02 v1/v2 decode, 0x11 and 0x13 encode, against the firmware struct layouts.

The byte layouts are cross-checked with the REAL firmware structs by compiling a tiny C++ file that prints sizeof() and offsetof()
of the packed structs exactly as main.cpp declares them (skipped without g++)."""
import math
import os
import re
import shutil
import struct
import subprocess
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_control'))
from igvc_control.arm_codec import (ARM_FB_LEN_V1, ARM_FB_LEN_V2, decode_arm_feedback, encode_arm_cmd, encode_arm_config)  # noqa: E402


def test_v1_and_v2_decode():
    v1 = struct.pack('<4fBf', 0.1, 0.2, 0.3, 0.4, 1, 0.5)
    d = decode_arm_feedback(v1)
    assert d['estimate_valid'] is False and d['gripper_state'] and abs(d['grip_current'] - 0.5) < 1e-6 and d['current_valid']
    v2 = v1 + struct.pack('<HHHBBBI', 1600, 530, 512, 0x02 | 0x20 | 0x08, 0, 9, 42)
    d = decode_arm_feedback(v2)
    assert d['estimate_valid'] and d['frozen'] and d['grip_contact'] and d['current_valid'] and not d['moving']
    assert d['gripper_us'] == 1600 and d['grip_adc_raw'] == 530 and d['grip_adc_zero'] == 512 and d['waypoints_reached'] == 9
    assert abs(d['gripper_position'] - 0.5) < 1e-9
    assert decode_arm_feedback(v2[:30]) is None


def test_nan_current_means_no_sensor():
    d = decode_arm_feedback(struct.pack('<4fBf', 0, 0, 0, 0, 0, float('nan')) + bytes(13))
    assert not d['current_valid'] and math.isnan(d['grip_current'])


def test_encode_cmd_and_config():
    assert len(encode_arm_cmd([0.1, 0.2, 0.3, 0.4], True)) == 17 and encode_arm_cmd([0, 0, 0, 0], True)[-1] == 1
    p = encode_arm_config([1.2, 1.0, 1.0, 1.0], 1200, 60, 0.6, 300)
    assert len(p) == 13 and struct.unpack('<4HHBBB', p) == (1200, 1000, 1000, 1000, 1200, 60, 12, 30)
    with pytest.raises(ValueError):
        encode_arm_config([0.01, 1, 1, 1], 1200, 60, 0.6, 300)


@pytest.mark.skipif(shutil.which('g++') is None, reason='needs g++')
def test_layout_matches_the_firmware_struct(tmp_path):
    main = open(os.path.join(ROOT, 'firmware', 'mega_controller', 'src', 'main.cpp')).read()
    decl = re.search(r'struct __attribute__\(\(packed\)\) ArmFeedbackPacket\s*\{.*?\};', main, re.S).group(0)
    src = tmp_path / 'lay.cpp'
    src.write_text('#include <cstdio>\n#include <cstddef>\n#include <stdint.h>\n' + decl +
                   '\nint main(){printf("%zu %zu %zu %zu\\n", sizeof(ArmFeedbackPacket), offsetof(ArmFeedbackPacket, gripper_us),'
                   ' offsetof(ArmFeedbackPacket, flags), offsetof(ArmFeedbackPacket, mega_ms));}\n')
    exe = tmp_path / 'lay'
    subprocess.run(['g++', '-std=c++11', str(src), '-o', str(exe)], check=True)
    size, o_gus, o_flags, o_ms = (int(v) for v in subprocess.run([str(exe)], capture_output=True, text=True, check=True).stdout.split())
    assert size == ARM_FB_LEN_V2 and o_gus == ARM_FB_LEN_V1 and o_flags == ARM_FB_LEN_V1 + 6 and o_ms == ARM_FB_LEN_V2 - 4
