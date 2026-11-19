#!/usr/bin/env python3
"""
Subsystem 05: Interactive Vision Calibration Utility.
Calibrates HSV color thresholds, CLAHE clip limit, and edge parameters
for real outdoor sunlight and turf grass background.
"""

import sys
import numpy as np

def print_tuning_guide():
    print("=" * 60)
    print(" 🎨 SUBSYSTEM 05: VISION THRESHOLD TUNING GUIDE")
    print("=" * 60)
    print("Recommended parameters for Robofest 6.0 turf under bright sun:\n")
    print("1. White Lane Boundary Detection (HSV Space):")
    print("   - Low H:  0       Low S:  0       Low V: 190")
    print("   - High H: 180     High S: 65      High V: 255")
    print("   - Note: Keep Saturation limit low (<65) to reject yellowish dry grass.\n")
    print("2. Pothole / Mud Hole Detection (Grayscale & Contour):")
    print("   - Grayscale Intensity Threshold: < 65")
    print("   - Aspect Ratio filter: 0.4 to 1.6 (rejects long narrow tire ruts)")
    print("   - Circularity (4*pi*Area / P^2): > 0.45\n")
    print("3. Adaptive Contrast Enhancement (CLAHE):")
    print("   - Clip Limit: 3.0")
    print("   - Tile Grid Size: 8x8")
    print("   - Purpose: Equalizes harsh shadow boundaries under midday trees.\n")
    print("=" * 60)
    print("Apply calibrated parameters in: src/igvc_perception/config/camera_params.yaml")
    print("=" * 60)

if __name__ == '__main__':
    print_tuning_guide()
