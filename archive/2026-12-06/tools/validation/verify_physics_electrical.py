#!/usr/bin/env python3
"""
IGVC Autonomous Rover — Physics, Dynamics, Motor Torque & Electrical Power Audit
Robofest Gujarat 6.0 | Mechanical & Electrical Engineering Truth

Validates:
1. Vehicle Mass & Gravitational Load Distribution (15 kg design mass + 1.0 kg payload)
2. Incline Traction & Minimum Torque Sizing (15° competition ramp & 40° rulebook test)
3. 6WD Skid-Steer Motor Torque Sizing & Safety Margin (RMCS-5030 40 kgf·cm)
4. Gripper Clamping Force & Form-Closure Friction Balance (5x MG996R Servos)
5. Electrical Power Rail Budget & Current Draw Sizing:
   - 12.8V Main Traction Rail (6x RMCS-5030 via 3x BTS7960)
   - 5.1V Compute Rail (Raspberry Pi 5 16GB Cortex-A76 @ 5A peak)
   - 5.0V MCU & Sensor Rail (Arduino Mega 2560, RPLiDAR C1, BNO085)
   - 6.0V Manipulator Servo Rail (5x MG996R @ 5A buck)
6. Battery Capacity, Continuous C-Rating & Usable Runtime Calculation (20Ah 4S LiFePO4)
7. Wiring Harness Wire Gauge (AWG) & I2R Copper Thermal Loss Analysis
"""

import sys
import math
import numpy as np


class PhysicsAndElectricalAuditor:
    def __init__(self):
        # ----------------- PHYSICAL PARAMETERS -----------------
        self.mass_chassis = 15.0        # kg (nominal vehicle curb mass)
        self.mass_payload = 1.0         # kg (maximum challenge payload)
        self.m_total = self.mass_chassis + self.mass_payload  # 16.0 kg
        self.g = 9.80665                # m/s^2

        self.r_wheel = 0.10             # meters (200 mm diameter)
        self.track_width = 0.58         # meters
        self.num_wheels = 6
        self.gearbox_ratio = 50.0       # nominal multi-stage planetary
        self.cpr_encoder = 39524.0

        # Terrain friction & incline
        self.theta_comp_ramp_deg = 15.0 # Competition ramp slope
        self.theta_max_rule_deg = 40.0  # Rulebook maximum proof slope
        self.mu_rolling = 0.05          # Rolling friction coefficient (tires on wood/deck)
        self.mu_skid = 0.35             # Skid-steer scrub coefficient
        self.load_uneven_factor = 1.5   # Rocker-bogie uneven wheel loading factor

        # RMCS-5030 Planetary Motor Specifications
        self.motor_v_nom = 12.0         # Volts
        self.motor_rpm_rated = 60.0     # RPM
        self.motor_w_rated = (self.motor_rpm_rated * 2.0 * math.pi) / 60.0 # ~6.283 rad/s
        self.motor_rated_torque_kgfcm = 40.0  # kgf*cm
        self.motor_rated_torque_Nm = self.motor_rated_torque_kgfcm * 0.0980665 # ~3.923 N*m
        self.motor_stall_torque_Nm = 11.77    # > 120 kgf*cm (~11.77 N*m)
        self.motor_eff = 0.75           # Mechanical-to-electrical efficiency

        # BTS7960 Driver Specifications
        self.driver_peak_current = 43.0 # Amperes per channel
        self.driver_cont_current = 18.0 # Amperes with heatsink

        # Gripper & Servo Specifications (MG996R)
        self.servo_stall_torque_Nm = 1.0      # 10.2 kgf*cm at 6.0V (~1.0 N*m)
        self.finger_lever_radius = 0.035      # 35 mm pivot-to-contact distance
        self.gripper_linkage_eff = 0.55       # Pivot friction efficiency
        self.num_gripper_fingers = 3

        # ----------------- ELECTRICAL PARAMETERS -----------------
        # Battery Pack (4S LiFePO4)
        self.bat_v_nom = 12.8           # Volts (3.2V x 4)
        self.bat_v_full = 14.6          # Volts
        self.bat_v_cutoff = 10.0        # Volts
        self.bat_capacity_Ah = 20.0     # Ampere-hours
        self.bat_bms_cont_discharge = 50.0  # Amperes continuous
        self.bat_usable_dod = 0.85      # 85% depth-of-discharge for cell longevity

        # Voltage Regulators & Subsystem Rails
        self.buck_eff = 0.90            # Synchronous buck efficiency

        # Results log
        self.results = []
        self.passed_count = 0
        self.total_count = 0

    def check(self, category: str, test_name: str, passed: bool, details: str):
        self.total_count += 1
        if passed:
            self.passed_count += 1
        status = "✅ PASS" if passed else "❌ FAIL"
        self.results.append({
            'cat': category, 'name': test_name, 'passed': passed, 'details': details
        })
        print(f"  [{status}] {test_name}: {details}")

    # =========================================================================
    # 1. MECHANICAL & DYNAMICS AUDIT
    # =========================================================================
    def audit_mechanics_and_dynamics(self):
        cat = "1. Mechanics & Torque Sizing"
        print("\n" + "=" * 75)
        print("⚙️  AUDITING MECHANICAL PHYSICS, INCLINES, & MOTOR TORQUE SIZING")
        print("=" * 75)

        # 1.1 Incline Tractive Force on 15° Competition Ramp
        # F_tractive = m * g * (sin(theta) + mu * cos(theta))
        theta_15_rad = math.radians(self.theta_comp_ramp_deg)
        f_incline_15 = self.m_total * self.g * (math.sin(theta_15_rad) + self.mu_rolling * math.cos(theta_15_rad))
        # Total force with 1.3x acceleration reserve
        f_total_15 = f_incline_15 * 1.30
        f_per_wheel_15 = (f_total_15 / self.num_wheels) * self.load_uneven_factor
        tau_wheel_15_Nm = f_per_wheel_15 * self.r_wheel
        tau_wheel_15_kgfcm = tau_wheel_15_Nm / 0.0980665

        c1 = (tau_wheel_15_kgfcm < self.motor_rated_torque_kgfcm * 0.5)
        self.check(cat, "1.1 Competition 15° Ramp Torque Requirement", c1,
                   f"Req Torque: {tau_wheel_15_kgfcm:.2f} kgf·cm ({tau_wheel_15_Nm:.2f} N·m) per wheel | "
                   f"Rated capacity: {self.motor_rated_torque_kgfcm:.1f} kgf·cm (Torque Margin: {self.motor_rated_torque_kgfcm/tau_wheel_15_kgfcm:.2f}x)")

        # 1.2 Extreme 40° Slope Survival Torque (Appendix 5.1 Proof)
        theta_40_rad = math.radians(self.theta_max_rule_deg)
        f_incline_40 = self.m_total * self.g * (math.sin(theta_40_rad) + self.mu_rolling * math.cos(theta_40_rad))
        f_total_40 = f_incline_40 * 1.20
        f_per_wheel_40 = (f_total_40 / self.num_wheels) * self.load_uneven_factor
        tau_wheel_40_Nm = f_per_wheel_40 * self.r_wheel
        tau_wheel_40_kgfcm = tau_wheel_40_Nm / 0.0980665

        c2 = (tau_wheel_40_kgfcm <= self.motor_rated_torque_kgfcm)
        self.check(cat, "1.2 Extreme 40° Proof Slope Torque Sizing", c2,
                   f"Req Torque: {tau_wheel_40_kgfcm:.2f} kgf·cm ({tau_wheel_40_Nm:.2f} N·m) per wheel <= "
                   f"Rated capacity: {self.motor_rated_torque_kgfcm:.1f} kgf·cm (Safety factor: {self.motor_rated_torque_kgfcm/tau_wheel_40_kgfcm:.2f}x)")

        # 1.3 Skid-Steer Scrub Resistance Torque Overhead
        # Lateral scrub resistance moment during turning: M_scrub = mu_skid * m * g * (L_wheelbase / 4)
        l_wheelbase = 0.52 # meters between front and rear axle
        m_scrub = self.mu_skid * self.m_total * self.g * (l_wheelbase / 4.0)
        tau_scrub_per_motor = (m_scrub / 6.0)
        total_turning_torque = tau_wheel_15_Nm + tau_scrub_per_motor
        c3 = (total_turning_torque < self.motor_rated_torque_Nm * 0.85)
        self.check(cat, "1.3 Skid-Steer Scrub Turning Overhead", c3,
                   f"Turning scrub torque={total_turning_torque:.2f} N·m per motor is comfortably below rated limit ({self.motor_rated_torque_Nm:.2f} N·m, Safety Factor: {self.motor_rated_torque_Nm/total_turning_torque:.2f}x)")

        # 1.4 Linear Top Speed & Gearbox Matching
        # v = w * r = (60 rpm * 2*pi/60) * 0.10 m = 0.628 m/s
        v_top = self.motor_w_rated * self.r_wheel
        c4 = (0.50 <= v_top <= 0.85)
        self.check(cat, "1.4 Rover Linear Drive Speed Capability", c4,
                   f"Nominal 60 RPM produces linear cruise speed v = {v_top:.3f} m/s (2.26 km/h) with 200mm wheels")

        # 1.5 Optical Encoder Tick Frequency & Bandwidth Check
        # dtick = 2*pi*r / CPR
        tick_dist_mm = (2.0 * math.pi * self.r_wheel / self.cpr_encoder) * 1000.0 # mm/tick
        max_tick_freq = (self.motor_rpm_rated / 60.0) * self.cpr_encoder # ticks/sec
        # Reference only: no wheel encoders are fitted (removed 2026-12-03); the old ESP32 counted them in hardware
        c5 = (tick_dist_mm < 0.02) and (max_tick_freq < 50000.0)
        self.check(cat, "1.5 Encoder Distance Precision & Pulse Frequency", c5,
                   f"Resolution: {tick_dist_mm:.4f} mm/tick | Max frequency: {max_tick_freq:.1f} ticks/s (reference only: no encoders fitted)")

        # 1.6 Gripper Clamping Force & Form Closure Form Factor
        # F_finger = (tau_servo / r_finger) * eff
        f_per_finger = (self.servo_stall_torque_Nm / self.finger_lever_radius) * self.gripper_linkage_eff
        f_grip_total = f_per_finger * self.num_gripper_fingers
        # Friction holding force for 1.0 kg payload: F_hold = mu_pad * F_grip >= m_payload * g * 1.5
        mu_pad = 0.40 # Rubber grip pad on payload
        f_friction_hold = mu_pad * f_grip_total
        req_hold_force = self.mass_payload * self.g * 1.5 # 14.7 N
        c6 = (f_grip_total >= 35.0) and (f_friction_hold > req_hold_force)
        self.check(cat, "1.6 3-Finger Gripper Clamping Force & Form Closure", c6,
                   f"Total clamping force: {f_grip_total:.1f} N ({f_per_finger:.1f} N/finger) | "
                   f"Friction holding capacity: {f_friction_hold:.1f} N > {req_hold_force:.1f} N required for 1.0 kg payload")

    # =========================================================================
    # 2. ELECTRICAL POWER BUDGET & CURRENT SIZING
    # =========================================================================
    def audit_electrical_power_system(self):
        cat = "2. Electrical Power Rails"
        print("\n" + "=" * 75)
        print("⚡ AUDITING ELECTRICAL POWER RAILS, CURRENT DRAW, & DRIVER MARGINS")
        print("=" * 75)

        # 2.1 Motor Traction Rail Electrical Draw (12.8V Main Battery Rail)
        # Running torque on 15° ramp: tau = 1.6 N*m at 60 RPM
        tau_run = 1.60
        p_mech_per_motor = tau_run * self.motor_w_rated
        p_elec_per_motor = p_mech_per_motor / self.motor_eff
        i_per_motor_run = p_elec_per_motor / self.bat_v_nom # ~1.10 A
        i_motors_total_run = i_per_motor_run * self.num_wheels # ~6.6 A

        # Peak stall / acceleration surge per motor (~4.5A)
        i_motor_stall_per_motor = 4.50
        i_motors_total_peak = i_motor_stall_per_motor * self.num_wheels # 27.0 A

        c1 = (i_motors_total_run < 15.0) and (i_motors_total_peak < 35.0)
        self.check(cat, "2.1 6WD Traction Motor Current (12.8V Rail)", c1,
                   f"Continuous 15° ramp: {i_motors_total_run:.2f} A ({p_elec_per_motor*6:.1f} W) | Peak surge: {i_motors_total_peak:.1f} A")

        # 2.2 BTS7960 Driver Current Capacity Margin
        # Each BTS7960 drives 2 motors: peak 9.0 A, rated 43.0 A
        driver_current_peak = 2.0 * i_motor_stall_per_motor # 9.0 A
        driver_margin = self.driver_peak_current / driver_current_peak
        c2 = (driver_margin >= 4.0)
        self.check(cat, "2.2 BTS7960 43A Driver Thermal & Current Safety Margin", c2,
                   f"Peak driver draw: {driver_current_peak:.1f} A per dual module vs 43.0 A rating (Driver Margin: {driver_margin:.1f}x)")

        # 2.3 Raspberry Pi 5 Compute Rail (5.1V @ 5.0A Buck)
        # Quad Cortex-A76 under full ROS 2 + OpenCV load draws 15-22 W peak
        p_rpi5_peak = 25.0 # Watts max
        i_rpi5_5v = p_rpi5_peak / 5.1 # 4.9 A
        i_rpi5_from_12v = p_rpi5_peak / (self.bat_v_nom * self.buck_eff) # ~2.17 A
        p_rpi5_avg = 14.0 # Watts avg
        i_rpi5_avg_12v = p_rpi5_avg / (self.bat_v_nom * self.buck_eff) # ~1.21 A

        c3 = (i_rpi5_5v <= 5.0)
        self.check(cat, "2.3 Raspberry Pi 5 16GB Power Rail (5.1V Buck)", c3,
                   f"Peak compute power: {p_rpi5_peak:.1f} W (4.9 A @ 5.1V) | 12.8V bus draw: {i_rpi5_avg_12v:.2f} A avg, {i_rpi5_from_12v:.2f} A peak")

        # 2.4 MCU & Sensor Rail (5.0V Buck)
        # Arduino Mega 2560 (0.40 A budget, ASSUMED upper bound, not measured), RPLiDAR C1 (0.45A), BNO085 (0.05A)
        p_sensors_5v = (0.40 + 0.45 + 0.05) * 5.0 # 4.5 W
        i_sensors_from_12v = p_sensors_5v / (self.bat_v_nom * self.buck_eff) # ~0.39 A
        c4 = (p_sensors_5v <= 15.0)
        self.check(cat, "2.4 MCU & Sensor Power Rail (5.0V Buck)", c4,
                   f"Mega + RPLiDAR C1 + BNO085 draw {p_sensors_5v:.1f} W (0.90 A @ 5V) | 12.8V bus draw: {i_sensors_from_12v:.2f} A")

        # 2.5 Manipulator Servos Rail (6.0V Buck)
        # 5x MG996R: idle 0.1A, moving 1.8A, peak stall 3.5A
        p_servos_avg = 1.80 * 6.0 # 10.8 W
        i_servos_from_12v = p_servos_avg / (self.bat_v_nom * self.buck_eff) # ~0.94 A
        c5 = (p_servos_avg <= 30.0)
        self.check(cat, "2.5 Manipulator Servos Rail (6.0V Buck)", c5,
                   f"5x MG996R servos draw {p_servos_avg:.1f} W (1.8 A @ 6.0V) | 12.8V bus draw: {i_servos_from_12v:.2f} A")

        # 2.6 Total System Power & Current Rollup
        i_total_avg_12v = i_motors_total_run + i_rpi5_avg_12v + i_sensors_from_12v + i_servos_from_12v
        i_total_peak_12v = i_motors_total_peak + i_rpi5_from_12v + 0.60 + 2.0
        p_total_avg = i_total_avg_12v * self.bat_v_nom
        p_total_peak = i_total_peak_12v * self.bat_v_nom

        c6 = (i_total_avg_12v <= 15.0) and (i_total_peak_12v <= self.bat_bms_cont_discharge)
        self.check(cat, "2.6 Total Rover System Current Budget (12.8V Bus)", c6,
                   f"Continuous load: {i_total_avg_12v:.2f} A ({p_total_avg:.1f} W) | Absolute Peak surge: {i_total_peak_12v:.1f} A ({p_total_peak:.1f} W)")

    # =========================================================================
    # 3. BATTERY CAPACITY, RUNTIME & THERMAL LOSS AUDIT
    # =========================================================================
    def audit_battery_and_wiring(self):
        cat = "3. Battery & Wiring Sizing"
        print("\n" + "=" * 75)
        print("🔋 AUDITING BATTERY RUNTIME, C-RATING, & COPPER WIRE THERMAL DISSIPATION")
        print("=" * 75)

        # 3.1 Usable Battery Energy & Runtime Calculation (20Ah Pack)
        # Continuous load = ~9.15 A at 12.8V
        i_sys_avg = 9.15 # Amperes
        usable_capacity_Ah = self.bat_capacity_Ah * self.bat_usable_dod # 17.0 Ah
        runtime_hours = usable_capacity_Ah / i_sys_avg
        runtime_minutes = runtime_hours * 60.0

        # Robofest competition run requires 30 minutes
        req_runtime_min = 35.0
        c1 = (runtime_minutes >= req_runtime_min * 2.0)
        self.check(cat, "3.1 Battery Runtime & Competition Endurance Margin", c1,
                   f"Estimated continuous runtime: {runtime_minutes:.1f} minutes ({runtime_hours:.2f} hrs) | "
                   f"Competition requirement: {req_runtime_min} mins (Endurance Reserve: {runtime_minutes/req_runtime_min:.2f}x)")

        # 3.2 Battery Discharge C-Rating Safety Margin
        # Continuous C-rate: I / C = 9.15 / 20 = 0.46C
        # Peak C-rate: 31.8 / 20 = 1.59C
        # LiFePO4 cells rated for 3C continuous, 5C burst
        c_rate_cont = i_sys_avg / self.bat_capacity_Ah
        c_rate_peak = 31.8 / self.bat_capacity_Ah
        c2 = (c_rate_cont <= 1.0) and (c_rate_peak <= 2.5)
        self.check(cat, "3.2 Battery Discharge C-Rating Stress Factor", c2,
                   f"Continuous discharge: {c_rate_cont:.2f}C | Peak burst: {c_rate_peak:.2f}C (cells operate at cool, unstressed <2C rate)")

        # 3.3 Main Battery Lead Wire Sizing (12 AWG Silicone Wire)
        # 12 AWG copper resistance: ~5.21 mOhm/meter. Length: 0.6m round trip
        # Peak current: 32A
        r_wire_12awg = 0.00521 * 0.60 # 0.0031 Ohm
        v_drop_peak = 32.0 * r_wire_12awg # ~0.10 Volts
        p_loss_wire = (32.0 ** 2) * r_wire_12awg # ~3.2 Watts during peak
        c3 = (v_drop_peak < 0.25)
        self.check(cat, "3.3 Main Traction Harness 12 AWG Voltage Drop", c3,
                   f"Peak loop resistance: {r_wire_12awg*1000:.2f} mΩ | Peak voltage drop: {v_drop_peak:.3f} V (0.7% drop, negligible loss)")

        # 3.4 Logic Rail Wire Sizing (20 AWG Silicone Wire)
        # 20 AWG copper resistance: ~33.3 mOhm/meter. Length: 0.4m round trip. Current: 5A
        r_wire_20awg = 0.0333 * 0.40 # 0.0133 Ohm
        v_drop_logic = 5.0 * r_wire_20awg # ~0.067 Volts
        c4 = (v_drop_logic < 0.15)
        self.check(cat, "3.4 5V Compute & Sensor Harness 20 AWG Integrity", c4,
                   f"Peak drop: {v_drop_logic:.3f} V (<0.10V drop preserves 5.1V RPi 5 undervoltage threshold)")

        # 3.5 Emergency Stop & Main Fuse Sizing
        # Continuous load = ~10A, Peak = ~32A
        # Main fuse: 40A / 50A Maxi blade fuse
        fuse_rating = 40.0 # Amperes
        c5 = (10.0 < fuse_rating < 60.0) and (fuse_rating < self.bat_bms_cont_discharge)
        self.check(cat, "3.5 Main DC Circuit Protection Fuse Sizing", c5,
                   f"Fitted 40A fast-acting blade fuse protects BMS ({self.bat_bms_cont_discharge}A) and wiring while passing 32A peaks")

    # =========================================================================
    # FINAL SCORECARD
    # =========================================================================
    def print_final_summary(self):
        print("\n" + "=" * 75)
        print("🏆 PHYSICAL & ELECTRICAL ENGINEERING COMPREHENSIVE AUDIT SUMMARY")
        print("=" * 75)
        print(f"Total Design Checks: {self.total_count}")
        print(f"Passed Checks:       {self.passed_count}")
        print(f"Failed Checks:       {self.total_count - self.passed_count}")
        print(f"Overall Compliance:  {(self.passed_count / self.total_count) * 100:.1f}%")

        if self.passed_count == self.total_count:
            print("\n🌟 VERDICT: THE ROVER PLATFORM IS 100% SIZED, MECHANICALLY CAPABLE,")
            print("   AND ELECTRICALLY BALANCED FOR THE GUJCOST ROBOFEST 6.0 MISSION.")
        print("=" * 75 + "\n")

        return self.passed_count == self.total_count


def main():
    auditor = PhysicsAndElectricalAuditor()
    auditor.audit_mechanics_and_dynamics()
    auditor.audit_electrical_power_system()
    auditor.audit_battery_and_wiring()
    ok = auditor.print_final_summary()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
