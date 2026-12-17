#!/usr/bin/env python3
"""Wiring netlist of the IGVC rover (single source of truth for the wiring figures and the net table).

Design date 2026-12-09, drive changed 2026-12-17 (2x Rhino MD20Amp, one per side, replaces 6 BTS7960). NOTHING here was wired or measured. Every pin number must match
firmware/mega_controller/include/config.h (tools/wiring/check_wiring.py checks that).

Conventions
-----------
* An endpoint is the string "PART.PIN". A pin may appear in ONE net only.
* NETS: a net is one electrical node (all its endpoints are joined by wire).
* MATES: the two halves of a plug (XT60, XT90-S). The two pins are joined when the plug is closed.
* TIES: a connection that lives INSIDE a part and is ASSUMED (not measured). The checker lists them.
* ASSUMED = not confirmed by a repo file. UNKNOWN = no number anywhere. ND = not documented.
* Left = +y of base_link, front = +x. Poles: "+" and "-" (ASCII minus).
"""

PARTS = {}
NETS = {}
MATES = []   # (pin_a, pin_b, note)
TIES = []    # (pin_a, pin_b, note)  ASSUMED internal connections


def part(pid, label, pins, kind, poc=True, assumed=False, note=""):
    assert pid not in PARTS, pid
    PARTS[pid] = dict(label=label, pins=list(pins), kind=kind, poc=poc, assumed=assumed, note=note)


def net(name, kind, colour, gauge, ends, note="", poc=True):
    assert name not in NETS, name
    NETS[name] = dict(kind=kind, colour=colour, gauge=gauge, ends=list(ends), note=note, poc=poc)


# ---------------------------------------------------------------------------------------------
# Drive: 2 single-channel Rhino MD20Amp drivers (Robokits), ONE per side (owner decision 2026-12-17).
# The 3 motors of a side are wired in parallel on that driver's MA/MB outputs, each lead with its own 10 A fuse.
# (id, side, place, URDF wheel)
MODULES = [
    ("L1", "left", "front", "wheel_fl"), ("L2", "left", "middle", "wheel_ml"), ("L3", "left", "rear", "wheel_rl"),
    ("R1", "right", "front", "wheel_fr"), ("R2", "right", "middle", "wheel_mr"), ("R3", "right", "rear", "wheel_rr"),
]
MOD_IDS = [m[0] for m in MODULES]   # motor ids (motor, its fuse and its XT60 pair share the id)
# side -> (PWM pin, DIR pin, PWM net, DIR net, driver id, driver fuse id, MA net, MB net)
SIDES = {"left": ("D5", "D2", "L_PWM", "L_DIR", "DRV_L", "F_DRV_L", "L-MA", "L-MB"),
         "right": ("D6", "D7", "R_PWM", "R_DIR", "DRV_R", "F_DRV_R", "R-MA", "R-MB")}

# Mega pins used by the firmware (config.h). Sensors: ultrasonic TRIG / ECHO pairs.
ULTRASONICS = [  # (id, name, TRIG pin, ECHO pin)
    ("US_FL", "front-left", "D32", "D33"), ("US_FR", "front-right", "D34", "D35"),
    ("US_RL", "rear-left", "D36", "D37"), ("US_RR", "rear-right", "D38", "D39"),
    ("US_REAR", "rear centre", "D40", "D41"),
]

# ---------------------------------------------------------------------------------------------
# PARTS: power
part("BATT", "Battery 4S2P LiFePO4 12.8 V (14.6 V full), 12 Ah, 3C = 36 A, BMS 40 A", ["+", "-"], "power")
part("XT90S", "XT90-S anti-spark plug", ["A+", "B+", "A-", "B-"], "connector",
     note="battery side A, load side B")
part("F_MAIN", "Main fuse 30 A blade (size OPEN)", ["1", "2"], "fuse", assumed=True)
part("SW_MASTER", "Master switch 40 A+", ["1", "2"], "switch")
part("C_RAIL", "2200 uF 25 V at the bus (BOM)", ["+", "-"], "passive")
part("TVS_RAIL", "TVS SMBJ15A at the bus (BOM)", ["K", "A"], "passive")
for side, (_, _, pwm, dirn, drv, fdrv, _, _) in SIDES.items():
    part(fdrv, f"Driver fuse {side} (RECOMMENDED 30 A, owner decides; size ASSUMED)", ["1", "2"], "fuse", assumed=True,
         note="1 = bus side, 2 = driver VCC")
    part(drv, f"Rhino MD20Amp driver {side} (Robokits, 6-30 V, 20 A cont., 60 A peak, NO reverse-polarity protection)",
         ["VCC", "GND", "MA", "MB", "CTL_GND", "5V", "PWM", "SLP", "DIR"], "driver", assumed=True,
         note="board pinout UNVERIFIED (exact MD20Amp page not found; header GND, 5V, PWM, SLP, DIR from the RMCS-2313 manual). "
              "5V is an OUTPUT of the driver. SLP semantics UNVERIFIED")
for m, side, place, wheel in MODULES:
    part(f"F_{m}", f"10 A inline fuse {m} (owner has 6; slow-blow recommended)", ["1", "2"], "fuse",
         note="1 = driver MA side, 2 = motor lead")
    part(f"XM_{m}", f"XT60 pair {m} motor lead (driver side female, motor side male)",
         ["S+", "S-", "L+", "L-"], "connector", assumed=True,
         note="S = female on the driver side, L = male on the motor side. MA on the + pole")
    part(f"MOT_{m}", f"Rhino IG32 12 V motor {m} ({side} {place}, {wheel}; 7.5 A max load, no encoder)", ["+", "-"], "motor")
    part(f"C_MOT_{m}", f"0.1 uF across motor {m}", ["1", "2"], "passive")
part("F_SERVO", "Fuse 10 A at the servo buck input (BOM)", ["1", "2"], "fuse", poc=False)
part("BUCK_SERVO", "Servo buck 6.0 to 7.4 V + 2200 uF (arm OFF in the PoC)", ["IN+", "IN-", "OUT+", "OUT-"],
     "buck", poc=False)
part("ARM", "Arm: 4 servos RKI-1248 (arm OFF in the PoC; wrist pin 25 unused)",
     ["V+", "GND", "SIG_WAIST", "SIG_SHOULDER", "SIG_ELBOW", "SIG_GRIPPER"], "load", poc=False)
part("R_DIV1", "Divider top 100 k (owner 2026-12-16: 100 k / 33 k + 100 nF, ratio 4.0303)", ["1", "2"], "passive")
part("R_DIV2", "Divider bottom 33 k (owner 2026-12-16)", ["1", "2"], "passive")
part("C_DIV", "100 nF at the A1 pin", ["1", "2"], "passive")

# PARTS: E-stop (hardware drive disable)
part("SW_ESTOP", "E-stop mushroom 16 mm latching, one pole used: COM + NC", ["COM", "NC", "NO"], "switch",
     note="NO unused. A cut wire or a dead buck = drive disabled")
part("R_PD", "10 k pull-down on EN-ESTOP", ["1", "2"], "passive", assumed=True)
part("R_B", "10 k base resistor of Q1", ["1", "2"], "passive", assumed=True)
part("Q1", "NPN small signal (2N2222 or BC547 class, ASSUMED part): inverter for pin 30", ["B", "C", "E"],
     "passive", assumed=True)

# PARTS: controller and sensors
MEGA_PINS = (["D2", "D5", "D6", "D7", "D18", "D19", "D20", "D21", "D22", "D23", "D24", "D25", "D26", "D30"]
             + [f"D{n}" for n in range(32, 42)] + ["A0", "A1", "5V", "3V3", "GND", "USB"])
part("MEGA", "Arduino Mega 2560 (5 V logic, powered from the Pi USB)", MEGA_PINS, "controller")
part("PI", "Raspberry Pi 5 (own 4-cell battery shield)", ["USB1", "USB2", "GND"], "controller")
part("LIDAR", "RPLiDAR C1/M1/R2", ["USB"], "sensor")
part("SHIFT_I2C", "2-ch level shifter 3.3/5 V for the BNO085 I2C (INVENTORY: 2 pieces)",
     ["HV", "LV", "GND", "HV1", "HV2", "LV1", "LV2"], "shifter", assumed=True)
part("SHIFT_UART", "2-ch level shifter 3.3/5 V for the MTF-02P TX", ["HV", "LV", "GND", "HV1", "HV2", "LV1", "LV2"],
     "shifter", assumed=True, note="channel 2 unused (Mega TX1 is not connected)")
part("BNO", "BNO085 breakout, I2C 0x4A (0x4B alternate)", ["VIN", "GND", "SDA", "SCL"], "sensor",
     note="breakout type UNKNOWN: power from the 3V3 pin is safe for 3.3 V and for 3-5 V boards")
part("MTF", "MicoAir MTF-02P flow + ToF, MicoLink UART 115200, 3.3 V logic", ["5V", "GND", "TX", "RX"], "sensor",
     note="pin order: read the sensor label. RX open")
for uid, name, trig, echo in ULTRASONICS:
    part(uid, f"Ultrasonic {name} (ASSUMED 5 V HC-SR04 class; model not in the repo, not bought)",
         ["VCC", "TRIG", "ECHO", "GND"], "sensor", assumed=True)
part("C_SENS", "100 uF at the sensor 5 V block (ASSUMED)", ["+", "-"], "passive", assumed=True)

# ---------------------------------------------------------------------------------------------
# NETS: power path
net("BATT+", "power", "red", "12 AWG", ["BATT.+", "XT90S.A+"])
net("BATT-", "power", "black", "12 AWG", ["BATT.-", "XT90S.A-"])
net("MAIN-F", "power", "red", "12 AWG", ["XT90S.B+", "F_MAIN.1"])
net("MAIN-S", "power", "red", "12 AWG", ["F_MAIN.2", "SW_MASTER.1"])
net("BUS+", "power", "red", "12 AWG to the bar, 12 AWG taps",
    ["SW_MASTER.2", "C_RAIL.+", "TVS_RAIL.K", "F_DRV_L.1", "F_DRV_R.1", "F_SERVO.1", "R_DIV1.1"],
    note="bus bar after the master switch. No relay in the default design")
net("STAR", "power", "black", "12 AWG to the stud and to each driver GND",
    ["XT90S.B-", "C_RAIL.-", "TVS_RAIL.A", "DRV_L.GND", "DRV_R.GND",
     "BUCK_SERVO.IN-", "BUCK_SERVO.OUT-", "ARM.GND"],
    note="star ground stud or bar next to the battery minus")
for side, (_, _, pwm, dirn, drv, fdrv, ma, mb) in SIDES.items():
    mods = [m for m, s_, _, _ in MODULES if s_ == side]
    net(f"P-{drv[-1]}+", "power", "red", "12 AWG", [f"{fdrv}.2", f"{drv}.VCC"], note="fused driver supply")
    net(ma, "power", "red", "12 AWG to a junction block, 14 AWG per motor",
        [f"{drv}.MA"] + [f"F_{m}.1" for m in mods], note="driver MA output, 3 motors in parallel")
    net(mb, "power", "black", "12 AWG to a junction block, 14 AWG per motor",
        [f"{drv}.MB"] + [f"XM_{m}.S-" for m in mods], note="driver MB output, 3 motors in parallel")
    for m in mods:
        net(f"M-{m}+F", "power", "red", "14 AWG", [f"F_{m}.2", f"XM_{m}.S+"], note="fused motor lead, twisted with the MB lead")
        net(f"M-{m}+", "power", "red", "14 AWG", [f"XM_{m}.L+", f"MOT_{m}.+", f"C_MOT_{m}.1"])
        net(f"M-{m}-", "power", "black", "14 AWG", [f"XM_{m}.L-", f"MOT_{m}.-", f"C_MOT_{m}.2"])
        MATES.append((f"XM_{m}.S+", f"XM_{m}.L+", "XT60"))
        MATES.append((f"XM_{m}.S-", f"XM_{m}.L-", "XT60"))
    TIES.append((f"{drv}.CTL_GND", f"{drv}.GND", "ASSUMED: control header GND is tied to the power GND on the board (meter it)"))
MATES.append(("XT90S.A+", "XT90S.B+", "XT90-S"))
MATES.append(("XT90S.A-", "XT90S.B-", "XT90-S"))

# NETS: E-stop (drive disable through the SLP pins)
net("5V-DRV", "power", "orange", "ND", ["DRV_L.5V", "SW_ESTOP.COM"],
    note="5 V OUTPUT of the LEFT driver. NEVER joined to the Mega 5V pin. Not switched by the E-stop. DRV_R.5V stays open")
net("EN-ESTOP", "signal", "yellow", "ND", ["SW_ESTOP.NC", "R_PD.1", "R_B.1", "DRV_L.SLP", "DRV_R.SLP"],
    note="5 V only while the E-stop switch is closed. Open = both SLP pins low = drivers asleep (motors free, UNVERIFIED)")
net("GND", "ground", "black", "ND",
    ["MEGA.GND", "R_PD.2", "Q1.E", "R_DIV2.2", "C_DIV.2", "C_SENS.-", "BNO.GND", "MTF.GND",
     "SHIFT_I2C.GND", "SHIFT_UART.GND", "DRV_L.CTL_GND", "DRV_R.CTL_GND"]
    + [f"{u[0]}.GND" for u in ULTRASONICS],
    note="logic ground. Reaches STAR through each driver CTL_GND to GND tie (ASSUMED). The Pi 0 V joins it only through the USB cable (U1)")
net("ESTOP-B", "signal", "yellow", "ND", ["R_B.2", "Q1.B"])
net("ESTOP-SENSE", "signal", "yellow", "ND", ["Q1.C", "MEGA.D30"],
    note="Mega pin 30 with INPUT_PULLUP. LOW = healthy, HIGH = E-stop (same levels as config.h)")

# NETS: motor PWM and DIR (one pair per side, straight from the Mega to one driver)
for side, (pp, dp, pn, dn, drv, _, _, _) in SIDES.items():
    net(pn, "signal", "green", "ND", [f"MEGA.{pp}", f"{drv}.PWM"], note="20 kHz, PWM high = drive, low = brake")
    net(dn, "signal", "blue", "ND", [f"MEGA.{dp}", f"{drv}.DIR"], note="DIR low = MA+ / MB- (forward by default)")

# NETS: sensor power
net("5V-SENS", "power", "red", "ND",
    ["MEGA.5V", "MTF.5V", "C_SENS.+", "SHIFT_I2C.HV", "SHIFT_UART.HV"] + [f"{u[0]}.VCC" for u in ULTRASONICS],
    note="Mega 5V pin (from the Pi USB). Not switched by the E-stop. Not the same net as 5V-DRV")
net("3V3", "power", "purple", "ND", ["MEGA.3V3", "BNO.VIN", "SHIFT_I2C.LV", "SHIFT_UART.LV"],
    note="Mega 3V3 pin: 50 mA limit (ASSUMED, Arduino figure). Level-shifter low-side reference")

# NETS: I2C and UART
net("SDA-HV", "signal", "white", "ND", ["MEGA.D20", "SHIFT_I2C.HV1"], note="5 V side")
net("SCL-HV", "signal", "grey", "ND", ["MEGA.D21", "SHIFT_I2C.HV2"], note="5 V side")
net("SDA-LV", "signal", "white", "ND", ["SHIFT_I2C.LV1", "BNO.SDA"], note="3.3 V side")
net("SCL-LV", "signal", "grey", "ND", ["SHIFT_I2C.LV2", "BNO.SCL"], note="3.3 V side")
net("MTF-TX", "signal", "white", "ND", ["MTF.TX", "SHIFT_UART.LV1"], note="3.3 V push-pull, 115200 8N1 (ASSUMED)")
net("MTF-RX1", "signal", "white", "ND", ["SHIFT_UART.HV1", "MEGA.D19"], note="Mega RX1 (Serial1)")

# NETS: ultrasonic sensors
for uid, name, trig, echo in ULTRASONICS:
    net(f"{uid}-TRIG", "signal", "ND", "ND", [f"MEGA.{trig}", f"{uid}.TRIG"])
    net(f"{uid}-ECHO", "signal", "ND", "ND", [f"MEGA.{echo}", f"{uid}.ECHO"], note="5 V echo straight into the Mega")

# NETS: battery sense
net("VBAT-SENSE", "signal", "ND", "ND", ["R_DIV1.2", "R_DIV2.1", "C_DIV.1", "MEGA.A1"],
    note="0 to 3.65 V at 14.6 V. Ratio 4.0 is a placeholder")

# NETS: arm (OFF in the PoC)
net("SERVO-IN", "power", "red", "16 AWG", ["F_SERVO.2", "BUCK_SERVO.IN+"], poc=False)
net("SERVO-V+", "power", "red", "14 AWG", ["BUCK_SERVO.OUT+", "ARM.V+"], poc=False)
for pin, sig in (("D22", "SIG_WAIST"), ("D23", "SIG_SHOULDER"), ("D24", "SIG_ELBOW"), ("D26", "SIG_GRIPPER")):
    net(f"SERVO-{sig[4:]}", "signal", "ND", "ND", [f"MEGA.{pin}", f"ARM.{sig}"], poc=False)

# NETS: USB (the only link to the Pi island)
net("USB-U1", "usb", "grey", "USB A-B + ferrite", ["MEGA.USB", "PI.USB1"],
    note="/dev/ttyMEGA. Powers the Mega. ONLY ground link between the Pi and the rover")
net("USB-U2", "usb", "grey", "USB", ["LIDAR.USB", "PI.USB2"], note="/dev/ttyRPLIDAR")
TIES.append(("MEGA.GND", "PI.GND", "USB cable U1 ground wire: the Pi 0 V joins the logic ground only here"))

# Pins left open on purpose (no net): checked against this list
OPEN_PINS = {
    "MEGA.D18": "TX1 not connected: the firmware does not need it",
    "MEGA.D25": "wrist servo: the real arm has no wrist",
    "MEGA.A0": "grip current sensor: not bought, arm off",
    "SHIFT_UART.HV2": "channel 2 unused", "SHIFT_UART.LV2": "channel 2 unused",
    "MTF.RX": "MicoLink command input unused",
    "SW_ESTOP.NO": "unused contact",
    "DRV_R.5V": "5 V output of the right driver: not used (only the left driver feeds the E-stop switch)",
}

# Estimates only. Basis in the last column. Nothing was measured.
BUDGET_5V = [
    ("Mega 2560 board", 100, "BOM_FINAL: about 100 mA"),
    ("MTF-02P", 40, "INVENTORY_FINAL: 40 mA"),
    ("1 ultrasonic ranging", 15, "ASSUMED HC-SR04 class: 15 mA while ranging"),
    ("4 ultrasonic idle", 8, "ASSUMED: 2 mA each"),
    ("BNO085 (through the 3V3 regulator)", 15, "ASSUMED: not in the repo"),
    ("2 level shifters", 2, "ASSUMED"),
]
USB_LIMIT_MA = 500   # USB 2.0 port; BOM_FINAL: the Pi 5 limits USB to 600 mA when fed from the 5 V pins
LIMIT_3V3_MA = 50    # Arduino Mega 3V3 pin figure (ASSUMED, not checked in the repo)
BUDGET_3V3 = [("BNO085", 15, "ASSUMED"), ("2 level shifter low sides", 1, "ASSUMED")]

# Rules the checker enforces on the merged netlist (after MATES and TIES).
# Each rule: (name, [pins that must be in ONE merged node], [pins that must be in DIFFERENT nodes])
FORBIDDEN_MERGES = [
    ("BUS+ must not meet STAR", "F_DRV_L.1", "DRV_L.GND"),
    ("5V-DRV must not meet 5V-SENS (two 5 V sources)", "DRV_L.5V", "MEGA.5V"),
    ("5V-DRV must not meet EN-ESTOP (the switch must be in the path)", "DRV_L.5V", "DRV_L.SLP"),
    ("EN-ESTOP must not meet GND", "DRV_L.SLP", "MEGA.GND"),
    ("3V3 must not meet 5V-SENS", "MEGA.3V3", "MEGA.5V"),
    ("Left PWM must not meet right PWM", "MEGA.D5", "MEGA.D6"),
    ("Left DIR must not meet right DIR", "MEGA.D2", "MEGA.D7"),
    ("Left PWM must not meet left DIR", "MEGA.D5", "MEGA.D2"),
    ("Right PWM must not meet right DIR", "MEGA.D6", "MEGA.D7"),
    ("MA must not meet MB (left)", "DRV_L.MA", "DRV_L.MB"),
    ("MA must not meet MB (right)", "DRV_R.MA", "DRV_R.MB"),
    ("Left motors must not meet right motors", "DRV_L.MA", "DRV_R.MA"),
    ("Pin 30 must not meet GND directly", "MEGA.D30", "MEGA.GND"),
]

if __name__ == "__main__":
    print(f"{len(PARTS)} parts, {len(NETS)} nets, {len(MATES)} mates, {len(TIES)} assumed ties")
