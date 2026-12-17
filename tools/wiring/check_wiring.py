#!/usr/bin/env python3
"""Checker for tools/wiring/netlist.py (and the generated wiring figures).

Exit 0 = all checks pass, 1 = at least one FAIL. Run from anywhere.
"""
import os
import re
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import netlist as N  # noqa: E402

CONFIG_H = os.path.join(ROOT, "firmware/mega_controller/include/config.h")
DIAG = os.path.join(ROOT, "docs/bringup/diagrams")
SHEET1 = os.path.join(DIAG, "10_full_wiring_schematic.svg")
SHEET2 = os.path.join(DIAG, "14_mega_sensors_schematic.svg")
ESTOP = os.path.join(DIAG, "07_estop_loop.svg")

fails = 0


def report(ok, text):
    global fails
    if not ok:
        fails += 1
    print(("PASS " if ok else "FAIL ") + text)


def info(text):
    print("INFO " + text)


def all_pins():
    return {f"{pid}.{pin}" for pid, p in N.PARTS.items() for pin in p["pins"]}


def find_nodes():
    parent = {}

    def f(x):
        parent.setdefault(x, x)
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def u(a, b):
        parent[f(a)] = f(b)

    for pn in all_pins():
        f(pn)
    for n in N.NETS.values():
        for e in n["ends"][1:]:
            u(n["ends"][0], e)
    for a, b, _ in N.MATES:
        u(a, b)
    for a, b, _ in N.TIES:
        u(a, b)
    return f


def check_structure():
    pins = all_pins()
    seen = {}
    bad_dup, bad_name, bad_small = [], [], []
    for name, n in N.NETS.items():
        if len(n["ends"]) < 2:
            bad_small.append(name)
        for e in n["ends"]:
            if e not in pins:
                bad_name.append(f"{name}:{e}")
            if e in seen:
                bad_dup.append(f"{e} in {seen[e]} and {name}")
            seen[e] = name
    report(not bad_dup, "a1 no endpoint in two nets" + (f" {bad_dup}" if bad_dup else ""))
    report(not bad_name, "a2 every endpoint names an existing PART.PIN" + (f" {bad_name}" if bad_name else ""))
    report(not bad_small, "a3 every net has 2 or more endpoints" + (f" {bad_small}" if bad_small else ""))
    used = set(seen)
    for a, b, _ in list(N.MATES) + list(N.TIES):
        used.update([a, b])
    used.update(N.OPEN_PINS)
    missing = sorted(pins - used)
    report(not missing, "b every pin is in a net, a mate, a tie or OPEN_PINS" + (f" missing {missing}" if missing else ""))
    stray = [p for p in N.OPEN_PINS if p not in pins]
    report(not stray, "b2 OPEN_PINS name existing pins" + (f" {stray}" if stray else ""))
    both = [p for p in N.OPEN_PINS if p in seen]
    report(not both, "b3 no pin is both open and in a net" + (f" {both}" if both else ""))
    return seen


def check_merges():
    f = find_nodes()
    for name, a, b in N.FORBIDDEN_MERGES:
        report(f(a) != f(b), f"c forbidden merge: {name} ({a} / {b})")
    bad = [d for d in ("DRV_L", "DRV_R") if f(f"{d}.VCC") == f("SW_MASTER.2")]
    report(not bad, "c DRV_x.VCC not in the node of BUS+ (the driver fuse is between)" + (f" {bad}" if bad else ""))
    bad = []
    for m, side, _, _ in N.MODULES:
        drv = N.SIDES[side][4]
        if (f(f"{drv}.MA") != f(f"F_{m}.1") or f(f"F_{m}.2") != f(f"MOT_{m}.+")
                or f(f"{drv}.MB") != f(f"MOT_{m}.-") or f(f"{drv}.MA") == f(f"MOT_{m}.+")):
            bad.append(m)
    report(not bad, "c each motor: driver MA -> its 10 A fuse -> MOT.+ and driver MB -> MOT.- (own side driver)" + (f" {bad}" if bad else ""))
    bad = [d for d in ("DRV_L", "DRV_R") if f(f"{d}.MA") == f(f"{d}.MB")]
    report(not bad, "c driver MA and MB not shorted" + (f" {bad}" if bad else ""))
    node = f("Q1.C")
    members = sorted(p for p in all_pins() if f(p) == node)
    report(members == ["MEGA.D30", "Q1.C"], f"c ESTOP-SENSE node = Q1.C + MEGA.D30 only {members if members != ['MEGA.D30', 'Q1.C'] else ''}")
    node = f("SW_ESTOP.NC")
    members = [p for p in all_pins() if f(p) == node]
    drv_pins = sorted(p for p in members if p.startswith("DRV_"))
    report(drv_pins == ["DRV_L.SLP", "DRV_R.SLP"] and "SW_ESTOP.NC" in members,
           f"c EN-ESTOP node has exactly the 2 SLP pins and SW_ESTOP.NC {drv_pins}")
    # the E-stop switch must be the only path from the driver 5 V pin to the SLP pins
    report(f("DRV_L.5V") != f("SW_ESTOP.NC"), "c 5V-DRV and EN-ESTOP are different nodes (only the switch joins them)")
    node = f("SW_ESTOP.COM")
    members = sorted(p for p in all_pins() if f(p) == node)
    report(members == ["DRV_L.5V", "SW_ESTOP.COM"], f"c switch COM is joined to DRV_L.5V only {members}")
    # PWM never on the same node as DIR, each Mega drive pin goes to exactly one driver pin
    ok = True
    for side, (pp, dp, pn, dn, drv, _, _, _) in N.SIDES.items():
        ok &= f(f"MEGA.{pp}") == f(f"{drv}.PWM") and f(f"MEGA.{dp}") == f(f"{drv}.DIR")
        ok &= f(f"MEGA.{pp}") != f(f"MEGA.{dp}")
        ok &= len([p for p in all_pins() if f(p) == f(f"MEGA.{pp}")]) == 2
        ok &= len([p for p in all_pins() if f(p) == f(f"MEGA.{dp}")]) == 2
    report(ok, "c PWM and DIR of each side: Mega pin to its own driver pin only, PWM never on the DIR node")


def check_counts():
    drv = [p for p in N.PARTS if p.startswith("DRV_")]
    report(len(drv) == 2, f"d 2 drivers DRV_L, DRV_R ({len(drv)})")
    xm = [p for p in N.PARTS if p.startswith("XM_")]
    report(len(xm) == 6, f"d 6 XT60 motor pair parts ({len(xm)})")
    fs = [f"F_{m}" for m in N.MOD_IDS]
    report(all(x in N.PARTS for x in fs) and len(fs) == 6, "d 6 motor fuses F_L1..F_R3")
    nf = [p for p in N.PARTS if p.startswith("F_DRV_")]
    report(len(nf) == 2, f"d 2 driver fuses ({len(nf)})")
    gone = [p for p in N.PARTS if p.startswith(("MOD_", "XP_", "BUCK_LOG", "F_LOG"))]
    report(not gone, "d no BTS7960 modules, no logic buck, no per-module power XT60" + (f" {gone}" if gone else ""))


def parse_config():
    defs = {}
    with open(CONFIG_H) as fh:
        for line in fh:
            m = re.match(r"\s*#define\s+(PIN_\w+)\s+(A?\d+)\b", line)
            if m:
                defs[m.group(1)] = m.group(2)
    return defs


def pin_name(v):
    return v if v.startswith("A") else f"D{v}"


def check_firmware(seen):
    defs = parse_config()
    expect = {
        "PIN_LEFT_PWM": "L_PWM", "PIN_LEFT_DIR": "L_DIR",
        "PIN_RIGHT_PWM": "R_PWM", "PIN_RIGHT_DIR": "R_DIR",
        "PIN_ESTOP": "ESTOP-SENSE", "PIN_BATTERY_ADC": "VBAT-SENSE",
        "PIN_SERVO_WAIST": "SERVO-WAIST", "PIN_SERVO_SHOULDER": "SERVO-SHOULDER",
        "PIN_SERVO_ELBOW": "SERVO-ELBOW", "PIN_SERVO_GRIPPER": "SERVO-GRIPPER",
        "PIN_SERVO_WRIST": None, "PIN_GRIP_CURRENT_ADC": None,
    }
    for uid in ("FL", "FR", "RL", "RR", "REAR"):
        expect[f"PIN_US_{uid}_TRIG"] = f"US_{uid}-TRIG"
        expect[f"PIN_US_{uid}_ECHO"] = f"US_{uid}-ECHO"
    bad = []
    for name, net in expect.items():
        if name not in defs:
            bad.append(f"{name} missing in config.h")
            continue
        pn = "MEGA." + pin_name(defs[name])
        if pn not in all_pins():
            bad.append(f"{pn} not a MEGA pin")
        elif net is None:
            if pn not in N.OPEN_PINS:
                bad.append(f"{name} {pn} should be open")
        elif seen.get(pn) != net:
            bad.append(f"{name} {pn} is in net {seen.get(pn)} not {net}")
    report(not bad, f"e config.h pins ({len(expect)}) match the netlist nets" + (f" {bad}" if bad else ""))
    cfg_pins = {"MEGA." + pin_name(v) for v in defs.values()}
    skip = {"MEGA.5V", "MEGA.3V3", "MEGA.GND", "MEGA.USB", "MEGA.D19", "MEGA.D20", "MEGA.D21"}
    extra = [p for p in seen if p.startswith("MEGA.") and p not in skip and p not in cfg_pins]
    report(not extra, "e every used MEGA pin is a config.h pin (reverse check)" + (f" {extra}" if extra else ""))
    ok = (seen.get("MEGA.D20") == "SDA-HV" and seen.get("MEGA.D21") == "SCL-HV"
          and seen.get("MEGA.D19") == "MTF-RX1" and "MEGA.D18" in N.OPEN_PINS)
    report(ok, "e SDA = 20, SCL = 21, RX1 = 19 used, TX1 = 18 open")
    # config.h comment check of those constants
    with open(CONFIG_H) as fh:
        txt = fh.read()
    report("SDA 20, SCL 21" in txt and "RX1 = pin 19" in txt, "e config.h comments confirm SDA 20 / SCL 21 / RX1 pin 19")


def check_budget():
    s5 = sum(x[1] for x in N.BUDGET_5V)
    s3 = sum(x[1] for x in N.BUDGET_3V3)
    report(s5 <= N.USB_LIMIT_MA, f"f 5 V budget {s5} mA <= {N.USB_LIMIT_MA} mA")
    report(s3 <= N.LIMIT_3V3_MA, f"f 3V3 budget {s3} mA <= {N.LIMIT_3V3_MA} mA")


def svg_text(path):
    with open(path, encoding="utf-8") as fh:
        return fh.read()


def check_figures():
    texts = {}
    for path in (SHEET1, SHEET2, ESTOP):
        base = os.path.basename(path)
        try:
            txt = svg_text(path)
            ET.fromstring(txt.encode("utf-8"))
            texts[path] = txt
            report(True, f"g {base} is well-formed XML")
        except Exception as e:  # noqa: BLE001
            report(False, f"g {base} is well-formed XML ({e})")
    if SHEET2 in texts:
        t = texts[SHEET2]
        labels = re.findall(r">([^<]*)<", t)
        miss = []
        for pn in sorted({e.split(".")[1] for n in N.NETS.values() for e in n["ends"] if e.startswith("MEGA.")}):
            if re.match(r"[DA]\d+$", pn):
                if not any(re.search(r"\b%s\b" % pn, s) for s in labels):
                    miss.append(pn)
        report(not miss, "g sheet 2 has a label for every netted Mega D/A pin" + (f" missing {miss}" if miss else ""))
        report("OFF in the PoC" in t, "g sheet 2 says OFF in the PoC for the non-PoC nets")
        report("stroke-dasharray" in t, "g sheet 2 draws dashed items")
    if SHEET1 in texts:
        t = texts[SHEET1]
        labels = re.findall(r">([^<]*)<", t)
        miss = [m for m in N.MOD_IDS if not any(re.search(r"\b%s\b" % m, s) for s in labels)]
        report(not miss, "g sheet 1 shows every motor id L1..R3" + (f" missing {miss}" if miss else ""))
        report(sum(1 for s in labels if "10 A" in s) >= 6, "g sheet 1 shows the 10 A fuse text for every motor")
        report(all(any(d in s for s in labels) for d in ("DRV_L", "DRV_R")), "g sheet 1 shows both drivers")
        report("OFF in the PoC" in t, "g sheet 1 says OFF in the PoC for the arm block")
    if ESTOP in texts:
        report("Pin 30" in texts[ESTOP] or "pin 30" in texts[ESTOP], "g figure 07 mentions pin 30")
    old = [os.path.basename(p) for p, t in texts.items() if "BTS7960" in t or "RPWM" in t or "5V-LOG" in t]
    report(not old, "g generated figures have no BTS7960 / RPWM / 5V-LOG text" + (f" {old}" if old else ""))


def check_info():
    for a, b, note in N.TIES:
        info(f"ASSUMED/internal tie {a} = {b}: {note}")
    n = sum(1 for p in N.PARTS.values() if p["assumed"])
    info(f"{n} of {len(N.PARTS)} parts have assumed=True")
    info(f"5 V budget sum {sum(x[1] for x in N.BUDGET_5V)} mA (limit {N.USB_LIMIT_MA}); "
         f"3V3 budget sum {sum(x[1] for x in N.BUDGET_3V3)} mA (limit {N.LIMIT_3V3_MA})")


def main():
    seen = check_structure()
    check_merges()
    check_counts()
    check_firmware(seen)
    check_budget()
    check_figures()
    check_info()
    print(f"check_wiring.py: {'PASS' if fails == 0 else 'FAIL'} ({fails} failed checks)")
    return 0 if fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
