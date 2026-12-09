#!/usr/bin/env python3
"""Generate the wiring figures and the net table from tools/wiring/netlist.py.

Run from the repo root:  python3 tools/wiring/gen_wiring.py
Writes (deterministic):
  docs/bringup/diagrams/10_full_wiring_schematic.svg   sheet 1 power, drive, E-stop
  docs/bringup/diagrams/14_mega_sensors_schematic.svg  sheet 2 Mega, sensors, sense inputs
  docs/bringup/diagrams/07_estop_loop.svg              E-stop close-up
  docs/bringup/WIRING_NETLIST.md                       net table
Pure Python text SVG, no libraries.
"""
import os
import sys
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import netlist as N  # noqa: E402

DIAG = os.path.join(ROOT, "docs/bringup/diagrams")
FONT = "Helvetica, Arial, sans-serif"
STATUS = "Design 2026-12-09. NOT wired, NOT measured. ASSUMED items are dashed."
COL = {"red": "#b00000", "black": "#111", "green": "#1f8a3b", "blue": "#1f5fbf", "orange": "#e07000",
       "yellow": "#c9a400", "purple": "#7a3fa0", "white": "#666", "grey": "#777", "ND": "#111"}
CW = 7.0  # average character width at 11 px (Helvetica)


def tw(s, size=11):
    return len(s) * CW * size / 11.0


def ncol(name):
    return COL.get(N.NETS[name]["colour"], "#111")


def nwidth(name):
    n = N.NETS[name]
    if n["kind"] == "power":
        return 3
    if n["kind"] == "usb":
        return 2
    return 1.5


class Svg:
    def __init__(self, w, h, title):
        self.w, self.h, self.title = w, h, title
        self.el = []

    def add(self, s):
        self.el.append(s)

    def text(self, x, y, s, size=11, anchor="start", bold=False, fill="#000", rot=None):
        size = max(11, size)
        tr = f' transform="rotate({rot} {x:.1f} {y:.1f})"' if rot else ""
        self.add(f'<text x="{x:.1f}" y="{y:.1f}" font-family="{FONT}" font-size="{size}" text-anchor="{anchor}"'
                 f'{" font-weight=\"bold\"" if bold else ""} fill="{fill}"{tr}>{escape(s)}</text>')

    def lines(self, x, y, items, size=11, anchor="start", step=14, bold_first=False):
        for i, s in enumerate(items):
            self.text(x, y + i * step, s, size, anchor, bold=(bold_first and i == 0))

    def rect(self, x, y, w, h, fill="#fff", stroke="#000", sw=1.5, dash=False, rx=3):
        d = ' stroke-dasharray="6 4"' if dash else ""
        self.add(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
                 f'stroke="{stroke}" stroke-width="{sw}"{d}/>')

    def line(self, pts, color="#111", w=1.5, dash=False, arrow=False):
        d = ' stroke-dasharray="6 4"' if dash else ""
        m = ' marker-end="url(#ah)"' if arrow else ""
        p = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
        self.add(f'<polyline points="{p}" fill="none" stroke="{color}" stroke-width="{w}" '
                 f'stroke-linejoin="round" stroke-linecap="round"{d}{m}/>')

    def wire(self, pts, net=None, color=None, w=None, dash=False, arrow=False):
        if net:
            color = color or ncol(net)
            w = w or nwidth(net)
            dash = dash or (not N.NETS[net]["poc"])
        self.line(pts, color or "#111", w or 1.5, dash, arrow)

    def dot(self, x, y, r=3.5, fill="#000"):
        self.add(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{fill}"/>')

    def box(self, x, y, w, h, title=None, lines=(), dashed=False, fill="#f4f4f4", size=11, tdy=16):
        self.rect(x, y, w, h, fill=fill, dash=dashed)
        cy = y + tdy
        if title:
            self.text(x + w / 2, cy, title, size, "middle", bold=True)
            cy += 14
        for s in lines:
            self.text(x + w / 2, cy, s, size, "middle")
            cy += 14

    def pin(self, x, y, edge, name):
        """Pin dot on the box edge with its name inside the box."""
        self.dot(x, y, 2.6)
        if name is None:
            return
        if edge == "l":
            self.text(x + 5, y + 4, name, 11, "start")
        elif edge == "r":
            self.text(x - 5, y + 4, name, 11, "end")
        elif edge == "t":
            self.text(x, y + 15, name, 11, "middle")
        else:
            self.text(x, y - 6, name, 11, "middle")

    def flag(self, x, y, name, d="r", color="#000", fill="#fff", up=False):
        """Net-label pennant, tail at (x,y). d = r or l (horizontal); up=True draws it pointing up."""
        w = tw(name) + 12
        if d == "r":
            pts = [(0, 0), (8, -9), (8 + w, -9), (8 + w, 9), (8, 9)]
            tx, anc = 12, "start"
        else:
            pts = [(0, 0), (-8, -9), (-8 - w, -9), (-8 - w, 9), (-8, 9)]
            tx, anc = -12, "end"
        p = " ".join(f"{a:.1f},{b:.1f}" for a, b in pts)
        tr = f"translate({x:.1f},{y:.1f})" + (" rotate(-90)" if up else "")
        self.add(f'<g transform="{tr}"><polygon points="{p}" fill="{fill}" stroke="{color}" stroke-width="1.2"/>'
                 f'<text x="{tx}" y="4" font-family="{FONT}" font-size="11" text-anchor="{anc}" fill="#000">'
                 f'{escape(name)}</text></g>')

    def render(self):
        head = (f'<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" '
                f'height="{self.h}" viewBox="0 0 {self.w} {self.h}">\n<title>{escape(self.title)}</title>\n'
                '<defs><marker id="ah" markerWidth="10" markerHeight="8" refX="9" refY="4" orient="auto">'
                '<path d="M0,0 L10,4 L0,8 z" fill="#000"/></marker></defs>\n'
                f'<rect x="0" y="0" width="{self.w}" height="{self.h}" fill="#ffffff"/>\n')
        return head + "\n".join(self.el) + "\n</svg>\n"


def write(path, s):
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(s)
    print("wrote", os.path.relpath(path, ROOT))


def legend(s, x, y):
    s.rect(x, y, 300, 175, fill="#fff", stroke="#000", sw=1)
    s.text(x + 10, y + 18, "Legend", 12, bold=True)
    s.line([(x + 12, y + 36), (x + 62, y + 36)], COL["red"], 3)
    s.line([(x + 12, y + 44), (x + 62, y + 44)], COL["black"], 3)
    s.text(x + 72, y + 44, "power (3 px): red +, black -", 11)
    s.line([(x + 12, y + 62), (x + 62, y + 62)], COL["green"], 1.5)
    s.text(x + 72, y + 66, "signal (1.5 px), colour = wire colour", 11)
    s.line([(x + 12, y + 84), (x + 62, y + 84)], COL["grey"], 2)
    s.text(x + 72, y + 88, "USB cable", 11)
    s.line([(x + 12, y + 106), (x + 62, y + 106)], COL["black"], 1.5, dash=True)
    s.text(x + 72, y + 110, "dashed = ASSUMED or OFF in the PoC", 11)
    s.flag(x + 20, y + 130, "NAME", "r")
    s.text(x + 72, y + 134, "net flag: same name = same wire", 11)
    s.dot(x + 20, y + 154)
    s.text(x + 72, y + 158, "dot = wires joined", 11)


def footer(s):
    s.text(20, s.h - 14, STATUS, 12, bold=True)


# ---------------------------------------------------------------------------------------------
# SHEET 1
def sheet1():
    s = Svg(1800, 1250, "Sheet 1. Power, drive and E-stop (generated from tools/wiring/netlist.py)")
    s.text(900, 26, "Sheet 1 of 2. Power, drive and E-stop (Figure 10)", 17, "middle", bold=True)
    BUSX, STARX = 560, 1450
    # ---- power chain
    s.box(20, 70, 120, 80, "Battery", ["LiFePO4 4S2P", "12.8 V, 12 Ah"])
    s.pin(140, 90, "r", "-")
    s.pin(140, 130, "r", "+")
    s.box(175, 70, 90, 80, "XT90-S", ["anti-spark", "plug"], tdy=40)
    s.pin(175, 90, "l", "A-")
    s.pin(175, 130, "l", "A+")
    s.pin(265, 90, "r", "B-")
    s.pin(265, 130, "r", "B+")
    s.line([(220, 70), (220, 150)], "#000", 1, dash=True)
    s.wire([(140, 90), (175, 90)], "BATT-")
    s.wire([(140, 130), (175, 130)], "BATT+")
    s.box(300, 112, 70, 36, "F_MAIN", ["30 A"], dashed=True, tdy=14)
    s.text(335, 163, "size OPEN, ASSUMED", 11, "middle")
    s.wire([(265, 130), (300, 130)], "MAIN-F")
    s.box(410, 112, 90, 36, "SW_MASTER", ["40 A+"], tdy=14)
    s.wire([(370, 130), (410, 130)], "MAIN-S")
    s.wire([(500, 130), (BUSX, 130)], "BUS+")
    s.text(BUSX, 110, "BUS+ bar, +12.8 V", 12, "middle", bold=True)
    s.wire([(BUSX, 130), (BUSX, 1170)], "BUS+", w=7)
    s.wire([(265, 90), (280, 90), (280, 62), (STARX, 62), (STARX, 1175)], "BATT-")
    s.wire([(STARX, 62), (STARX, 1175)], "BATT-", w=7)
    s.text(600, 56, "BATT- through the XT90-S to the STAR bar (black, 12 AWG)", 11)
    s.text(STARX, 48, "STAR: star ground stud / bar", 12, "middle", bold=True)

    # ---- rows
    rows = [m for m in N.MODULES]
    for i, (m, side, place, wheel) in enumerate(rows):
        y0 = 95 + 180 * i
        yp, ym, yr = y0 + 90, y0 + 130, y0 + 163
        rp, lp, rn, ln = N.SIDE_PINS[side]
        # bus tap and fuse
        s.dot(BUSX, yp)
        s.wire([(BUSX, yp), (595, yp)], "BUS+")
        s.box(595, yp - 18, 60, 36, f"F_{m}", ["10 A"], dashed=False, tdy=14)
        s.pin(595, yp, "l", None)
        s.pin(655, yp, "r", None)
        s.wire([(655, yp), (690, yp)], f"P-{m}+F")
        s.text(672, yp - 6, f"P-{m}", 11, "middle")
        # XP connector: S half (female, bus side) and L half (male, module side)
        s.text(740, yp - 26, f"XP_{m} XT60 pair", 11, "middle")
        s.box(690, yp - 18, 40, 62, None, [], dashed=True)
        s.box(750, yp - 18, 40, 62, None, [], dashed=True)
        s.text(710, yp + 6, "S", 11, "middle", bold=True)
        s.text(770, yp + 6, "L", 11, "middle", bold=True)
        s.text(710, yp + 22, "female", 11, "middle")
        s.text(770, yp + 22, "male", 11, "middle")
        for yy in (yp, ym):
            s.line([(730, yy), (750, yy)], "#111", 1.5, dash=True)
        s.pin(690, yp, "l", None)
        s.pin(690, ym, "l", None)
        s.text(702, ym + 4, "", 11)
        s.wire([(690, ym), (675, ym), (675, yr), (STARX, yr)], f"P-{m}-")
        s.dot(STARX, yr)
        s.wire([(790, yp), (840, yp)], f"P-{m}+")
        s.text(815, yp - 6, f"P-{m}", 11, "middle")
        s.wire([(790, ym), (840, ym)], f"P-{m}-")
        # module
        mx, my, mw, mh = 840, y0 + 66, 210, 92
        s.rect(mx, my, mw, mh, fill="#f4f4f4")
        s.text(mx + mw / 2, my + 30, f"Module {m} BTS7960", 11, "middle", bold=True)
        s.text(mx + mw / 2, my + 44, f"{wheel} ({side} {place})", 11, "middle")
        s.text(mx + mw / 2, my + 58, f"RPWM pin {rp[1:]}, LPWM pin {lp[1:]}", 11, "middle")
        s.text(mx + 30, my + 84, "R_IS open", 11, "middle")
        s.text(mx + 170, my + 84, "L_IS open", 11, "middle")
        s.pin(mx, yp, "l", "B+")
        s.pin(mx, ym, "l", "B-")
        s.pin(mx + mw, yp, "r", "M+")
        s.pin(mx + mw, ym, "r", "M-")
        for j, (pn, fl) in enumerate((("RPWM", rn), ("LPWM", ln), ("VCC", "5V-LOG"), ("R_EN", "EN-ESTOP"),
                                      ("L_EN", "EN-ESTOP"), ("GND", "GND"))):
            px = mx + 22 + 34 * j
            s.pin(px, my, "t", pn)
            fc = {"RPWM": "#1f8a3b", "LPWM": "#1f5fbf", "VCC": "#e07000", "R_EN": "#c9a400", "L_EN": "#c9a400",
                  "GND": "#111"}[pn]
            s.line([(px, my), (px, my - 2)], fc, 1.5)
            s.flag(px, my - 2, fl, "r", color=fc, up=True)
        s.text(mx - 8, y0 + 40, f"H-{side[0].upper()}", 12, "end", bold=True)
        # motor lead
        s.text(1120, yp - 26, f"XM_{m} XT60 pair", 11, "middle")
        s.wire([(1050, yp), (1090, yp)], f"M-{m}+S")
        s.text(1070, yp - 6, f"M-{m}", 11, "middle")
        s.wire([(1050, ym), (1090, ym)], f"M-{m}-S")
        s.box(1090, yp - 18, 40, 62, None, [], dashed=True)
        s.box(1150, yp - 18, 40, 62, None, [], dashed=True)
        s.text(1110, yp + 6, "S", 11, "middle", bold=True)
        s.text(1170, yp + 6, "L", 11, "middle", bold=True)
        s.text(1110, yp + 22, "female", 11, "middle")
        s.text(1170, yp + 22, "male", 11, "middle")
        for yy in (yp, ym):
            s.line([(1130, yy), (1150, yy)], "#111", 1.5, dash=True)
        s.wire([(1190, yp), (1330, yp)], f"M-{m}+")
        s.wire([(1190, ym), (1330, ym)], f"M-{m}-")
        s.text(1290, yp - 6, f"M-{m}", 11, "middle")
        # C_MOT between the motor leads
        s.dot(1210, yp)
        s.dot(1210, ym)
        s.line([(1210, yp), (1210, yp + 8)], "#111", 1.5)
        s.line([(1210, ym), (1210, ym - 8)], "#111", 1.5)
        s.rect(1200, yp + 8, 20, 24, fill="#fff")
        s.text(1230, yp + 24, f"C_MOT_{m} 0.1 uF", 11, "start")
        s.box(1330, yp - 18, 100, 62, f"MOT_{m}", ["IG32 12 V", "no encoder"], tdy=14)
        s.pin(1330, yp, "l", "+")
        s.pin(1330, ym, "l", "-")

    # ---- left region: rail parts
    s.box(395, 175, 125, 30, "C_RAIL 2200 uF", [], tdy=19)
    s.wire([(520, 190), (BUSX, 190)], "BUS+")
    s.dot(BUSX, 190)
    s.wire([(395, 190), (363, 190)], "STAR")
    s.flag(363, 190, "STAR", "l")
    s.box(395, 225, 125, 30, "TVS_RAIL SMBJ15A", [], tdy=19)
    s.wire([(520, 240), (BUSX, 240)], "BUS+")
    s.dot(BUSX, 240)
    s.wire([(395, 240), (363, 240)], "STAR")
    s.flag(363, 240, "STAR", "l")
    s.text(30, 195, "Bus capacitor and TVS hang on BUS+", 11)
    # control strip
    s.text(30, 275, "CONTROL STRIP (logic power and E-stop)", 12, bold=True)
    s.dot(BUSX, 310)
    s.wire([(BUSX, 310), (520, 310)], "BUS+")
    s.box(450, 292, 70, 36, "F_LOG", ["2 A"], dashed=True, tdy=14)
    s.wire([(450, 310), (410, 310)], "LOG-IN")
    s.box(260, 295, 150, 75, "BUCK_LOG", ["5.0 V", "ASSUMED"], dashed=True, tdy=32)
    s.pin(410, 310, "r", "IN+")
    s.pin(410, 350, "r", "IN-")
    s.pin(260, 310, "l", "OUT+")
    s.pin(260, 350, "l", "OUT-")
    s.wire([(410, 350), (440, 350)], "STAR")
    s.flag(440, 350, "STAR", "r")
    s.wire([(260, 350), (228, 350)], "STAR")
    s.flag(228, 350, "STAR", "l")
    s.wire([(260, 310), (170, 310), (170, 410)], "5V-LOG")
    s.flag(170, 380, "5V-LOG", "l", color=COL["orange"])
    s.dot(170, 380)
    s.text(30, 292, "5V-LOG goes to VCC of all 6 modules", 11)
    s.box(130, 410, 200, 84, "SW_ESTOP", ["E-stop mushroom,", "NC closed when healthy"], tdy=34)
    s.pin(170, 410, "t", None)
    s.text(182, 425, "COM", 11, "start")
    s.pin(230, 494, "b", None)
    s.text(242, 490, "NC", 11, "start")
    s.pin(330, 452, "r", "NO open")
    s.line([(330, 452), (345, 452)], "#111", 1.5)
    s.wire([(230, 494), (230, 512)], "EN-ESTOP")
    s.dot(230, 512)
    s.wire([(230, 512), (170, 512)], "EN-ESTOP")
    s.box(100, 497, 70, 30, "R_PD 10 k", [], dashed=True, tdy=19)
    s.wire([(100, 512), (70, 512)], "GND")
    s.flag(70, 512, "GND", "l")
    s.wire([(230, 512), (290, 512)], "EN-ESTOP")
    s.box(290, 497, 70, 30, "R_B 10 k", [], dashed=True, tdy=19)
    s.wire([(360, 512), (400, 512)], "ESTOP-B")
    s.wire([(230, 512), (230, 545)], "EN-ESTOP")
    s.flag(230, 545, "EN-ESTOP", "r", color=COL["yellow"])
    s.box(400, 495, 50, 50, "Q1", [], dashed=True, tdy=33)
    s.pin(400, 512, "l", "B")
    s.pin(425, 495, "t", "C")
    s.pin(425, 545, "b", "E")
    s.wire([(425, 495), (425, 470)], "ESTOP-SENSE")
    s.flag(425, 470, "ESTOP-SENSE", "r", color=COL["yellow"])
    s.text(462, 500, "to Mega D30", 11)
    s.text(462, 514, "(sheet 2)", 11)
    s.wire([(425, 545), (425, 566)], "GND")
    s.flag(425, 566, "GND", "r")
    s.text(30, 590, "EN-ESTOP: switch open (pressed, wire cut or buck dead): 12 enable pins low,", 11)
    s.text(30, 604, "drive disabled, motors COAST. Mega cannot override.", 11, bold=True)
    s.text(30, 618, "Switch open = EN-ESTOP pulled low by R_PD, Q1 off, Mega pin 30 reads HIGH = E-stop.", 11)
    # battery divider
    s.text(30, 660, "BATTERY SENSE DIVIDER", 12, bold=True)
    s.dot(BUSX, 690)
    s.wire([(BUSX, 690), (520, 690)], "BUS+")
    s.box(440, 675, 80, 30, "R_DIV1 30 k", [], dashed=True, tdy=19)
    s.wire([(440, 690), (305, 690)], "VBAT-SENSE")
    s.dot(400, 690)
    s.wire([(400, 690), (400, 730)], "VBAT-SENSE")
    s.box(360, 730, 80, 30, "R_DIV2 10 k", [], dashed=True, tdy=19)
    s.wire([(400, 760), (400, 780)], "GND")
    s.flag(400, 780, "GND", "r")
    s.wire([(305, 690), (305, 730)], "VBAT-SENSE")
    s.box(265, 730, 80, 30, "C_DIV 100 nF", [], tdy=19)
    s.wire([(305, 760), (305, 780)], "GND")
    s.flag(305, 780, "GND", "l")
    s.wire([(305, 690), (250, 690)], "VBAT-SENSE")
    s.flag(250, 690, "VBAT-SENSE", "l")
    s.text(30, 716, "to Mega A1 (sheet 2)", 11)
    # arm block (OFF in the PoC)
    s.rect(30, 805, 510, 230, fill="#fff", dash=True, rx=6)
    s.text(40, 823, "ARM branch: OFF in the PoC", 12, bold=True)
    s.dot(BUSX, 860)
    s.wire([(BUSX, 860), (520, 860)], "BUS+")
    s.box(450, 842, 70, 36, "F_SERVO", ["10 A"], dashed=True, tdy=14)
    s.wire([(450, 860), (410, 860)], "SERVO-IN")
    s.box(260, 840, 150, 80, "BUCK_SERVO", ["6.0-7.4 V"], dashed=True, tdy=44)
    s.pin(410, 860, "r", "IN+")
    s.pin(410, 900, "r", "IN-")
    s.pin(260, 860, "l", "OUT+")
    s.pin(260, 900, "l", "OUT-")
    s.wire([(410, 900), (440, 900)], "STAR")
    s.flag(440, 900, "STAR", "r")
    s.box(60, 835, 170, 185, "ARM (4 servos)", ["RKI-1248", "OFF in the PoC"], dashed=True)
    s.wire([(260, 860), (230, 860)], "SERVO-V+")
    s.pin(230, 860, "r", "V+")
    s.wire([(260, 900), (230, 900)], "STAR")
    s.pin(230, 900, "r", "GND")
    s.dot(245, 900)
    s.wire([(245, 900), (245, 925)], "STAR")
    s.flag(245, 925, "STAR", "r")
    for k, (sig, pn) in enumerate((("WAIST", "D22"), ("SHOULDER", "D23"), ("ELBOW", "D24"), ("GRIPPER", "D26"))):
        yy = 950 + 18 * k
        s.pin(230, yy, "r", sig.capitalize())
        s.wire([(230, yy), (330, yy)], f"SERVO-{sig}")
        s.flag(330, yy, f"SERVO-{sig}", "r")
        s.text(462, yy + 4, f"to Mega {pn}", 11)
    s.text(30, 1062, "Arm signals: pin D25 (wrist) is open, the real arm has no wrist.", 11)
    # notes
    s.text(30, 1100, "No relay in the default design. Optional power-cut relay:", 11)
    s.text(30, 1114, "see WIRING_HARNESS.md section 7.", 11)
    s.text(30, 1142, "12 XT60 pairs: 6 power leads + 6 motor leads (+ 1 XT90-S).", 11, bold=True)
    s.text(30, 1160, "XP_xx / XM_xx: S = female half, L = male half, ASSUMED parts (dashed).", 11)
    # right region
    legend(s, 1490, 90)
    s.lines(1490, 300, ["Signal harness per side (5 wires each):",
                        "H-L to modules L1 L2 L3, H-R to modules R1 R2 R3",
                        "green RPWM, blue LPWM, orange VCC,",
                        "yellow EN (R_EN + L_EN), black GND"], bold_first=True)
    s.lines(1490, 380, ["Mega pins (sheet 2):",
                        "L_RPWM = D5, L_LPWM = D2 (left side)",
                        "R_RPWM = D6, R_LPWM = D7 (right side)",
                        "ESTOP-SENSE = D30, VBAT-SENSE = A1"], bold_first=True)
    s.lines(1490, 460, ["Lead ids:",
                        "P-L1..P-R3 fused power leads (F_xx to module)",
                        "M-L1..M-R3 motor leads (module to motor)"], bold_first=True)
    s.lines(1490, 520, ["Left side: L1 front, L2 middle, L3 rear.",
                        "Right side: R1 front, R2 middle, R3 rear.",
                        "Each module has its own 10 A fuse F_xx."], bold_first=False)
    s.lines(1490, 590, ["Return poles: each XP S- goes down and",
                        "right to the STAR bar (thick black bar)."])
    footer(s)
    return s



def hop_wire(s, net, x1, x2, y, hops, color=None, w=None):
    """Horizontal wire from x1 to x2 at y with small hop arcs at the given x values."""
    color = color or ncol(net)
    w = w or nwidth(net)
    d = ' stroke-dasharray="6 4"' if not N.NETS[net]["poc"] else ""
    sign = 1 if x2 > x1 else -1
    p = f"M{x1:.1f},{y:.1f}"
    for hx in sorted(hops, key=lambda v: v * sign):
        p += f" H{hx - 6 * sign:.1f} A6,6 0 0 {1 if sign > 0 else 0} {hx + 6 * sign:.1f},{y:.1f}"
    p += f" H{x2:.1f}"
    s.add(f'<path d="{p}" fill="none" stroke="{color}" stroke-width="{w}" stroke-linecap="round"{d}/>')


# ---------------------------------------------------------------------------------------------
# SHEET 2
def sheet2():
    s = Svg(1800, 1250, "Sheet 2. Mega, sensors and sense inputs (generated from tools/wiring/netlist.py)")
    s.text(900, 26, "Sheet 2 of 2. Mega, sensors and sense inputs (Figure 14)", 17, "middle", bold=True)
    MX, MY, MW, MH = 640, 210, 260, 800
    s.rect(MX, MY, MW, MH, fill="#f4f4f4")
    s.text(MX + MW / 2, MY + 18, "MEGA", 14, "middle", bold=True)
    s.text(MX + MW / 2, MY + 33, "Arduino Mega 2560, 5 V logic", 11, "middle")
    # --- top: motor PWM
    top = [("D5", 680, 185, "l", "L_RPWM", "PIN_LEFT_PWM_R OC3A", "L1 L2 L3"),
           ("D2", 720, 140, "l", "L_LPWM", "PIN_LEFT_PWM_L OC3B", "L1 L2 L3"),
           ("D7", 820, 140, "r", "R_LPWM", "PIN_RIGHT_PWM_L OC4B", "R1 R2 R3"),
           ("D6", 860, 185, "r", "R_RPWM", "PIN_RIGHT_PWM_R OC4A", "R1 R2 R3")]
    for pn, x, fy, d, net, fw, mods in top:
        s.pin(x, MY, "t", pn)
        s.wire([(x, MY), (x, fy)], net)
        s.flag(x, fy, f"{pn} {fw} = {net}", d, color=ncol(net))
        if d == "l":
            s.text(x - 8, fy + 20, f"to sheet 1, modules {mods}", 11, "end")
        else:
            s.text(x + 8, fy + 20, f"to sheet 1, modules {mods}", 11, "start")
        # --- left edge
    L = MX
    def lp(y, pn, label, net=None, flagtxt=None, note=None, dash=False, openpin=False):
        s.pin(L, y, "l", None)
        s.text(L + 6, y + 4, f"{pn} {label}", 11, "start")
        if openpin:
            s.line([(L, y), (L - 30, y)], "#111", 1.5)
            s.text(L - 36, y + 4, "open", 11, "end")
            return
        if flagtxt:
            s.wire([(L, y), (L - 30, y)], net)
            s.flag(L - 30, y, flagtxt, "l", color=ncol(net))
    lp(270, "D30", "PIN_ESTOP", "ESTOP-SENSE", "ESTOP-SENSE")
    s.text(L - 30 - tw("ESTOP-SENSE") - 28, 274, "from Q1, sheet 1", 11, "end")
    s.text(L - 4, 298, "INPUT_PULLUP, LOW = healthy, HIGH = E-stop", 11, "end")
    lp(330, "A1", "PIN_BATTERY_ADC", "VBAT-SENSE", "VBAT-SENSE")
    s.text(L - 30 - tw("VBAT-SENSE") - 28, 334, "from divider, sheet 1", 11, "end")
    s.pin(L, 360, "l", None); s.text(L + 6, 364, "D20 SDA", 11)
    s.pin(L, 390, "l", None); s.text(L + 6, 394, "D21 SCL", 11)
    s.pin(L, 530, "l", None); s.text(L + 6, 534, "D19 RX1 (Serial1)", 11)
    lp(560, "D18", "TX1", openpin=True)
    lp(610, "A0", "PIN_GRIP_ADC", openpin=True)
    for y, pn, nm, net in ((650, "D22", "SERVO_WAIST", "SERVO-WAIST"), (675, "D23", "SERVO_SHOULDER", "SERVO-SHOULDER"),
                           (700, "D24", "SERVO_ELBOW", "SERVO-ELBOW"), (750, "D26", "SERVO_GRIPPER", "SERVO-GRIPPER")):
        lp(y, pn, nm, net, net)
        s.text(L - 30 - tw(net) - 28, y + 4, "OFF in the PoC", 11, "end")
    lp(725, "D25", "wrist, no wrist", openpin=True)
    # --- right edge: ultrasonic
    R = MX + MW
    gys = [275 + 105 * k for k in range(5)]
    for (uid, name, trig, echo), gy in zip(N.ULTRASONICS, gys):
        key = uid.replace("US_", "")
        for pin, yy, kind in ((trig, gy, "TRIG"), (echo, gy + 24, "ECHO")):
            s.pin(R, yy, "r", None)
            s.text(R - 6, yy + 4, f"PIN_{uid}_{kind} {pin}", 11, "end")
            s.wire([(R, yy), (1150, yy)], f"{uid}-{kind}")
        s.box(1150, gy - 14, 140, 56, uid, [name, "ASSUMED"], dashed=True, tdy=14)
        s.pin(1150, gy, "l", "TRIG")
        s.pin(1150, gy + 24, "l", "ECHO")
        s.pin(1290, gy, "r", "VCC")
        s.pin(1290, gy + 24, "r", "GND")
        s.wire([(1290, gy), (1330, gy)], "5V-SENS")
        s.dot(1330, gy)
        hop_wire(s, "GND", 1290, 1400, gy + 24, [1330])
        s.dot(1400, gy + 24)
    # buses
    s.wire([(1330, 80), (1330, 1180)], "5V-SENS", w=7)
    s.wire([(1400, 80), (1400, 1160)], "GND", w=7)
    s.text(1330, 46, "5V-SENS", 11, "middle", bold=True)
    s.text(1400, 46, "GND", 11, "middle", bold=True)
    s.text(1365, 66, "C_SENS 100 uF", 11, "middle")
    s.box(1342, 76, 46, 24, None, [], dashed=True)
    s.wire([(1330, 88), (1342, 88)], "5V-SENS")
    s.wire([(1388, 88), (1400, 88)], "GND")
    s.dot(1330, 88)
    s.dot(1400, 88)
    s.text(1415, 110, "5V-SENS and GND:", 11, bold=True)
    s.text(1415, 124, "WAGO-style distribution blocks", 11)
    s.text(1415, 138, "(C_SENS ASSUMED, dashed)", 11)
    # --- bottom power pins
    B = MY + MH
    for x, pn in ((680, "3V3"), (730, "5V"), (780, "GND"), (850, "USB")):
        s.pin(x, B, "b", pn)
    s.wire([(680, B), (680, B + 20), (300, B + 20), (300, 420)], "3V3")
    s.dot(300, 580)
    s.wire([(730, B), (730, 1180), (1330, 1180)], "5V-SENS")
    s.wire([(780, B), (780, 1160)], "GND")
    hop_wire(s, "GND", 780, 1400, 1160, [1330])
    s.text(740, 1175, "", 11)
    s.text(1000, 1174, "Mega 5V pin to 5V-SENS", 11, "start")
    s.text(1000, 1154, "Mega GND to GND block", 11, "start")
    # USB
    s.wire([(850, B), (850, 1080), (880, 1080)], "USB-U1")
    s.box(880, 1060, 180, 70, "Raspberry Pi 5", ["own 4-cell shield"], tdy=18)
    s.pin(880, 1080, "l", "USB1")
    s.pin(1060, 1110, "r", "USB2")
    s.text(865, 1074, "U1", 11, "end", bold=True)
    s.text(900, 1052, "U1: ONLY ground link to the Pi", 11, bold=True)
    s.wire([(1060, 1110), (1110, 1110)], "USB-U2")
    s.box(1110, 1090, 130, 40, "LIDAR", ["RPLiDAR"], tdy=16)
    s.text(1085, 1104, "U2", 11, "middle", bold=True)
    s.pin(1110, 1110, "l", None)
    # --- BNO block
    s.text(60, 320, "BNO085 I2C block", 12, bold=True)
    s.box(60, 340, 140, 110, "BNO085", ["I2C 0x4A", "(0x4B alt)"], tdy=60)
    s.pin(200, 360, "r", "SDA"); s.pin(200, 390, "r", "SCL"); s.pin(200, 420, "r", "VIN"); s.pin(130, 450, "b", "GND")
    s.box(360, 340, 120, 110, "SHIFT_I2C", ["3.3 / 5 V", "ASSUMED"], dashed=True, tdy=50)
    for y, h, l in ((360, "HV1", "LV1"), (390, "HV2", "LV2"), (420, "HV", "LV")):
        s.pin(520, y, "r", h)
        s.pin(360, y, "l", l)
    s.pin(420, 450, "b", "GND")
    s.wire([(640, 360), (520, 360)], "SDA-HV")
    s.wire([(640, 390), (520, 390)], "SCL-HV")
    s.wire([(360, 360), (200, 360)], "SDA-LV")
    s.wire([(360, 390), (200, 390)], "SCL-LV")
    s.wire([(360, 420), (200, 420)], "3V3")
    s.dot(300, 420)
    s.text(300, 355, "SDA 3.3 V", 11, "middle"); s.text(300, 384, "SCL 3.3 V", 11, "middle")
    s.text(580, 354, "SDA 5 V", 11, "middle"); s.text(580, 384, "SCL 5 V", 11, "middle")
    s.wire([(520, 420), (560, 420)], "5V-SENS")
    s.flag(560, 420, "5V-SENS", "r", color=COL["red"])
    for x, y in ((130, 450), (420, 450)):
        s.wire([(x, y), (x, y + 15)], "GND")
        s.flag(x, y + 15, "GND", "r")
    # --- MTF block
    s.box(60, 510, 140, 100, "MTF-02P", ["flow + ToF", "3.3 V logic"], tdy=50)
    s.pin(200, 530, "r", "TX"); s.pin(200, 555, "r", "5V"); s.pin(200, 580, "r", "RX"); s.pin(130, 610, "b", "GND")
    s.line([(200, 580), (215, 580)], "#111", 1.5)
    s.text(222, 584, "open", 11)
    s.wire([(200, 555), (215, 555)], "5V-SENS")
    s.flag(215, 555, "5V-SENS", "r", color=COL["red"])
    s.box(400, 510, 120, 100, "SHIFT_UART", ["ASSUMED"], dashed=True, tdy=60)
    s.pin(520, 530, "r", "HV1"); s.pin(520, 550, "r", "HV2"); s.pin(520, 580, "r", "HV")
    s.pin(400, 530, "l", "LV1"); s.pin(400, 550, "l", "LV2"); s.pin(400, 580, "l", "LV"); s.pin(460, 610, "b", "GND")
    s.text(525, 554, "open", 11); s.text(395, 554, "open", 11, "end")
    hop_wire(s, "MTF-TX", 200, 400, 530, [300])
    s.wire([(520, 530), (640, 530)], "MTF-RX1")
    s.wire([(400, 580), (300, 580)], "3V3")
    s.wire([(520, 580), (560, 580)], "5V-SENS")
    s.flag(560, 580, "5V-SENS", "r", color=COL["red"])
    for x, y in ((130, 610), (460, 610)):
        s.wire([(x, y), (x, y + 15)], "GND")
        s.flag(x, y + 15, "GND", "r")
    s.text(300, 524, "", 11)
    # --- budget table
    bx, by = 1440, 170
    s.rect(bx, by, 350, 285, fill="#fff", stroke="#000", sw=1)
    s.text(bx + 10, by + 18, "POWER BUDGET (mA) - ESTIMATES, not measured", 11, bold=True)
    y = by + 38
    s.text(bx + 10, y, "Mega 5 V pin (from the Pi USB)", 11, bold=True)
    y += 16
    for nm, ma, _ in N.BUDGET_5V:
        s.text(bx + 14, y, nm, 11); s.text(bx + 335, y, str(ma), 11, "end"); y += 15
    s5 = sum(x[1] for x in N.BUDGET_5V)
    s.line([(bx + 10, y - 10), (bx + 340, y - 10)], "#000", 1)
    s.text(bx + 14, y + 4, f"sum {s5} mA, USB limit {N.USB_LIMIT_MA} mA", 11, bold=True)
    y += 28
    s.text(bx + 10, y, "Mega 3V3 pin (BNO085 side)", 11, bold=True)
    y += 16
    for nm, ma, _ in N.BUDGET_3V3:
        s.text(bx + 14, y, nm, 11); s.text(bx + 335, y, str(ma), 11, "end"); y += 15
    s3 = sum(x[1] for x in N.BUDGET_3V3)
    s.line([(bx + 10, y - 10), (bx + 340, y - 10)], "#000", 1)
    s.text(bx + 14, y + 4, f"sum {s3} mA, 3V3 pin limit {N.LIMIT_3V3_MA} mA (ASSUMED)", 11, bold=True)
    y += 28
    s.lines(bx + 10, y, ["Basis per line: see WIRING_NETLIST.md section 6.", "The BNO085 5 V line is its 3V3 regulator input."])
    # --- notes
    s.lines(930, 770, ["Ultrasonic sensors: ASSUMED HC-SR04 class 5 V parts;", "model not in the repo, not bought.",
                       "TRIG on the even pin, ECHO on the odd pin. 5 V echo goes", "straight into the Mega pin."], 11)
    s.text(930, 850, "5V-SENS is NOT 5V-LOG.", 12, bold=True)
    s.text(930, 866, "Never join the Mega 5V pin to the module logic buck.", 11, bold=True)
    s.lines(930, 890, ["The Mega is powered from the Pi USB (U1). The 5V-SENS and 3V3", "rails are not switched by the E-stop."], 11)
    s.text(30, 1080, "5V-SENS is NOT 5V-LOG. Never join the Mega 5V pin", 11, bold=True)
    s.text(30, 1094, "to the module logic buck.", 11, bold=True)
    s.lines(30, 1124, ["Servo pins D22 D23 D24 D26 and the arm: OFF in the PoC", "(dashed). D25 (wrist), D18 (TX1) and A0 are open."])
    legend(s, 1450, 1000 - 20) if False else legend(s, 1460, 600)
    s.lines(1460, 800, ["Pin numbers follow firmware/mega_controller/include/config.h.", "Sheet 1 has the power, drive and E-stop wiring."])
    footer(s)
    return s


# ---------------------------------------------------------------------------------------------
# FIGURE 07
def fig07():
    s = Svg(1300, 700, "Figure 7. E-stop hardware path (generated from tools/wiring/netlist.py)")
    s.text(650, 26, "Figure 7. E-stop loop: hardware drive disable and the Mega pin 30 sense", 16, "middle", bold=True)
    s.box(30, 100, 140, 80, "BUCK_LOG", ["5.0 V", "ASSUMED"], dashed=True, tdy=30)
    s.pin(170, 140, "r", "OUT+")
    s.wire([(170, 140), (250, 140)], "5V-LOG")
    s.flag(210, 140, "5V-LOG", "r", color=COL["orange"]) if False else s.text(210, 128, "5V-LOG", 11, "middle")
    s.box(250, 100, 170, 90, "SW_ESTOP", ["E-stop mushroom,", "NC closed when healthy"], tdy=44)
    s.pin(250, 140, "l", "COM")
    s.pin(420, 140, "r", "NC")
    s.wire([(420, 140), (520, 140)], "EN-ESTOP")
    s.dot(520, 140)
    s.wire([(520, 140), (780, 140)], "EN-ESTOP", arrow=True)
    s.text(530, 126, "EN-ESTOP node", 11, bold=True)
    s.text(600, 162, "to R_EN and L_EN of all 6 modules (12 pins)", 11)
    s.wire([(520, 140), (520, 205)], "EN-ESTOP")
    s.dot(520, 205)
    s.box(490, 220, 60, 36, "R_PD", ["10 k"], dashed=True, tdy=14)
    s.wire([(520, 205), (520, 220)], "EN-ESTOP")
    s.wire([(520, 256), (520, 280)], "GND")
    s.flag(520, 280, "GND", "r")
    s.wire([(520, 205), (590, 205)], "EN-ESTOP")
    s.box(590, 190, 60, 36, "R_B", ["10 k"], dashed=True, tdy=14)
    s.wire([(650, 208), (700, 208)], "ESTOP-B")
    s.box(700, 185, 56, 70, "Q1", [], dashed=True, tdy=32)
    s.pin(700, 208, "l", "B")
    s.pin(756, 200, "r", "C")
    s.pin(728, 255, "b", "E")
    s.wire([(728, 255), (728, 280)], "GND")
    s.flag(728, 280, "GND", "r")
    s.wire([(756, 200), (870, 200)], "ESTOP-SENSE")
    s.text(790, 192, "ESTOP-SENSE", 11, bold=True)
    s.rect(870, 110, 230, 190, fill="#f4f4f4")
    s.text(985, 128, "MEGA", 13, "middle", bold=True)
    s.pin(870, 200, "l", None)
    s.text(878, 204, "D30 = pin 30", 11)
    s.wire([(940, 200), (1030, 200)], "ESTOP-SENSE")
    s.dot(1030, 200)
    s.wire([(1030, 200), (1030, 168)], "ESTOP-SENSE", dash=True)
    s.box(1000, 140, 60, 28, "pull-up", [], dashed=True, tdy=18)
    s.text(1030, 134, "+5 V", 11, "middle")
    s.text(985, 232, "inside the Mega, INPUT_PULLUP", 11, "middle")
    s.text(985, 248, "(dashed: internal pull-up)", 11, "middle")
    s.text(985, 276, "firmware: LOW = healthy, HIGH = E-stop", 11, "middle")
    s.text(30, 320, "TRUTH TABLE", 13, bold=True)
    cols = [30, 290, 400, 480, 620]
    widths = [260, 110, 80, 140, 650]
    hdr = ["Case", "EN-ESTOP", "Q1", "Pin 30", "Result"]
    rows = [("Healthy, switch closed", "5 V", "on", "LOW", "drive enabled, firmware runs."),
            ("E-stop pressed", "0 V (R_PD)", "off", "HIGH (pull-up)", "drive disabled in hardware, firmware sees E-stop, zeroes PWM."),
            ("Wire to switch cut", "0 V", "off", "HIGH", "same as pressed (fails safe)."),
            ("Logic buck dead or F_LOG blown", "0 V", "off", "HIGH", "same as pressed; sensors stay on."),
            ("Wire to pin 30 cut", "5 V", "on", "HIGH (pull-up)", "firmware E-stop; hardware path still enabled."),
            ("Q1 shorted C-E", "n/a", "-", "LOW", "hardware path still works; firmware does not see the press.")]
    y = 330
    for r_i, row in enumerate([hdr] + rows):
        h = 28
        for c, (x, w) in enumerate(zip(cols, widths)):
            s.rect(x, y, w, h, fill="#ddd" if r_i == 0 else "#fff", stroke="#000", sw=1, rx=0)
            s.text(x + 6, y + 19, row[c], 11, bold=(r_i == 0))
        y += h
    s.lines(30, y + 30, ["Bench with no E-stop fitted: jumper pin 30 to GND (config.h).",
                         "Open items: some modules may have on-board pull-ups on the enable pins: measure EN-ESTOP with the switch open,",
                         "it must read below 0.8 V.",
                         "R_PD, R_B, Q1 and BUCK_LOG are ASSUMED parts (dashed). The mushroom switch is wired COM + NC; NO is unused."], 11)
    footer(s)
    return s


# ---------------------------------------------------------------------------------------------
# NET TABLE
def netlist_md():
    o = ["<!-- GENERATED by tools/wiring/gen_wiring.py: do not edit by hand -->", "",
         "# WIRING_NETLIST", "",
         "GENERATED by tools/wiring/gen_wiring.py: do not edit by hand. Source: tools/wiring/netlist.py.",
         "Design 2026-12-09. NOT wired, NOT measured. ASSUMED = not confirmed by a repo file.", "",
         "## 1. Parts", "", "| Id | Description | Pins | PoC | ASSUMED |", "| --- | --- | --- | --- | --- |"]
    for pid, p in N.PARTS.items():
        d = p["label"] + (f" ({p['note']})" if p["note"] else "")
        o.append(f"| {pid} | {d} | {' '.join(p['pins'])} | {'yes' if p['poc'] else 'OFF in the PoC'} | {'ASSUMED' if p['assumed'] else ''} |")
    o += ["", "## 2. Nets", ""]
    for kind in ("power", "ground", "signal", "usb"):
        o += [f"### {kind}", "", "| Net | Colour | Gauge | Endpoints | Note |", "| --- | --- | --- | --- | --- |"]
        for name, n in N.NETS.items():
            if n["kind"] != kind:
                continue
            note = n["note"] + ("" if n["poc"] else (" " if n["note"] else "") + "OFF in the PoC")
            o.append(f"| {name} | {n['colour']} | {n['gauge']} | {', '.join(n['ends'])} | {note} |")
        o.append("")
    o += ["## 3. Plug mates", "", "| Pin A | Pin B | Plug |", "| --- | --- | --- |"]
    for a, b, nt in N.MATES:
        o.append(f"| {a} | {b} | {nt} |")
    o += ["", "## 4. ASSUMED internal ties", "", "| Pin A | Pin B | Note |", "| --- | --- | --- |"]
    for a, b, nt in N.TIES:
        o.append(f"| {a} | {b} | {nt} |")
    o += ["", "## 5. Pins left open on purpose", "", "| Pin | Reason |", "| --- | --- |"]
    for p, nt in N.OPEN_PINS.items():
        o.append(f"| {p} | {nt} |")
    o += ["", "## 6. Power budget (estimates, nothing measured)", "", "### Mega 5 V pin", "",
          "| Load | mA | Basis |", "| --- | --- | --- |"]
    for nm, ma, b in N.BUDGET_5V:
        o.append(f"| {nm} | {ma} | {b} |")
    o += [f"| **Sum** | **{sum(x[1] for x in N.BUDGET_5V)}** | limit {N.USB_LIMIT_MA} mA (USB 2.0 port) |", "",
          "### Mega 3V3 pin", "", "| Load | mA | Basis |", "| --- | --- | --- |"]
    for nm, ma, b in N.BUDGET_3V3:
        o.append(f"| {nm} | {ma} | {b} |")
    o += [f"| **Sum** | **{sum(x[1] for x in N.BUDGET_3V3)}** | limit {N.LIMIT_3V3_MA} mA (ASSUMED) |", ""]
    return "\n".join(o)


if __name__ == "__main__":
    write(os.path.join(DIAG, "10_full_wiring_schematic.svg"), sheet1().render())
    write(os.path.join(DIAG, "14_mega_sensors_schematic.svg"), sheet2().render())
    write(os.path.join(DIAG, "07_estop_loop.svg"), fig07().render())
    write(os.path.join(ROOT, "docs/bringup/WIRING_NETLIST.md"), netlist_md())
