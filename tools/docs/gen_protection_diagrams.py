#!/usr/bin/env python3
"""Generate the protection-board schematics (PNG + SVG, black on white) for docs/bringup/PROTECTION_BOARD.md.

RECOMMENDATION, NOT BUILT, UNVERIFIED. matplotlib only (schemdraw is not installed and pip is not available).
Usage: python3 tools/docs/gen_protection_diagrams.py
Writes docs/bringup/diagrams/protection_*.png and .svg.
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "docs", "bringup", "diagrams")
OUT = os.path.normpath(OUT)
FS = 9
TAG = "RECOMMENDATION, NOT BUILT, UNVERIFIED"


class Sch:
    def __init__(self, w, h, title, name, scale=1.0):
        self.w, self.h, self.name = w, h, name
        self.fig = plt.figure(figsize=(w * scale, h * scale), dpi=140)
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, w)
        self.ax.set_ylim(0, h)
        self.ax.axis("off")
        self.ax.text(0.2, h - 0.3, title, fontsize=12, fontweight="bold", va="top")
        self.ax.text(w - 0.2, h - 0.3, TAG, fontsize=7.5, ha="right", va="top")

    # ---- primitives
    def wire(self, *pts, lw=1.4, ls="-"):
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        self.ax.plot(xs, ys, color="k", lw=lw, ls=ls, solid_capstyle="round")

    def dot(self, x, y, r=0.07):
        self.ax.add_patch(Circle((x, y), r, color="k", zorder=5))

    def text(self, x, y, s, fs=FS, ha="center", va="center", bold=False, italic=False, **kw):
        self.ax.text(x, y, s, fontsize=fs, ha=ha, va=va, fontweight="bold" if bold else "normal",
                     fontstyle="italic" if italic else "normal", **kw)

    def box(self, x, y, w, h, s="", ls="-", lw=1.3, fs=FS, bold=False, va="center", fill="white"):
        self.ax.add_patch(Rectangle((x, y), w, h, fill=True, fc=fill, ec="k", lw=lw, ls=ls, zorder=3))
        if s:
            self.text(x + w / 2, y + h / 2 if va == "center" else y + h - 0.15, s, fs=fs, bold=bold, va=va, zorder=6)

    def gnd(self, x, y):
        self.wire((x, y), (x, y - 0.2))
        for i, wd in enumerate((0.3, 0.2, 0.1)):
            self.wire((x - wd, y - 0.2 - i * 0.09), (x + wd, y - 0.2 - i * 0.09), lw=1.3)

    def rail(self, x1, x2, y, label=None, lw=2.2, lx=None, below=False):
        self.wire((x1, y), (x2, y), lw=lw)
        if label:
            self.text(lx if lx is not None else x1, y - 0.22 if below else y + 0.22, label, bold=True, ha="left",
                      va="top" if below else "bottom")

    # ---- two terminal parts, drawn between p1 and p2
    def two(self, kind, p1, p2, des, val="", side=1, sub="", lab_off=0.42):
        (x1, y1), (x2, y2) = p1, p2
        L = math.hypot(x2 - x1, y2 - y1)
        ux, uy = (x2 - x1) / L, (y2 - y1) / L
        nx, ny = -uy, ux
        mx, my = (x1 + x2) / 2, (y1 + y2) / 2

        def P(a, b):
            return (mx + ux * a + nx * b, my + uy * a + ny * b)

        def seg(a1, b1, a2, b2, lw=1.4):
            q1, q2 = P(a1, b1), P(a2, b2)
            self.wire(q1, q2, lw=lw)

        half = {"R": 0.42, "C": 0.08, "CP": 0.08, "D": 0.22, "S": 0.22, "Z": 0.22, "F": 0.42, "SW": 0.38,
                "COIL": 0.45, "NOD": 0.22}[kind]
        seg(-L / 2, 0, -half, 0)
        seg(half, 0, L / 2, 0)
        if kind == "R":
            pts = [P(-0.42, -0.15), P(0.42, -0.15), P(0.42, 0.15), P(-0.42, 0.15)]
            self.ax.add_patch(Polygon(pts, closed=True, fc="white", ec="k", lw=1.4, zorder=3))
        elif kind in ("C", "CP"):
            seg(-0.08, -0.3, -0.08, 0.3, 2)
            seg(0.08, -0.3, 0.08, 0.3, 2)
            if kind == "CP":
                qx, qy = P(-0.3, 0.32)
                self.text(qx, qy, "+", fs=10, bold=True)
        elif kind in ("D", "S", "Z", "NOD"):
            tri = [P(-0.2, -0.22), P(-0.2, 0.22), P(0.2, 0)]
            self.ax.add_patch(Polygon(tri, closed=True, fc="white", ec="k", lw=1.4, zorder=3))
            seg(0.2, -0.24, 0.2, 0.24, 2)
            if kind in ("S", "Z"):
                seg(0.2, 0.24, 0.12 if kind == "S" else 0.28, 0.24, 1.6)
                seg(0.2, -0.24, 0.28 if kind == "S" else 0.12, -0.24, 1.6)
        elif kind == "F":
            pts = [P(-0.42, -0.13), P(0.42, -0.13), P(0.42, 0.13), P(-0.42, 0.13)]
            self.ax.add_patch(Polygon(pts, closed=True, fc="white", ec="k", lw=1.4, zorder=3))
            seg(-0.42, 0, 0.42, 0)
        elif kind == "SW":
            seg(-0.38, 0, 0.38, 0.1)
            for a in (-0.38, 0.38):
                qx, qy = P(a, 0)
                self.dot(qx, qy, 0.06)
        elif kind == "COIL":
            pts = [P(-0.45, -0.22), P(0.45, -0.22), P(0.45, 0.22), P(-0.45, 0.22)]
            self.ax.add_patch(Polygon(pts, closed=True, fc="white", ec="k", lw=1.4, zorder=3))
            seg(-0.3, -0.22, 0.3, 0.22, 1.0)
        # label
        horizontal = abs(uy) < 0.5
        nv = val.count("\n") + 1 if val else 0
        if horizontal:
            lx, ly = P(0, side * lab_off)
            self.text(lx, ly, des, bold=True, va="bottom" if side > 0 else "top")
            yy = -0.32
            if val:
                vx, vy = P(0, side * yy)
                self.text(vx, vy, val, fs=8, va="top" if side > 0 else "bottom")
                yy -= 0.2 * nv + 0.08
            if sub:
                sx, sy = P(0, side * yy)
                self.text(sx, sy, sub, fs=7.5, bold=True, va="top" if side > 0 else "bottom")
        else:
            off = max(lab_off, 0.55)
            ha = "left" if side * nx > 0 else "right"
            lx, ly = P(0, 0)
            lx += nx * side * off
            ly += ny * side * off
            self.text(lx, ly + 0.2, des, bold=True, ha=ha)
            yy = ly - 0.0
            if val:
                self.text(lx, yy, val, fs=8, ha=ha, va="top")
                yy -= 0.2 * nv + 0.1
            if sub:
                self.text(lx, yy - 0.05, sub, fs=7.5, bold=True, ha=ha, va="top")

    def npn(self, x, y, des, val=""):
        """Base lead at (x-0.7, y). Returns (B, C, E)."""
        self.wire((x - 0.7, y), (x - 0.15, y))
        self.wire((x - 0.15, y - 0.35), (x - 0.15, y + 0.35), lw=2.4)
        self.wire((x - 0.15, y + 0.17), (x + 0.3, y + 0.55), (x + 0.3, y + 0.9))
        self.wire((x - 0.15, y - 0.17), (x + 0.3, y - 0.55), (x + 0.3, y - 0.9))
        self.ax.annotate("", xy=(x + 0.27, y - 0.52), xytext=(x + 0.08, y - 0.36),
                         arrowprops=dict(arrowstyle="-|>", color="k", lw=1.2))
        self.text(x + 0.6, y, des, bold=True, ha="left")
        if val:
            self.text(x + 0.6, y - 0.28, val, fs=8, ha="left")
        return (x - 0.7, y), (x + 0.3, y + 0.9), (x + 0.3, y - 0.9)

    def arrow(self, p1, p2, lw=1.2, both=False):
        self.ax.annotate("", xy=p2, xytext=p1,
                         arrowprops=dict(arrowstyle="<|-|>" if both else "-|>", color="k", lw=lw))

    def cross(self, x, y, s=0.3):
        self.wire((x - s, y - s), (x + s, y + s), lw=2.6)
        self.wire((x - s, y + s), (x + s, y - s), lw=2.6)

    def save(self):
        for ext in ("png", "svg"):
            self.fig.savefig(os.path.join(OUT, f"{self.name}.{ext}"), facecolor="white")
        plt.close(self.fig)
        print("wrote", self.name)


# ============================================================ 00 overview
def d00():
    s = Sch(17, 9.6, "Figure P0: protection overview (block diagram)", "protection_00_overview")
    s.text(0.3, 8.95, "Thick = battery power. Thin = logic. Dashed = optional. Detail in figures P1 to P9.", fs=8.5, ha="left")
    ym = 7.6
    s.box(0.3, 6.8, 2.0, 1.6, "BT1 4S2P LiFePO4\n12.8 V 12 Ah\nBMS 40 A", fs=8)
    chain = [(2.9, 4.2, "J1\nXT90-S", "-"), (4.8, 6.1, "F1\nmain fuse", "-"), (6.7, 8.0, "SW1\nmaster sw", "-"), (8.6, 9.9, "K1 (opt.)\ncontactor", "--")]
    xprev = 2.3
    for x1, x2, lab, ls in chain:
        s.wire((xprev, ym), (x1, ym), lw=2.6)
        s.box(x1, ym - 0.4, x2 - x1, 0.8, lab, fs=8, ls=ls)
        xprev = x2
    s.wire((xprev, ym), (10.6, ym), lw=2.6)
    s.ax.add_patch(Rectangle((10.6, 4.2), 0.5, 4.6, fc="k", ec="k", zorder=4))
    s.text(10.85, 9.1, "BB1 BUS+ bar", fs=8.5, bold=True)
    names = ["L1", "L2", "L3", "R1", "R2", "R3"]
    ys = [8.5, 7.7, 6.9, 6.1, 5.3, 4.5]
    for i, (y, n) in enumerate(zip(ys, names)):
        s.wire((11.1, y), (11.7, y), lw=1.6)
        s.box(11.7, y - 0.2, 0.8, 0.4, f"F{i+2}", fs=7)
        s.wire((12.5, y), (13.0, y), lw=1.6)
        s.box(13.0, y - 0.28, 1.6, 0.56, f"{'LEFT' if n[0] == 'L' else 'RIGHT'} MD20Amp", fs=8)
        s.wire((14.6, y), (15.1, y), lw=1.6)
        s.box(15.1, y - 0.28, 1.5, 0.56, f"motor {n}", fs=8)
    s.text(13.8, 3.95, "6 motor rows: 10 A fuse, XT60, MD20Amp (one per side, 3 motors in parallel), XT60, motor", fs=8)
    s.wire((13.8, 4.2), (13.8, 3.7)); 
    s.wire((13.8, 3.7), (13.8, 1.9), lw=1.6)
    s.text(13.95, 2.8, "B- of both MD20Amp\n14 AWG each", fs=8, ha="left")
    # surge
    s.box(9.9, 2.9, 1.9, 0.9, "C1 2200 uF\nD1 TVS", fs=8)
    s.wire((10.85, 3.8), (10.85, 4.2)); s.wire((10.85, 2.9), (10.85, 1.9), lw=1.6)
    # logic tap
    s.wire((10.6, 5.0), (3.6, 5.0)); s.dot(10.6, 5.0)
    s.text(7.1, 5.2, "tap before K1 if K1 is fitted", fs=8)
    s.wire((3.6, 5.0), (3.6, 4.3))
    s.box(3.0, 3.7, 1.2, 0.6, "F8 2 A", fs=8)
    s.wire((4.2, 4.0), (4.8, 4.0))
    s.box(4.8, 3.5, 1.8, 1.0, "U8 logic buck\n5.0 V", fs=8)
    s.wire((6.6, 4.0), (7.6, 4.0), lw=1.6)
    s.text(7.1, 4.25, "5V-LOG", fs=9, bold=True)
    s.wire((7.6, 4.0), (7.6, 3.3))
    s.text(7.8, 3.75, "VCC of 2 MD20Amp, SW2 COM", fs=8, ha="left")
    s.box(6.0, 2.5, 3.5, 0.8, "SW2 E-stop: EN-ESTOP to SLP\nof both MD20Amp (UNVERIFIED)", fs=8)
    s.wire((5.7, 3.5), (5.7, 1.9), lw=1.6)
    s.wire((1.3, 6.8), (1.3, 1.9), lw=2.8)
    s.text(1.5, 4.4, "P3 12 AWG", fs=8, ha="left")
    s.box(0.3, 1.3, 16.3, 0.6, "GS1 star ground (BB2): battery minus, 2 x MD20Amp B-, C1 / D1, buck 0 V, and ONE logic wire to the Mega GND", fs=8.5)
    s.box(0.3, 0.05, 3.2, 0.7, "Pi 5 + own 4-cell shield", fs=8)
    s.box(4.2, 0.05, 3.6, 0.7, "Mega 2560: PWM 5 6, DIR 2 7, pin 30, A1", fs=8)
    s.wire((3.5, 0.4), (4.2, 0.4))
    s.text(3.85, 0.62, "USB", fs=7.5)
    s.wire((6.0, 0.75), (6.0, 1.3))
    s.text(8.1, 0.4, "PWM and DIR lines: R1-R4 330 ohm (U7 buffer opt.) to the MD20Amp inputs; A1: R20/R21 divider from BB1; pin 30: Q1 from EN-ESTOP", fs=8, ha="left")
    s.save()


# ============================================================ 01 power path
def d01():
    s = Sch(17, 8.2, "Figure P1: main power path (battery to MD20Amp B+, supply 6 to 30 V)", "protection_01_power_path")
    ym = 4.4
    s.box(0.3, 3.3, 1.9, 2.2, "BT1\n4S2P LiFePO4\n12.8 V nom\n14.6 V full\n12 Ah, 3C=36 A\nBMS 40 A", fs=8)
    s.text(2.3, ym - 0.3, "+", fs=11, bold=True, ha="left")
    s.wire((2.2, ym), (3.0, ym), lw=2.4)
    # J1 connector
    s.box(3.0, ym - 0.4, 1.2, 0.8, "J1\nXT90-S", fs=8)
    s.text(3.6, ym - 0.7, "ESSENTIAL", fs=7.5, bold=True, va="top")
    s.wire((4.2, ym), (4.8, ym), lw=2.4)
    s.two("F", (4.8, ym), (6.0, ym), "F1 30 A", "blade, 12 AWG holder", sub="ESSENTIAL")
    s.wire((6.0, ym), (6.6, ym), lw=2.4)
    s.two("SW", (6.6, ym), (7.8, ym), "SW1", "master, 40 A DC", sub="ESSENTIAL")
    s.wire((7.8, ym), (8.4, ym), lw=2.4)
    s.box(8.4, ym - 0.32, 1.3, 0.64, "K1 contacts\n(optional)", ls="--", fs=8)
    s.text(9.05, ym - 0.6, "RECOMMENDED if\nrulebook needs cut", fs=7, bold=True, va="top")
    s.wire((9.7, ym), (10.2, ym), lw=2.4)
    s.text(2.6, ym + 0.2, "P1 12 AWG", fs=8)
    s.text(5.4, ym + 0.75, "", fs=8)
    s.text(7.2, ym + 0.95, "P2 12 AWG, 0.5 m", fs=8)
    # BB1
    s.ax.add_patch(Rectangle((10.2, 0.9), 0.35, 6.2, fc="k", ec="k", zorder=4))
    s.text(10.37, 7.35, "BB1  BUS+ bar (60 A)", bold=True)
    s.text(10.37, 0.55, "ESSENTIAL", fs=7.5, bold=True)
    # star
    s.ax.add_patch(Rectangle((15.9, 0.9), 0.35, 6.2, fc="k", ec="k", zorder=4))
    s.text(16.07, 7.35, "BB2  GS1 star ground", bold=True)
    s.text(16.07, 0.55, "ESSENTIAL", fs=7.5, bold=True)
    names = ["L1", "L2", "L3", "R1", "R2", "R3"]
    ys = [6.4, 5.5, 4.6, 3.7, 2.8, 1.9]
    # main feed enters BB1 at ym=4.4 (on bar)
    for i, (y, n) in enumerate(zip(ys, names)):
        x0 = 10.55
        s.wire((x0, y), (11.0, y), lw=1.8)
        s.two("F", (11.0, y), (12.0, y), f"F{i+2} 10 A", "", side=1, lab_off=0.2)
        s.wire((12.0, y), (12.5, y), lw=1.8)
        s.box(12.5, y - 0.2, 0.7, 0.4, "XT60", fs=7)
        s.wire((13.2, y), (13.6, y), lw=1.8)
        s.box(13.6, y - 0.3, 1.5, 0.6, f"{'LEFT' if n[0] == 'L' else 'RIGHT'} MD20Amp", fs=8.5, bold=True)
        s.text(13.6 + 0.05, y + 0.45, "B+", fs=7.5, ha="left")
        s.wire((15.1, y), (15.9, y), lw=1.8)
        s.text(15.5, y + 0.2, "B-", fs=7.5)
    s.text(12.0, 6.95, "14 AWG, 0.4 m", fs=8)
    s.text(11.5, 1.35, "ESSENTIAL (owned)", fs=7.5, bold=True)
    # return
    s.wire((16.07, 0.9), (16.07, 0.3), (1.25, 0.3), (1.25, 3.3), lw=2.4)
    s.text(8.0, 0.52, "P3  12 AWG  battery minus to the star stud (black)", fs=8.5)
    # taps
    s.wire((10.2, 6.9), (9.6, 6.9), lw=1.4)
    s.text(9.55, 6.9, "taps: F8 2 A to U8 logic buck (fig. P8),\nR20 divider to A1 (fig. P5)\n(before K1 if K1 is fitted)", fs=7.5, ha="right")
    # numbers
    s.box(0.3, 6.4, 5.4, 1.3, "", ls=":", lw=0.8)
    s.text(0.45, 7.55, "Current numbers (show the sums)", fs=8.5, bold=True, ha="left", va="top")
    s.text(0.45, 7.2, "6 x 7.5 A = 45 A  (pack 36 A, BMS 40 A, F1 30 A)\nFlat 9 A, 30 deg 25.7 A, 50 deg 36.9 A (model, estimates)\nStall current NOT stated: measure it", fs=8, ha="left", va="top")
    s.save()


# ============================================================ 02 bus surge
def d02():
    s = Sch(14, 7.6, "Figure P2: bus surge protection (bulk capacitor and TVS on BB1)", "protection_02_bus_surge")
    yp, yg = 5.6, 1.4
    s.wire((0.8, yp), (7.8, yp), lw=2.4)
    s.wire((0.8, yg), (7.8, yg), lw=2.4)
    s.text(0.8, yp + 0.3, "from SW1 (P2)", fs=8.5, ha="left", bold=True)
    s.text(7.8, yp + 0.3, "BUS+ (BB1)", fs=8.5, ha="right", bold=True)
    s.text(7.8, yg - 0.3, "GS1 (BB2)", fs=8.5, ha="right", bold=True, va="top")
    s.text(0.8, yg - 0.3, "to BT1 minus", fs=8.5, ha="left", va="top")
    s.arrow((7.9, yp), (8.5, yp), lw=2)
    s.text(8.55, yp, "to F2 to F7\nthen 2 MD20Amp", fs=8, ha="left")
    # C1
    s.dot(2.6, yp); s.dot(2.6, yg)
    s.two("CP", (2.6, yp), (2.6, yg), "C1", "2200 uF 35 V\nlow ESR, 105 C", side=-1, sub="ESSENTIAL")
    # D1 TVS (cathode to BUS+)
    s.dot(4.9, yp); s.dot(4.9, yg)
    s.two("Z", (4.9, yg), (4.9, yp), "D1", "TVS P6KE18A\n(or SMBJ15A)", side=1, sub="ESSENTIAL")
    # onboard
    s.dot(6.9, yp); s.dot(6.9, yg)
    s.box(6.55, 3.0, 0.7, 1.2, "", ls="--")
    s.wire((6.9, yp), (6.9, 4.2)); s.wire((6.9, 3.0), (6.9, yg))
    s.text(6.9, 3.6, "C", fs=9)
    s.text(6.9, 2.6, "MD20Amp\non-board\n? uF\nUNKNOWN", fs=7, va="top")
    s.text(9.0, 1.3, "", fs=7)
    # voltage ladder on right
    x0 = 10.6
    s.wire((x0, 0.9), (x0, 6.9), lw=1.2)
    levels = [(14.6, "14.6 V  pack full"), (15.3, "15.3 V  P6KE18A stand-off (SMBJ15A: 15.0)"),
              (17.1, "17.1 V  P6KE18A breakdown min"), (25.2, "25.2 V  P6KE18A clamp @ 24 A"),
              (30.0, "30 V  MD20Amp supply max (manual; UNVERIFIED)")]
    def Y(v):
        return 0.9 + (v - 12) * (6.0 / 28.0)
    s.text(x0 - 0.1, 6.95, "Voltage ladder", fs=9, bold=True, ha="left")
    for v, t in levels:
        s.wire((x0 - 0.15, Y(v)), (x0 + 0.15, Y(v)), lw=1.4)
    # place labels with manual y to avoid overlap
    labs = [(14.6, 1.0), (15.3, 1.55), (17.1, 2.1), (25.2, 3.9), (30.0, 4.6)]
    for (v, t), (_, ly) in zip(levels, labs):
        s.text(x0 + 0.3, ly, t, fs=7.5, ha="left")
        s.wire((x0 + 0.15, Y(v)), (x0 + 0.28, ly), lw=0.7)
    s.text(0.8, 0.5, "Pack full 14.6 V sits below the TVS stand-off; the clamp (25.2 V) sits below the MD20Amp supply maximum (UNVERIFIED).", fs=8, ha="left")
    s.text(3.8, 6.9, "Energy check (ASSUMED L = 2 mH per motor): 6 x 1/2 x 2e-3 x 7.5^2 = 0.34 J\n"
                    "With C1 alone and the battery cut: V = sqrt(12.8^2 + 2 x 0.34 / 2.2e-3) = 21.7 V (below 30 V)",
           fs=8, ha="center")
    s.save()


# ============================================================ 03 motor noise
def d03():
    s = Sch(16.5, 8.4, "Figure P3: motor noise parts and why there is NO diode across the motor", "protection_03_motor_noise")
    s.text(0.4, 7.45, "A. Inside one H-bridge driver (generic; MD20Amp internals NOT in repo)", fs=9.5, bold=True, ha="left")
    xl, xr = 2.4, 5.4
    yvs, yg, yo = 6.5, 1.6, 4.1
    s.wire((0.8, yvs), (6.6, yvs), lw=2.2); s.text(0.8, yvs + 0.25, "B+ (VS)", fs=8.5, ha="left", bold=True)
    s.wire((0.8, yg), (6.6, yg), lw=2.2); s.text(0.8, yg - 0.25, "B-", fs=8.5, ha="left", bold=True, va="top")
    for x, lab, dx in ((xl, "1", -0.8), (xr, "2", 0.8)):
        s.wire((x, yvs), (x, yg))
        s.box(x - 0.3, 4.9, 0.6, 0.8, f"HS{lab}", fs=8)
        s.box(x - 0.3, 2.5, 0.6, 0.8, f"LS{lab}", fs=8)
        s.dot(x, yo); s.dot(x, yvs); s.dot(x, yg)
        # body diode of HS: anode at OUT, cathode at VS
        xd = x + dx
        s.wire((x, yo), (xd, yo)); s.wire((x, yvs), (xd, yvs))
        s.two("D", (xd, yo), (xd, yvs), "", "")
        s.wire((x, yg), (xd, yg)); s.wire((x, yo), (xd, yo))
        s.dot(xd, yo)
    # LS diodes drawn at the same x as HS ones would overlap: draw them lower, anode GND, cathode OUT
    # (the long diode wires above already pass through OUT; show LS diodes on the inner side)
    for x, dx in ((xl, 0.8), (xr, -0.8)):
        xd = x + dx
        s.wire((x, yg), (xd, yg)); s.wire((x, yo), (xd, yo))
        s.two("D", (xd, yg), (xd, yo), "", "")
        s.dot(xd, yg); s.dot(xd, yo)
    s.ax.add_patch(Circle((3.9, yo), 0.45, fc="white", ec="k", lw=1.6, zorder=6))
    s.text(3.9, yo, "M", fs=11, bold=True, zorder=7)
    s.text(3.9, yo + 0.75, "motor", fs=8)
    s.text(0.5, 0.6, "Body diodes (4 in all) already carry the freewheel current.", fs=8.5, ha="left")
    s.text(xl - 0.3, yo + 0.25, "M+", fs=8.5, bold=True, ha="right")
    s.text(xr + 0.3, yo + 0.25, "M-", fs=8.5, bold=True, ha="left")
    s.wire((xl, yo), (3.45, yo)); s.wire((4.35, yo), (xr, yo))
    # Panel B
    s.text(8.0, 7.45, "B. Motor end (one motor, same for all 6)", fs=9.5, bold=True, ha="left")
    ym1, ym2 = 5.4, 3.0
    s.box(8.0, 2.6, 1.4, 3.2, "MD20Amp\none side\nMA / MB", fs=8.5)
    s.wire((9.4, ym1), (10.3, ym1), lw=1.8); s.wire((9.4, ym2), (10.3, ym2), lw=1.8)
    s.box(10.3, ym1 - 0.2, 0.7, 0.4, "XT60", fs=7); s.box(10.3, ym2 - 0.2, 0.7, 0.4, "XT60", fs=7)
    s.wire((11.0, ym1), (14.4, ym1), lw=1.8); s.wire((11.0, ym2), (14.4, ym2), lw=1.8)
    s.text(9.9, 6.0, "twisted pair, 14 AWG", fs=8, ha="left")
    s.ax.add_patch(Circle((14.4, 4.2), 0.6, fc="white", ec="k", lw=1.6, zorder=3))
    s.text(14.4, 4.2, "M", fs=12, bold=True, zorder=7)
    s.wire((14.4, ym1), (14.4, 4.8)); s.wire((14.4, ym2), (14.4, 3.6))
    s.text(14.4, 6.0, "Rhino IG32 (x6)", fs=8)
    # C2
    s.dot(11.9, ym1); s.dot(11.9, ym2)
    s.two("C", (11.9, ym1), (11.9, ym2), "C2..C7", "100 nF 50 V X7R\nat the motor", side=-1, sub="RECOMMENDED")
    # forbidden diode
    s.dot(13.2, ym1); s.dot(13.2, ym2)
    s.two("NOD", (13.2, ym1), (13.2, ym2), "", "")
    s.cross(13.2, 4.2, 0.45)
    s.text(13.05, 4.9, "NO diode", fs=9, bold=True, ha="right")
    # case
    s.wire((15.0, 4.2), (15.7, 4.2), ls="--")
    s.text(15.75, 4.2, "case", fs=8.5, ha="left")
    s.text(15.2, 3.6, "C8..C19:\n2 x 47 nF\nto case,\nOPTIONAL", fs=7.5, ha="left", va="top")
    s.text(0.5, 0.0, "", fs=8)
    s.text(8.0, 1.6, "Why no diode: the bridge drives both polarities (PWM and reverse). A diode across M+ and M-\n"
                    "is forward biased in one drive polarity and shorts the bridge output, and the supply through it.\n"
                    "The body diodes (panel A) already give the inductive current a path. Only a capacitor is safe.", fs=8.5, ha="left", va="top")
    s.save()


# ============================================================ 04 PWM lines
def d04():
    s = Sch(16, 10.2, "Figure P4: Mega PWM and DIR lines (PWM 5 and 6, DIR 2 and 7): series resistor, clamp, optional buffer", "protection_04_pwm_lines")
    # Panel A
    s.text(0.4, 9.35, "A. Minimum: series R + pull-down (+ optional Schottky clamps). One line shown; repeat for pins 5, 2, 6, 7.", fs=9.5, bold=True, ha="left")
    ya = 7.1
    s.box(0.3, ya - 0.8, 1.9, 1.6, "Mega 2560\npin 5 (L PWM)\npin 2 (L DIR)\npin 6 (R PWM)\npin 7 (R DIR)\n20 kHz PWM, 5 V", fs=7.5)
    s.wire((2.2, ya), (3.2, ya))
    s.two("R", (3.2, ya), (4.8, ya), "R1..R4", "330 ohm", sub="RECOMMENDED")
    s.wire((4.8, ya), (7.0, ya)); s.dot(5.6, ya); s.dot(6.6, ya)
    # clamp to 5V
    s.wire((5.6, ya), (5.6, ya + 0.5))
    s.two("S", (5.6, ya + 0.5), (5.6, ya + 1.5), "D2..D5", "BAT85", side=1, sub="OPTIONAL", lab_off=0.5)
    s.wire((5.6, ya + 1.5), (5.6, ya + 1.8)); s.text(5.6, ya + 2.0, "Mega 5V", fs=8, bold=True)
    # pull down
    s.wire((6.6, ya), (6.6, ya - 0.4))
    s.two("R", (6.6, ya - 0.4), (6.6, ya - 1.7), "R5..R8", "10 k pull-down", side=1, sub="RECOMMENDED", lab_off=0.25)
    s.gnd(6.6, ya - 1.7)
    s.wire((7.0, ya), (8.6, ya))
    s.text(7.8, ya + 0.25, "cable, 0.4 to 1 m", fs=8)
    s.wire((8.6, ya), (10.2, ya))
    s.box(10.2, ya - 0.3, 2.4, 0.6, "MD20Amp PWM or DIR in", fs=8)
    s.text(13.3, ya, "1 input per pin (no fan-out)", fs=9, ha="left", bold=True)
    s.text(13.3, ya - 0.5, "(one MD20Amp per side)", fs=8, ha="left")
    # Panel B
    s.text(0.4, 4.7, "B. Optional: SN74HC244 buffer on 5V-LOG (use only if the bench waveform at the MD20Amp input is bad)", fs=9.5, bold=True, ha="left")
    yb = 2.6
    s.box(0.3, yb - 0.5, 1.5, 1.0, "Mega\npin 5/2/6/7", fs=8)
    s.wire((1.8, yb), (2.4, yb))
    s.two("R", (2.4, yb), (3.9, yb), "R1..R4", "330 ohm", sub="")
    s.wire((3.9, yb), (5.2, yb)); s.dot(4.4, yb)
    s.wire((4.4, yb), (4.4, yb - 0.3))
    s.two("R", (4.4, yb - 0.3), (4.4, yb - 1.4), "R5..R8", "10 k to GND", side=-1, lab_off=0.25)
    s.gnd(4.4, yb - 1.4)
    s.box(5.2, yb - 1.1, 2.2, 2.2, "U7\nSN74HC244N\n1A1..1A4 in\n1Y1..1Y4 out\n/1OE, /2OE to GND\nunused inputs to GND", fs=7.5)
    s.wire((7.4, yb), (9.6, yb))
    s.text(8.5, yb + 0.25, "to 1 MD20Amp input", fs=8)
    s.box(9.6, yb - 0.4, 2.6, 0.8, "MD20Amp PWM or DIR input", fs=8)
    s.text(6.3, yb + 1.9, "VCC = 5V-LOG, not the Mega 5V", fs=8, bold=True)
    s.wire((6.3, yb + 1.1), (6.3, yb + 1.6))
    s.two("C", (5.7, yb + 1.45), (5.7, yb + 1.45 - 0.0001), "", "") if False else None
    s.text(7.0, yb + 1.6, "pin 20 = VCC, pin 10 = GND; C22 100 nF between them at the chip (OPTIONAL with U7)", fs=7.5, ha="left")
    s.text(12.6, yb, "U7 OPTIONAL", fs=9, bold=True, ha="left")
    s.text(0.4, 0.45, "Load numbers: 1 input x about 0.5 mA (UNVERIFIED, MD20Amp input current not in repo) + R5 0.5 mA = 1 mA per pin, pin limit 20 mA (recommended): the buffer is NOT needed for DC load.\n"
                      "Edge check: C about 20 pF + 1 m x 50 pF = 70 pF (ASSUMED); tau = 330 ohm x 70 pF = 23 ns, 50 us PWM period: fine.", fs=8, ha="left", va="center")
    s.save()


# ============================================================ 05 battery sense
def d05():
    s = Sch(13, 7.8, "Figure P5: battery voltage sense into Mega A1 (divider ratio 4.0)", "protection_05_battery_sense")
    x = 3.4
    s.wire((1.0, 6.4), (3.4, 6.4), lw=2.4)
    s.text(1.0, 6.7, "BUS+ (BB1, after SW1)", fs=8.5, bold=True, ha="left")
    s.dot(x, 6.4)
    s.two("R", (x, 6.4), (x, 4.4), "R20", "30 k 1 %", side=-1, sub="in harness")
    s.dot(x, 4.4)
    s.two("R", (x, 4.4), (x, 2.4), "R21", "10 k 1 %", side=-1, sub="in harness")
    s.gnd(x, 2.4)
    s.text(x, 1.6, "Mega GND", fs=8, va="top")
    s.wire((x, 4.4), (5.0, 4.4)); s.dot(5.0, 4.4)
    s.two("C", (5.0, 4.4), (5.0, 2.9), "C20", "100 nF", side=1, sub="in harness", lab_off=0.5)
    s.gnd(5.0, 2.9)
    s.wire((5.0, 4.4), (7.0, 4.4)); s.dot(7.0, 4.4)
    s.two("S", (7.0, 4.4), (7.0, 5.9), "D10", "BAT85", side=-1, sub="RECOMMENDED", lab_off=0.45)
    s.wire((7.0, 5.9), (7.0, 6.4))
    s.text(7.0, 6.65, "Mega 5V pin (separate net, not BUS+)", fs=8, bold=True)
    s.wire((7.0, 4.4), (8.6, 4.4))
    s.box(8.6, 3.9, 2.3, 1.0, "Mega A1\n(ADC, Vref 5 V)", fs=8.5)
    s.text(6.0, 4.1, "node A1", fs=8)
    s.text(1.0, 4.4, "R20 and R21: ESSENTIAL", fs=7.5, bold=True, ha="left")
    s.box(0.3, 0.2, 12.4, 1.2, "", ls=":", lw=0.8)
    s.text(0.5, 1.25, "Numbers.  Ratio = (30 k + 10 k) / 10 k = 4.0.   14.6 V x 10/40 = 3.65 V (ok, below 5 V).   12.8 V -> 3.20 V.   10 V cut-off -> 2.50 V.\n"
                     "ADC step = 5 V / 1023 x 4 = 19.6 mV per count at the bus.   Source impedance = 30 k || 10 k = 7.5 k (AVR advice: 10 k or less; C20 supplies the sample charge).\n"
                     "Bus spike worst case (TVS clamp 25.2 V): node = 6.3 V, so D10 clamps it at about 5.3 V; clamp current = (25.2 - 5.3)/30 k - 5.3/10 k = 0.13 mA.\n"
                     "Divider drain: 14.6 V / 40 k = 0.37 mA.   R20 is a current limiter: a short at the node never loads the bus.", fs=7.8, ha="left", va="top")
    s.text(9.0, 2.6, "Set BATTERY_DIVIDER_RATIO in config.h\nto the MEASURED ratio (no code change here).", fs=8, ha="left")
    s.save()


# ============================================================ 06 E-stop (as harness)
def d06():
    s = Sch(16, 9.2, "Figure P6: E-stop as wired in the harness (hardware drive disable, no relay)", "protection_06_estop")
    y = 8.0
    s.wire((0.8, y), (2.4, y), lw=1.8)
    s.text(0.8, y + 0.3, "5V-LOG (logic buck, always on)", fs=8.5, bold=True, ha="left")
    s.two("SW", (2.4, y), (4.2, y), "SW2", "mushroom, COM to NC", sub="in harness")
    s.wire((4.2, y), (8.8, y), lw=1.8)
    s.dot(4.6, y); s.dot(7.2, y)
    s.text(6.0, y + 0.3, "EN-ESTOP  (TP1)", fs=9, bold=True)
    s.box(8.8, y - 0.6, 4.2, 1.2, "SLP of both MD20Amp\n(2 pins; the SLP pin is UNVERIFIED on this board)", fs=8.5)
    # R_PD
    s.wire((7.2, y), (7.2, 7.4))
    s.two("R", (7.2, 7.4), (7.2, 6.2), "R_PD", "10 k pull-down", side=-1, sub="in harness", lab_off=0.5)
    s.gnd(7.2, 6.2)
    # R_B and Q1
    s.wire((4.6, y), (4.6, 7.4))
    s.two("R", (4.6, 7.4), (4.6, 5.6), "R_B", "10 k", side=-1, sub="in harness", lab_off=0.5)
    s.wire((4.6, 5.6), (4.6, 4.4))
    b, c, e = s.npn(5.3, 4.4, "Q1", "2N2222 / BC547 class (ASSUMED)")
    s.wire(e, (e[0], 3.0)); s.gnd(e[0], 3.0)
    s.wire(c, (c[0], 5.3), (9.6, 5.3))
    s.box(9.6, 4.7, 2.6, 1.2, "Mega pin 30\nINPUT_PULLUP\nHIGH = E-stop", fs=8.5)
    s.text(8.6, 5.55, "TP2", fs=8.5, bold=True)
    s.text(12.5, 5.3, "internal pull-up\n20 to 50 k to 5 V", fs=8, ha="left")
    s.text(9.6, 6.9, "Does NOT cut battery power.\nDoes NOT brake (motors coast).\nOptional power cut: figure P6b.", fs=8.5, ha="left", bold=True)
    s.box(0.5, 0.4, 15.0, 1.9, "", ls=":", lw=0.8)
    s.text(0.7, 2.15, "Truth table. Limits are UNVERIFIED until the bench check (section 7 of the guide).", fs=8.5, bold=True, ha="left", va="top")
    s.text(0.7, 1.8, "State                          SW2      EN-ESTOP (TP1)        Q1    pin 30 (TP2)   drivers\n"
                     "Healthy                        closed   5 V                   on    LOW            drive enabled\n"
                     "Pressed / wire cut             open     below 0.8 V (check)   off   HIGH           outputs off, motors COAST\n"
                     "Logic buck dead                -        0 V                   off   HIGH           outputs off", fs=7.8, ha="left", va="top", family="monospace")
    s.save()


# ============================================================ 06b contactor option
def d06b():
    s = Sch(16, 8.4, "Figure P6b: OPTIONAL power-cut contactor on BUS+ driven by EN-ESTOP", "protection_06b_estop_contactor")
    y = 6.6
    s.text(0.6, y + 0.7, "BUS-SW node = after SW1, BEFORE K1. The logic buck (F8) and the R20 divider tap here.", fs=8.5, bold=True, ha="left")
    s.wire((0.6, y), (3.5, y), lw=2.4)
    s.text(0.6, y - 0.3, "from SW1", fs=8, ha="left", va="top")
    s.dot(1.8, y)
    s.dot(3.5, y); s.dot(4.9, y)
    s.wire((3.5, y), (4.9, y + 0.3), lw=2.0)
    s.wire((4.9, y), (6.2, y), lw=2.4)
    s.text(4.2, y - 0.35, "K1 contacts\n12 V, 80 A class automotive relay", fs=7.5, va="top")
    s.ax.add_patch(Rectangle((6.2, y - 0.5), 0.35, 1.0, fc="k", ec="k", zorder=4))
    s.text(6.75, y, "BB1 BUS+ bar\nto F2..F7", fs=8.5, ha="left", bold=True)
    # coil circuit
    s.wire((1.8, y), (1.8, 5.4))
    s.wire((1.8, 5.4), (4.6, 5.4)); s.dot(3.0, 5.4)
    s.two("COIL", (3.0, 5.4), (3.0, 3.8), "K1 coil", "12 V, 0.15 to 0.3 A", side=-1, lab_off=0.7)
    s.wire((3.0, 3.8), (4.6, 3.8)); s.dot(3.0, 3.8)
    s.two("D", (4.6, 3.8), (4.6, 5.4), "D11", "1N4007 / 1N5408", side=-1, lab_off=0.55, sub="RECOMMENDED")
    s.wire((3.0, 3.8), (3.0, 3.0))
    s.box(2.2, 1.7, 1.6, 1.3, "Q2 N-MOSFET\nIRLZ44N\n(logic level)", fs=7.5)
    s.text(2.95, 2.8, "D", fs=7.5, ha="right"); s.text(2.1, 2.1, "G", fs=7.5, ha="right"); s.text(3.1, 1.55, "S", fs=7.5, va="top")
    s.wire((3.0, 1.7), (3.0, 1.25)); s.gnd(3.0, 1.25)
    s.wire((2.2, 2.1), (0.6, 2.1))
    s.text(0.6, 2.35, "EN-ESTOP (from SW2, fig. P6)", fs=8, ha="left", va="bottom")
    s.text(0.6, 1.85, "R_PD of fig. P6 holds the gate low", fs=7.5, ha="left", va="top")
    s.box(7.0, 0.5, 8.7, 5.0, "", ls=":", lw=0.8)
    s.text(7.2, 5.35, "How it works and what to check", fs=9, bold=True, ha="left", va="top")
    s.text(7.2, 4.95,
           "1. SW2 closed: EN-ESTOP = 5 V, Q2 on, K1 pulled in, BB1 live.\n"
           "2. SW2 pressed, wire cut or logic buck dead: EN-ESTOP 0 V, Q2 off,\n"
           "    K1 drops, BB1 dead: drivers, motors and F2..F7 lose power.\n"
           "3. 5V-LOG, Mega, Pi, sensors stay on (buck input is BEFORE K1).\n"
           "4. D11 absorbs the coil kick when Q2 turns off (cathode to BUS-SW).\n"
           "5. Contacts close into C1 (2200 uF): inrush about 12.8 V / (wire + contact\n"
           "    resistance) = 100 A class for ms. Use a relay rated 80 A or more.\n"
           "    Contact life under this inrush is UNVERIFIED.\n"
           "6. 5 V gate drive fully turns on a logic-level part (VGS(th) 1 to 2 V).\n"
           "7. Meter: coil 12 V when healthy, 0 V when pressed; BB1 0 V when pressed.\n"
           "Rating: RECOMMENDED. It becomes ESSENTIAL if the rulebook demands a power cut.",
           fs=8, ha="left", va="top")
    s.save()


# ============================================================ 07 grounding
def d07():
    s = Sch(16, 10.0, "Figure P7: star ground and return paths", "protection_07_grounding")
    s.text(0.5, 9.25, "RULES  1. Every power return meets at GS1 and nowhere else.   2. ONE logic ground wire from the Mega GND to GS1 (option O-3 of the harness).\n"
                      "3. Motor current never flows in a signal wire.   4. NO second wire between the Pi battery and the motor battery (ground loop).",
           fs=8.5, ha="left", va="top")
    s.ax.add_patch(Rectangle((7.85, 5.2), 0.3, 3.5, fc="k", ec="k", zorder=4))
    s.text(8.0, 8.95, "GS1 star stud / BB2", fs=9, bold=True)
    s.text(8.0, 4.95, "next to battery minus", fs=8, va="top")
    # left
    s.box(0.5, 7.5, 3.2, 1.0, "BT1 minus\nP3 12 AWG", fs=8.5)
    s.wire((3.7, 8.0), (7.85, 8.0), lw=3.2); s.text(5.8, 8.25, "12 AWG, short", fs=8)
    s.box(0.5, 5.8, 3.2, 1.0, "C1 + D1 (fig. P2)\nbus surge parts", fs=8.5)
    s.wire((3.7, 6.3), (7.85, 6.3), lw=2.6); s.text(5.8, 6.55, "12 AWG, short", fs=8)
    s.box(0.5, 3.9, 3.2, 1.2, "Mega GND\n(ONE logic ground wire,\n18 AWG, dedicated)", fs=8.5)
    s.wire((3.7, 4.7), (8.0, 4.7), (8.0, 5.2), lw=1.4); s.text(5.8, 4.95, "thin, mA only", fs=8)
    s.box(0.5, 0.5, 4.2, 0.9, "Pi 5 + 4-cell shield\nown battery, own 0 V", fs=8.5)
    s.wire((2.1, 1.4), (2.1, 3.9), lw=1.4)
    s.text(2.3, 2.6, "USB cable U1 (ferrite): the ONLY\nground path from the Pi", fs=8, ha="left")
    # right
    s.box(10.5, 7.2, 5.0, 1.5, "2 x MD20Amp B-  (power GND)\n14 AWG, EQUAL length\nmotor return, up to 6 x 7.5 A\nnever through the logic harness", fs=8.5)
    s.wire((10.5, 7.95), (8.15, 7.95), lw=3.2)
    s.box(10.5, 5.6, 3.0, 1.0, "U8 buck 0 V\n(5V-LOG return)", fs=8.5)
    s.wire((10.5, 6.1), (8.15, 6.1), lw=1.8); s.text(9.3, 6.3, "16 AWG", fs=8)
    s.box(10.5, 3.6, 5.0, 1.0, "logic GND of the 2 MD20Amp (pinout UNVERIFIED)", fs=8, ls="--")
    s.wire((3.7, 4.1), (10.5, 4.1), ls="--"); s.text(6.5, 3.8, "harness logic ground (already in harness)", fs=8, va="top")
    s.wire((14.8, 4.6), (14.8, 7.2), ls="--")
    s.text(14.7, 5.05, "MD20Amp board: tie logic GND to B- ?\nCHECK WITH A METER", fs=8, ha="right", bold=True)
    s.text(0.5, 2.2, "", fs=8)
    s.text(8.0, 2.3, "Voltage drop check: 14 AWG = 8.3 mOhm/m;  0.8 m out and back x 7.5 A:\n8.3e-3 x 0.8 x 7.5 = 50 mV per B- lead (against a 5 V logic level: fine).\n"
                     "Circulating current check (3 B- leads differ by tens of mV): measure, do not assume.", fs=8, ha="left", va="top")
    s.save()


# ============================================================ 08 logic rails
def d08():
    s = Sch(16, 9.4, "Figure P8: logic rails. 5V-LOG (driver logic, if used) kept apart from the Mega USB 5 V", "protection_08_logic_rails")
    y = 7.4
    s.wire((0.6, y), (1.6, y), lw=2.2)
    s.text(0.6, y + 0.3, "BUS+ (before K1)", fs=8.5, bold=True, ha="left")
    s.two("F", (1.6, y), (3.0, y), "F8 2 A", "", sub="RECOMMENDED")
    s.wire((3.0, y), (3.6, y), lw=2.2)
    s.box(3.6, y - 0.8, 2.2, 1.6, "U8 buck\n12 V to 5.0 V\n(owned, reused)\nset 5.0 V first", fs=8)
    s.wire((5.8, y), (14.6, y), lw=2.0); s.dot(6.8, y)
    s.text(6.9, y + 0.3, "5V-LOG", fs=9.5, bold=True, ha="left")
    s.text(4.9, y - 1.2, "buck 0 V to GS1", fs=8, ha="left")
    s.wire((4.7, y - 0.8), (4.7, y - 1.6)); s.gnd(4.7, y - 1.6)
    s.dot(7.6, y)
    s.two("CP", (7.6, y), (7.6, y - 1.7), "C21", "100 uF 16 V", side=1, sub="RECOMMENDED", lab_off=0.3)
    s.gnd(7.6, y - 1.7)
    s.dot(10.4, y)
    s.two("C", (10.4, y), (10.4, y - 1.7), "C23", "100 nF", side=1, lab_off=0.3)
    s.gnd(10.4, y - 1.7)
    s.dot(13.6, y)
    s.wire((13.6, y), (13.6, 6.2))
    s.box(11.9, 4.9, 3.8, 1.3, "MD20Amp 5 V pin (use UNVERIFIED)\nSW2 COM (E-stop)\nU7 buffer (optional)", fs=8)
    s.wire((0.0, 4.4), (16.0, 4.4), ls="--", lw=1.0)
    s.text(8.0, 4.6, "NEVER JOIN these two rails. 5V-LOG and the Mega 5V pin are separate sources.", fs=9, bold=True)
    s.box(0.6, 0.6, 3.6, 1.4, "Pi 5\n4-cell shield, own pack\nno wire to the motor battery", fs=8)
    s.box(5.6, 0.6, 3.0, 1.4, "U9 USB isolator\nOPTIONAL (full speed)", fs=8, ls="--")
    s.box(10.0, 0.6, 3.0, 1.4, "Mega 2560\nUSB 5 V in", fs=8)
    s.wire((4.2, 1.3), (5.6, 1.3)); s.wire((8.6, 1.3), (10.0, 1.3))
    s.text(4.9, 1.55, "USB", fs=8); s.text(9.3, 1.55, "USB", fs=8)
    s.wire((11.5, 2.0), (11.5, 2.9), lw=1.8)
    s.text(11.7, 2.5, "5V-SENS (Mega 5V pin): sensors, level-shifter HV\n3V3 (Mega pin): BNO085, level-shifter LV", fs=8, ha="left")
    s.text(0.6, 3.7, "Pi island: shield model not stated (owner). The Mega takes about 0.1 A from the Pi USB;\n"
                     "the sensors take about 0.18 A (estimate) from the Mega 5 V pin (limit 0.5 A USB).", fs=8, ha="left", va="center")
    s.text(0.6, 2.8, "Why separate: the driver logic lines on the Pi USB path would load the Pi supply;\na short on one driver would pull the Pi down.", fs=8, ha="left", va="center")
    s.save()


# ============================================================ 09 sensors
def d09():
    s = Sch(16, 11.4, "Figure P9: sensor lines (UART, I2C, ultrasonic)", "protection_09_sensors")
    # A: MTF-02P
    s.text(0.4, 10.6, "A. MTF-02P on Serial1 (pin 19 RX1) through a level shifter", fs=9.5, bold=True, ha="left")
    s.box(0.4, 8.6, 2.6, 1.5, "MTF-02P\n5 V power (5V-SENS)\nTX 3.3 V (UNVERIFIED)\nRX not used", fs=8)
    s.wire((3.0, 9.4), (4.4, 9.4))
    s.box(4.4, 8.7, 2.6, 1.4, "U10 BSS138\nlevel shifter ch.1\nLV = 3V3   HV = 5V", fs=8)
    s.wire((7.0, 9.4), (8.4, 9.4))
    s.box(8.4, 8.8, 2.4, 1.2, "Mega pin 19\n(RX1)", fs=8)
    s.text(5.7, 8.45, "owned (2 boards), RECOMMENDED", fs=7.5, bold=True, va="top")
    s.text(11.2, 9.4, "Mega pin 18 (TX1) stays OPEN.\nWhy a shifter: AVR VIH = 0.6 x 5 V = 3.0 V\nvs 3.3 V logic: 0.3 V margin only.\n(3.3 V into a 5 V pin is not damaging.)", fs=8, ha="left")
    # B: BNO085
    s.text(0.4, 7.6, "B. BNO085 on I2C (pins 20 SDA, 21 SCL)", fs=9.5, bold=True, ha="left")
    s.box(0.4, 5.6, 2.8, 1.6, "Mega 2560\npin 20 SDA\npin 21 SCL\n5V pin, 3V3 pin", fs=8)
    s.wire((3.2, 6.9), (4.4, 6.9)); s.wire((3.2, 6.1), (4.4, 6.1))
    s.box(4.4, 5.7, 2.8, 1.5, "U10 BSS138\nch.2, ch.3 (SDA, SCL)\nHV 5V / LV 3V3\n10 k pull-ups each side", fs=7.5)
    s.wire((7.2, 6.9), (8.4, 6.9)); s.wire((7.2, 6.1), (8.4, 6.1))
    s.box(8.4, 5.7, 2.4, 1.5, "BNO085\nVIN = 3V3\n0x4A (0x4B alt)", fs=8)
    s.text(11.2, 6.5, "Why: the Arduino Wire library turns on the AVR internal pull-ups\nto 5 V on SDA and SCL. A 3.3 V-only board would see 5 V.\nESSENTIAL unless the breakout is documented 5 V tolerant.", fs=8, ha="left")
    # C: ultrasonic
    s.text(0.4, 4.5, "C. Ultrasonic x5 (HC-SR04 class, 5 V, ASSUMED). Echo goes to a 5 V Mega pin: no shifter.", fs=9.5, bold=True, ha="left")
    s.box(0.4, 2.0, 2.2, 1.9, "Mega\nTRIG 32 34 36 38 40\nECHO 33 35 37 39 41", fs=7.8)
    s.wire((2.6, 3.4), (5.0, 3.4)); s.text(3.2, 3.62, "TRIG", fs=8)
    s.wire((2.6, 2.5), (3.4, 2.5))
    s.two("R", (3.4, 2.5), (5.0, 2.5), "R23..R27", "1 k in series", side=-1, sub="OPTIONAL")
    s.wire((5.0, 2.5), (5.8, 2.5))
    s.wire((5.0, 3.4), (5.8, 3.4))
    s.box(5.8, 1.8, 2.6, 2.0, "Ultrasonic\nVCC  TRIG\nECHO  GND", fs=8)
    s.wire((8.4, 3.4), (9.4, 3.4)); s.text(9.5, 3.4, "VCC = 5V-SENS", fs=8, ha="left")
    s.text(9.5, 3.0, "+ C 100 uF at the 5V block", fs=8, ha="left")
    s.text(9.5, 2.2, "Pin numbers: Pi-tested config.h\n(32..41), applied 2026-12-15:\nsee PROTECTION_BOARD.md section 11.", fs=8, ha="left")
    s.text(0.4, 0.8, "If a sensor were 3.3 V only (HC-SR04P class): power it from 3V3, ECHO 3.3 V into the 5 V Mega pin is read as HIGH only above 3.0 V: scope it.\n"
                     "A 5 V echo into a 3.3 V-only part would need a divider (1 k / 2 k).", fs=8, ha="left", va="center")
    s.save()


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    for f in (d00, d01, d02, d03, d04, d05, d06, d06b, d07, d08, d09):
        f()
