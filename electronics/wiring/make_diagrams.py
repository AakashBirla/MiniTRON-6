#!/usr/bin/env python3
"""Draw the four wiring diagrams as SVG, PDF and PNG next to this file. Needs matplotlib.

Every drawing is checked before it is saved: texts must not overlap each other, leave their box or the
page, or be crossed by a wire, wires must not run through boxes, and crossing wires are counted.
"""

import sys
from itertools import combinations
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle

HERE = Path(__file__).resolve().parent
plt.rcParams.update({"font.family": "DejaVu Sans", "svg.fonttype": "none", "pdf.fonttype": 42, "svg.hashsalt": "mt6"})
INK, POWER, LOGIC, CAN, SPI, CTRL, GREY = "#1c2330", "#c0392b", "#b9770e", "#1e8449", "#6c3483", "#1f618d", "#7b8794"
FILL = {POWER: "#fdecea", LOGIC: "#fdf3e1", CAN: "#e8f6ee", SPI: "#f3ebf8", CTRL: "#e8f1f8", GREY: "#f2f4f6", INK: "#ffffff"}


class Sheet:
    def __init__(self, w, h, title):
        self.w, self.h = w, h
        self.fig = plt.figure(figsize=(w / 100, h / 100))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, w), self.ax.set_ylim(0, h), self.ax.axis("off")
        self.texts, self.wires, self.boxes, self.crossings_ok = [], [], [], 0
        self.text(20, h - 24, title, 12.5, weight="bold", ha="left")

    def text(self, x, y, s, size=8.5, color=INK, ha="center", va="center", weight="normal", box=None):
        t = self.ax.text(x, y, s, fontsize=size, color=color, ha=ha, va=va, weight=weight, linespacing=1.3, zorder=5)
        self.texts.append((t, box))
        return t

    def box(self, x, y, w, h, title, lines="", color=INK, size=8.5):
        """Lower left corner, size, bold title and normal text below it."""
        self.ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=5", fc=FILL[color], ec=color, lw=1.3, zorder=2))
        b = (x, y, x + w, y + h)
        self.boxes.append(b)
        n = lines.count("\n") + 1 if lines else 0
        nt = title.count("\n") + 1
        step = size * 1.3 / 72 * 100
        top = y + h / 2 + (n + nt) * step / 2
        self.text(x + w / 2, top - nt * step / 2, title, size, weight="bold", box=b)
        if lines:
            self.text(x + w / 2, top - nt * step - n * step / 2, lines, size, box=b)
        return b

    def wire(self, *pts, color=INK, lw=1.6, arrow=False, dash=False):
        xs, ys = zip(*pts)
        self.ax.plot(xs, ys, color=color, lw=lw, zorder=3, solid_capstyle="round", ls="--" if dash else "-")
        self.wires.append((pts, color))
        if arrow:
            (x0, y0), (x1, y1) = pts[-2:]
            d = max(abs(x1 - x0), abs(y1 - y0))
            ux, uy = (x1 - x0) / d, (y1 - y0) / d
            self.ax.add_patch(Polygon([(x1, y1), (x1 - 8 * ux - 3.6 * uy, y1 - 8 * uy - 3.6 * ux), (x1 - 8 * ux + 3.6 * uy, y1 - 8 * uy + 3.6 * ux)], color=color, zorder=4))

    def dot(self, x, y, color=INK):
        self.ax.add_patch(Circle((x, y), 3.4, color=color, zorder=4))

    # ---- schematic symbols, all on a vertical or horizontal line of length 40 centred at x, y
    def _line(self, pts, color=INK, lw=1.6):
        self.ax.plot(*zip(*pts), color=color, lw=lw, zorder=3, solid_capstyle="round")

    def part(self, kind, x, y, horizontal=False, color=INK, flip=False):
        s = -1 if flip else 1
        q = (lambda a, b: (x + s * a, y + b)) if horizontal else (lambda a, b: (x + b, y - s * a))   # a runs with the current
        L = lambda *p: self._line([q(*i) for i in p], color)
        if kind in ("r", "fuse"):
            L((-20, 0), (-13, 0)), L((13, 0), (20, 0))
            p = [q(-13, -6), q(13, -6), q(13, 6), q(-13, 6)]
            self.ax.add_patch(Polygon(p, fc="white", ec=color, lw=1.5, zorder=4))
            if kind == "fuse":
                self.ax.plot(*zip(q(-13, 0), q(13, 0)), color=color, lw=1.2, zorder=5)
        elif kind in ("d", "z"):
            L((-20, 0), (20, 0))
            self.ax.add_patch(Polygon([q(-8, -8), q(-8, 8), q(7, 0)], fc=color, ec=color, zorder=4))
            bar = [q(7, -8), q(7, 8)]
            if kind == "z":
                bar = [q(11, -9), q(7, -8), q(7, 8), q(3, 9)]
            self._line(bar, color, 2)
        elif kind == "c":
            L((-20, 0), (-3, 0)), L((3, 0), (20, 0)), self._line([q(-3, -10), q(-3, 10)], color, 2.2), self._line([q(3, -10), q(3, 10)], color, 2.2)
        elif kind == "coil":
            L((-20, 0), (-14, 0)), L((14, 0), (20, 0))
            self.ax.add_patch(Polygon([q(-14, -11), q(14, -11), q(14, 11), q(-14, 11)], fc="white", ec=color, lw=1.5, zorder=4))
            self.ax.plot(*zip(q(-14, -11), q(14, 11)), color=color, lw=1.2, zorder=5)
        elif kind == "nc":     # closed, opens when pressed
            L((-20, 0), (-12, 0)), L((12, 0), (20, 0)), L((-12, 0), (14, 6)), L((12, 0), (12, 7))
        elif kind == "no":
            L((-20, 0), (-12, 0)), L((12, 0), (20, 0)), L((-12, 0), (11, 11))

    def nmos(self, x, y, color=INK):
        """Drain at (x, y+22), source at (x, y-22), gate at (x-26, y)."""
        L = lambda *p, lw=1.6: self._line([(x + a, y + b) for a, b in p], color, lw)
        L((-26, 0), (-16, 0)), L((-16, -11), (-16, 11), lw=2.2), L((-11, -13), (-11, 13), lw=2.2)
        L((-11, 9), (0, 9), (0, 22)), L((-11, -9), (0, -9), (0, -22))
        self.ax.add_patch(Polygon([(x - 10, y - 9), (x - 3, y - 5.4), (x - 3, y - 12.6)], color=color, zorder=4))

    def npn(self, x, y, color=INK):
        """Collector at (x, y+22), emitter at (x, y-22), base at (x-26, y)."""
        L = lambda *p, lw=1.6: self._line([(x + a, y + b) for a, b in p], color, lw)
        L((-26, 0), (-12, 0)), L((-12, -12), (-12, 12), lw=2.6), L((-12, 5), (0, 14), (0, 22)), L((-12, -5), (0, -14), (0, -22))
        self.ax.add_patch(Polygon([(x - 1, y - 13.3), (x - 8.5, y - 12), (x - 4.6, y - 6.4)], color=color, zorder=4))

    def gnd(self, x, y):
        for k, w in enumerate((10, 6.5, 3)):
            self._line([(x - w, y - 4 * k), (x + w, y - 4 * k)], INK, 1.6)

    def opamp(self, x, y):
        """Comparator, output at (x+34, y), + input at (x-26, y+12), - input at (x-26, y-12)."""
        self.ax.add_patch(Polygon([(x - 26, y - 26), (x - 26, y + 26), (x + 34, y)], fc="white", ec=INK, lw=1.5, zorder=2))
        self.text(x - 17, y + 12, "+", 10), self.text(x - 17, y - 12, "\u2212", 10)

    # ---- checks
    def check(self, name):
        self.fig.canvas.draw()
        r, inv = self.fig.canvas.get_renderer(), self.ax.transData.inverted()
        bb = []
        for t, box in self.texts:
            e = t.get_window_extent(r)
            (x0, y0), (x1, y1) = inv.transform([(e.x0, e.y0), (e.x1, e.y1)])
            bb.append((x0, y0, x1, y1, t.get_text().replace("\n", " / ")[:45], box))
        bad = []
        for a in bb:
            if a[0] < 4 or a[1] < 4 or a[2] > self.w - 4 or a[3] > self.h - 4:
                bad.append(f"text leaves the page: {a[4]}")
            if a[5] and (a[0] < a[5][0] + 2 or a[1] < a[5][1] + 1 or a[2] > a[5][2] - 2 or a[3] > a[5][3] - 1):
                bad.append(f"text leaves its box: {a[4]}")
        for a, b in combinations(bb, 2):
            if a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3] and not (a[5] and a[5] == b[5]):
                bad.append(f"texts overlap: {a[4]} | {b[4]}")
        for a in bb:                                                      # free text over a box
            for b in self.boxes:
                if not a[5] and a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3] and not (a[0] > b[0] and a[2] < b[2] and a[1] > b[1] and a[3] < b[3]):
                    bad.append(f"text crosses a box edge: {a[4]}")
        segs = [(p, q, i) for i, (pts, _) in enumerate(self.wires) for p, q in zip(pts, pts[1:])]
        for p, q, i in segs:
            x0, x1, y0, y1 = min(p[0], q[0]), max(p[0], q[0]), min(p[1], q[1]), max(p[1], q[1])
            if x1 - x0 > 0.1 and y1 - y0 > 0.1:
                bad.append(f"wire is not horizontal or vertical: {p} {q}")
            for a in bb:
                if x0 < a[2] and x1 > a[0] and y0 < a[3] and y1 > a[1]:
                    bad.append(f"wire {p}-{q} runs through text: {a[4]}")
            for b in self.boxes:
                if x0 < b[2] - 1 and x1 > b[0] + 1 and y0 < b[3] - 1 and y1 > b[1] + 1:
                    bad.append(f"wire {p}-{q} runs through box {b}")
        cross = 0
        for (p, q, i), (s, t, j) in combinations(segs, 2):
            if i == j:
                continue
            for (a, b), (c, d) in (((p, q), (s, t)), ((s, t), (p, q))):
                if a[1] == b[1] and c[0] == d[0] and min(a[0], b[0]) < c[0] < max(a[0], b[0]) and min(c[1], d[1]) < a[1] < max(c[1], d[1]):
                    cross += 1
                    bad += [] if cross <= self.crossings_ok else [f"wires cross at {(c[0], a[1])}"]
        print(f"{name}: {len(bb)} texts, {len(self.wires)} wires, {cross} crossings, {len(bad)} problems")
        for b in bad:
            print("   ", b)
        return not bad

    def save(self, name):
        ok = self.check(name)
        for ext in ("svg", "pdf", "png"):
            meta = {"svg": {"Date": None}, "pdf": {"CreationDate": None}, "png": {}}[ext]
            self.fig.savefig(HERE / f"{name}.{ext}", dpi=180, metadata=meta)
        plt.close(self.fig)
        return ok


def power():
    s = Sheet(1100, 770, "1  Power: battery to boards")
    s.box(20, 555, 110, 80, "LiPo 4S", "1500 mAh 120C\n13.2 to 16.8 V", POWER)
    s.box(165, 575, 60, 40, "XT60", "", POWER)
    s.box(265, 565, 80, 60, "F1", "40 A blade", POWER)
    s.wire((130, 595), (165, 595), color=POWER, lw=3), s.wire((225, 595), (265, 595), color=POWER, lw=3)
    s.wire((345, 595), (395, 595), color=POWER, lw=3), s.dot(395, 595, POWER), s.wire((395, 595), (540, 595), color=POWER, lw=3)
    s.text(462, 607, "12 or 14 AWG", 8, GREY)
    s.box(540, 555, 130, 80, "K1 relay", "40 A mini ISO, 12 V\nmaster closes it\nafter precharge", POWER, 8)
    s.wire((670, 595), (760, 595), color=POWER, lw=3), s.text(715, 607, "12 or 14 AWG", 8, GREY)
    # stop and precharge branch
    s.wire((395, 595), (395, 690), (420, 690), color=CTRL)
    s.box(420, 668, 90, 44, "F8 + D4", "2 A, Schottky", CTRL)
    s.wire((510, 690), (545, 690), color=CTRL)
    s.box(545, 668, 120, 44, "S1 STOP button", "latching, NC, rear", CTRL)
    s.wire((605, 668), (605, 635), color=CTRL, arrow=True), s.text(612, 652, "coil supply", 8, CTRL, ha="left")
    s.wire((665, 690), (690, 690), color=CTRL)
    s.box(690, 662, 110, 56, "F10 + R1 + D1", "PTC, 3.9 \u03a9 10 W,\nprecharge", CTRL)
    s.wire((800, 690), (825, 690), (825, 640), (760, 640), color=CTRL), s.dot(760, 640, POWER)
    # motor bus
    s.wire((760, 640), (760, 110), color=POWER, lw=3), s.dot(760, 595, POWER)
    s.text(750, 520, "switched motor bus", 8.5, POWER, ha="right")
    rows = [("Left leg A", "MKS Mega, hip motor", 570, "F3 15 A"), ("Left leg B", "MKS Mega, knee motor", 500, "F4 15 A"), ("Right leg A", "MKS Mega, hip motor", 430, "F5 15 A"),
            ("Right leg B", "MKS Mega, knee motor", 360, "F6 15 A"), ("Wheels", "MKS V2.0 dual, two motors", 290, "F7 7.5 A")]
    for name, sub, y, f in rows:
        if y != 570:
            s.dot(760, y, POWER)
        s.wire((760, y), (795, y), color=POWER, lw=2)
        s.box(795, y - 16, 70, 32, f, "", POWER)
        s.wire((865, y), (900, y), color=POWER, lw=2)
        s.box(900, y - 27, 180, 54, name, sub, INK)
    s.dot(760, 570, POWER)
    s.dot(760, 205, POWER), s.wire((760, 205), (795, 205), color=POWER, lw=2)
    s.box(795, 178, 285, 54, "C1 C2 2 x 1000 \u00b5F 35 V, D6 SMCJ18A", "ripple and voltage spikes", POWER)
    s.wire((760, 110), (795, 110), color=POWER, lw=2)
    s.box(795, 83, 285, 54, "F9 3 A, brake chopper 1.95 \u03a9", "on at 18.6 V, off at 17.8 V", POWER)
    # logic branch
    s.wire((395, 595), (395, 500), color=LOGIC, lw=2)
    s.box(340, 460, 110, 40, "F2 3 A", "always on", LOGIC)
    s.wire((395, 460), (395, 420), color=LOGIC, lw=2)
    s.box(340, 365, 110, 55, "U1 buck", "MP1584EN\n5 V, 3 A", LOGIC)
    s.wire((450, 392), (540, 392), color=LOGIC, lw=2), s.text(495, 404, "5 V", 8.5, LOGIC)
    s.box(540, 330, 150, 125, "Master ESP32", "with IMU and CAN\nmeasures battery,\nbus and stop line", LOGIC)
    s.wire((615, 455), (615, 555), color=CTRL, arrow=True), s.text(607, 485, "IO25, Q1:\ncoil on", 8, CTRL, ha="right")
    s.wire((395, 365), (395, 265), (540, 265), color=LOGIC, lw=2)
    s.box(540, 243, 150, 44, "40 mm fan, 5 V", "", LOGIC)
    s.wire((615, 330), (615, 287), color=CTRL, arrow=True), s.text(623, 308, "IO26, Q3", 8, CTRL, ha="left")
    s.box(20, 55, 690, 160, "Notes",
          "Trunk 12 or 14 AWG, board feeds and leg phases 18 AWG or thicker, wheel phases 20 AWG. \nAll minus wires meet in one star point on the power board.\n"
          "Peak 58 A for 0.2 s (calculated): 144 % of F1 and at the 60 A momentary rating of the XT60.\n"
          "STOP opens the coil supply and the precharge path. The logic stays on. Unplug the battery to switch off.\n"
          "After every stop: release, clear, home, arm. Nothing moves by releasing the button alone.\n"
          "The leg boards have their reverse-polarity FET in the minus wire: never join their signal grounds.", GREY)
    s.box(20, 330, 250, 130, "Colours", "red: battery and motor power\nbrown: 5 V logic supply\nblue: stop, precharge, control", GREY)
    return s.save("1_power")


def communication():
    s = Sheet(1100, 740, "2  Communication: one CAN bus, one SPI bus per encoder")
    s.box(20, 505, 520, 185, "Frames on the bus (1 Mbit/s, 11-bit ID)",
          "0x010  stop or go, 20 Hz and at once on a change\n0x018  homing request\n0x020, 0x021  current commands left and right, 400 Hz\n"
          "0x101 to 0x106  angle, speed, current of each axis, 400 Hz\n0x040  master status, 10 Hz\n0x201 to 0x206  bus voltage, temperatures, faults, 10 Hz\nbus load 44 % with worst-case bit stuffing (calculated)", CAN)
    s.box(560, 505, 520, 185, "Rules",
          "Daisy chain in the order drawn, no branches longer than 100 mm.\n120 \u03a9 only at the two ends. Remove it from the four middle modules.\nMeasure 60 \u03a9 between CANH and CANL with power off.\n"
          "Each module takes 3.3 V and GND from its own board.\nOnly CANH and CANL run between boards, twisted.\nKeep encoder cables 20 mm away from motor phases.", GREY)
    cols = [("Master", "ESP32 DevKit V1\nTX IO17, RX IO16\nSDA IO21, SCL IO22", LOGIC), ("Left leg A", "MKS Mega, ID 1\nTX IO17, RX IO16\nIO26 IO27 open", INK), ("Left leg B", "MKS Mega, ID 2\nTX IO17, RX IO16\nIO26 to GND", INK),
            ("Right leg A", "MKS Mega, ID 3\nTX IO17, RX IO16\nIO27 to GND", INK), ("Right leg B", "MKS Mega, ID 4\nTX IO17, RX IO16\nIO26 IO27 to GND", INK), ("Wheels", "MKS V2.0, ID 5 and 6\nTX IO17, RX IO16", INK)]
    for i, (n, t, c) in enumerate(cols):
        x = 20 + 180 * i
        end = i in (0, 5)
        s.box(x, 400, 160, 56, "SN65HVD230", "120 \u03a9 fitted" if end else "120 \u03a9 removed", CAN)
        if i < 5:
            s.wire((x + 160, 440), (x + 180, 440), color=CAN, lw=2.4), s.wire((x + 160, 416), (x + 180, 416), color=CAN, lw=2.4)
        s.wire((x + 80, 400), (x + 80, 350), color=CAN), s.text(x + 88, 375, "TX, RX", 8, CAN, ha="left")
        s.box(x, 255, 160, 95, n, t, c)
        if 0 < i < 5:
            s.wire((x + 80, 255), (x + 80, 185), color=SPI), s.text(x + 88, 220, "SPI 4 MHz\nIO18 19 23 5", 8, SPI, ha="left")
            s.box(x, 125, 160, 60, "MT6816", "hip motor" if i % 2 else "knee motor", SPI)
    s.wire((100, 255), (100, 185), color=SPI), s.text(108, 220, "I2C 400 kHz", 8, SPI, ha="left")
    s.box(20, 125, 160, 60, "MPU-6050 class", "address 0x68", SPI)
    s.wire((954, 255), (954, 185), color=SPI), s.wire((1046, 255), (1046, 185), color=SPI)
    s.text(1000, 220, "two SPI\n1 MHz", 8, SPI)
    s.box(920, 125, 76, 60, "MT6816", "left wheel", SPI, 8), s.box(1004, 125, 76, 60, "MT6816", "right wheel", SPI, 8)
    s.box(20, 30, 1060, 70, "Time chain, 400 Hz", "IMU read 0.5 ms, filter and controller below 0.1 ms, two command frames 0.27 ms, six answers 0.8 ms: about 1.7 ms of the 2.5 ms period (calculated).\n"
          "A driver that hears no command for 25 ms switches its torque off.", GREY)
    return s.save("2_communication")


def actuator():
    s = Sheet(1100, 760, "3  One leg actuator: MKS ESP32 FOC Mega, motor, encoder, CAN")
    b = s.box(400, 90, 270, 590, "", "", INK)
    s.text(535, 385, "MKS ESP32\nFOC Mega\n\nshunts changed\nfrom R010 to\n1 m\u03a9 (1206)", 9.5, weight="bold", box=b)

    def pins(x, side, rows, color):
        for y, label in rows:
            s.ax.add_patch(Rectangle((x - 5, y - 5), 10, 10, fc="white", ec=color, lw=1.4, zorder=4))
            s.text(x + (12 if side == "l" else -12), y, label, 8, color, ha="left" if side == "l" else "right", box=b)

    # left: power
    pins(400, "l", [(640, "VIN +"), (605, "VIN \u2212")], POWER)
    s.box(30, 595, 150, 55, "Power board", "F3 to F6, 15 A each", POWER)
    s.wire((180, 640), (395, 640), color=POWER, lw=2.6), s.wire((180, 605), (395, 605), color=INK, lw=2.6)
    s.text(290, 651, "18 AWG red, soldered", 8, POWER), s.text(290, 594, "18 AWG black, soldered", 8, INK)
    # left: CAN on header H1
    s.text(412, 562, "header H1 (solder pins in)", 8, GREY, ha="left", box=b)
    pins(400, "l", [(535, "5   3.3 V"), (505, "3   GND"), (475, "7   IO17 TX"), (445, "9   IO16 RX")], CAN)
    can = s.box(140, 430, 130, 120, "SN65HVD230", "CAN module", CAN)
    for y, n in ((535, "3V3"), (505, "GND"), (475, "CTX"), (445, "CRX")):
        s.wire((270, y), (395, y), color=CAN), s.text(332, y + 9, n, 8, CAN)
    s.wire((140, 510), (30, 510), color=CAN, lw=2.2), s.wire((140, 470), (30, 470), color=CAN, lw=2.2)
    s.text(85, 520, "CANH", 8, CAN), s.text(85, 480, "CANL", 8, CAN), s.text(24, 455, "to the neighbours", 8, CAN, ha="left")
    # left: sensors on H1. 3.3 V rail through two 10k resistors
    pins(400, "l", [(395, "5   3.3 V"), (345, "2   IO34"), (285, "4   IO35"), (235, "1   GND")], LOGIC)
    s.wire((395, 395), (360, 395), color=LOGIC), s.wire((360, 395), (300, 395), color=LOGIC), s.dot(360, 395, LOGIC)
    s.part("r", 360, 370, color=LOGIC), s.wire((360, 395), (360, 390), color=LOGIC), s.wire((360, 350), (360, 345), color=LOGIC)
    s.wire((395, 345), (360, 345), color=LOGIC), s.wire((360, 345), (240, 345), color=LOGIC), s.dot(360, 345, LOGIC)
    s.part("r", 300, 315, color=LOGIC), s.wire((300, 395), (300, 335), color=LOGIC)
    s.wire((300, 295), (300, 285), color=LOGIC), s.wire((395, 285), (300, 285), color=LOGIC), s.wire((300, 285), (240, 285), color=LOGIC), s.dot(300, 285, LOGIC)
    s.crossings_ok = 1
    s.text(351, 370, "10k", 8, LOGIC, ha="right"), s.text(291, 315, "10k", 8, LOGIC, ha="right")
    s.box(90, 325, 150, 40, "NTC 10k, motor", "", LOGIC), s.box(90, 265, 150, 40, "NTC 10k, FETs", "", LOGIC)
    s.wire((90, 345), (60, 345), (60, 285), color=INK), s.wire((90, 285), (60, 285), color=INK), s.dot(60, 285), s.wire((60, 285), (60, 235), (395, 235), color=INK)
    # left: identity straps
    pins(400, "l", [(180, "8   IO26"), (145, "10  IO27")], CTRL)
    s.wire((395, 180), (300, 180), color=CTRL), s.wire((395, 145), (300, 145), color=CTRL)
    s.box(50, 110, 250, 95, "Identity jumpers to GND", "left A: none        left B: IO26\nright A: IO27     right B: both", CTRL)
    # right: motor
    pins(670, "r", [(640, "A"), (605, "B"), (570, "C")], POWER)
    s.box(870, 555, 200, 100, "5010 360KV motor", "7 pole pairs, 18 AWG\nany order of the wires:\nthe align command\nfinds the direction", POWER, 8)
    for y in (640, 605, 570):
        s.wire((675, y), (870, y), color=POWER, lw=2.6)
    s.text(772, 651, "phase A, measured", 8, POWER), s.text(772, 616, "phase B, measured", 8, POWER), s.text(772, 581, "phase C", 8, POWER)
    # right: encoder
    s.text(658, 520, "U6, 1.25 mm, 6 pins", 8, GREY, ha="right", box=b)
    names = [("6   3.3 V", "VCC and HVPP", INK), ("1   GND", "GND", INK), ("2   IO5", "CSN", SPI), ("3   IO18", "SCK", SPI), ("4   IO19", "MISO", SPI), ("5   IO23", "MOSI", SPI)]
    s.box(870, 285, 200, 230, "MT6816 module", "\n1.2 mm above a\n6 x 2.5 mm magnet that is\nmagnetised across its\ndiameter, on the rotor shaft\n\nHVPP must be at 3.3 V,\nor the chip is not in\nSPI mode", SPI, 8)
    for k, (p, n, c) in enumerate(names):
        y = 490 - 36 * k
        pins(670, "r", [(y, p)], c)
        s.wire((675, y), (870, y), color=c), s.text(772, y + 9, n, 8, c)
    s.box(720, 90, 350, 150, "Check before the first power-up",
          "Count the pins of U6 and H1 on your board, not on a photo.\nNo connection from board GND to battery minus\nother than the black VIN wire.\n"
          "Motor and encoder belong together after calibration.\nPhase wires short, twisted, away from the encoder.", GREY, 8)
    return s.save("3_leg_actuator")


def stop():
    s = Sheet(1100, 800, "4  Stop, precharge, relay and brake chopper (on the power board)")
    top = 680
    s.text(16, top, "BAT +", 9, POWER, ha="left", weight="bold")
    s.wire((68, top), (80, top), color=POWER, lw=3), s.part("fuse", 100, top, True, POWER), s.text(100, top - 18, "F1 40 A", 8)
    s.wire((120, top), (170, top), color=POWER, lw=3), s.dot(170, top, POWER), s.wire((170, top), (560, top), color=POWER, lw=3)
    s.part("no", 580, top, True, POWER), s.text(580, top + 24, "K1 contact, 40 A", 8), s.wire((600, top), (690, top), color=POWER, lw=3), s.dot(690, top, POWER)
    s.wire((690, top), (1040, top), color=POWER, lw=3, arrow=True), s.text(1035, top + 16, "BUS + to F3 ... F7", 9, POWER, ha="right", weight="bold")
    # logic
    s.wire((170, top), (170, 730), (190, 730), color=LOGIC), s.part("fuse", 210, 730, True, LOGIC), s.text(210, 746, "F2 3 A", 8), s.wire((230, 730), (250, 730), color=LOGIC)
    s.part("d", 270, 730, True, LOGIC), s.text(270, 748, "D7 1N5822", 8), s.wire((290, 730), (330, 730), color=LOGIC, arrow=True), s.text(338, 730, "5 V buck: master, fan (always on)", 8.5, LOGIC, ha="left")
    # stop line
    s.wire((170, top), (170, 660), color=CTRL), s.part("fuse", 170, 640, color=CTRL), s.text(182, 640, "F8 2 A", 8, ha="left")
    s.part("d", 170, 600, color=CTRL), s.text(184, 600, "D4 1N5822", 8, ha="left"), s.part("nc", 170, 560, color=CTRL), s.text(184, 560, "S1 STOP, latching,\nopens when pressed", 8, ha="left")
    s.wire((170, 540), (170, 510), color=CTRL), s.dot(170, 510, CTRL), s.wire((170, 510), (330, 510), color=CTRL), s.dot(330, 510, CTRL), s.wire((330, 510), (390, 510), color=CTRL)
    s.text(250, 520, "V_STOP", 8.5, CTRL, weight="bold")
    s.part("fuse", 410, 510, True, CTRL), s.text(410, 526, "F10 PTC 0.65 A", 8), s.wire((430, 510), (480, 510), color=CTRL)
    s.part("r", 500, 510, True, CTRL), s.text(500, 526, "R1 3.9 \u03a9 10 W", 8), s.wire((520, 510), (560, 510), color=CTRL)
    s.part("d", 580, 510, True, CTRL), s.text(580, 528, "D1 1N5822", 8), s.wire((600, 510), (690, 510), (690, top), color=CTRL)
    s.text(698, 560, "precharge", 8, CTRL, ha="left")
    # divider
    s.wire((170, 510), (170, 480), color=CTRL), s.part("r", 170, 460), s.text(158, 460, "R3 75k", 8, ha="right"), s.wire((170, 440), (170, 420)), s.dot(170, 420)
    s.wire((170, 420), (110, 420), arrow=True), s.text(104, 420, "IO34", 8.5, CTRL, ha="right"), s.wire((170, 420), (170, 400)), s.part("r", 170, 380), s.text(158, 380, "R4 10k", 8, ha="right"), s.wire((170, 360), (170, 345)), s.gnd(170, 345)
    s.wire((170, 420), (225, 420), (225, 400)), s.part("d", 225, 380, flip=True), s.text(238, 380, "D5 BAT85", 8, ha="left"), s.wire((225, 360), (225, 345)), s.gnd(225, 345)
    # coil
    s.wire((330, 510), (330, 490), color=CTRL), s.part("r", 330, 470), s.text(343, 470, "R2 22 \u03a9 2 W", 8, ha="left"), s.wire((330, 450), (330, 425)), s.dot(330, 425), s.wire((330, 425), (330, 390)), s.part("coil", 330, 370)
    s.text(343, 370, "K1 coil", 8, ha="left"), s.wire((330, 350), (330, 315)), s.dot(330, 315), s.wire((330, 315), (330, 292)), s.npn(330, 270), s.text(342, 270, "Q1 2N2222A", 8, ha="left"), s.wire((330, 248), (330, 225)), s.gnd(330, 225)
    s.wire((330, 425), (400, 425), (400, 410)), s.part("z", 400, 390), s.text(414, 390, "D3 1N4744A 15 V", 8, ha="left"), s.part("d", 400, 350, flip=True), s.text(414, 350, "D2 1N4007", 8, ha="left"), s.wire((400, 330), (400, 315), (330, 315))
    s.wire((304, 270), (262, 270)), s.dot(262, 270), s.wire((262, 270), (240, 270)), s.part("r", 220, 270, True), s.text(220, 286, "330 \u03a9", 8), s.wire((200, 270), (110, 270)), s.text(104, 270, "IO25", 8.5, CTRL, ha="right")
    s.wire((262, 270), (262, 260)), s.part("r", 262, 240), s.text(250, 238, "10k", 8, ha="right"), s.wire((262, 220), (262, 210)), s.gnd(262, 210)
    # bus capacitors
    s.dot(780, top, POWER), s.wire((780, top), (780, 660), color=POWER), s.part("c", 780, 640), s.text(796, 640, "C1 C2 2 x 1000 \u00b5F\n35 V, low ESR", 8, ha="left"), s.wire((780, 620), (780, 605)), s.gnd(780, 605)
    s.dot(930, top, POWER), s.wire((930, top), (930, 660), color=POWER), s.part("z", 930, 640, flip=True), s.text(946, 640, "D6 SMCJ18A", 8, ha="left"), s.wire((930, 620), (930, 605)), s.gnd(930, 605)
    # chopper
    s.dot(1040, top, POWER)
    s.wire((1040, top), (1040, 480), color=POWER, lw=2), s.part("fuse", 1040, 460, color=POWER), s.text(1026, 460, "F9 3 A", 8, ha="right"), s.wire((1040, 440), (1040, 420), color=POWER, lw=2), s.part("r", 1040, 400, color=POWER)
    s.text(1026, 400, "R5 1.95 \u03a9\n2 x 3.9 \u03a9 10 W", 8, ha="right"), s.wire((1040, 380), (1040, 332), color=POWER, lw=2), s.nmos(1040, 310), s.text(1050, 316, "Q2", 8, ha="left"), s.text(1026, 276, "IRFZ44N", 8, ha="right"), s.wire((1040, 288), (1040, 265)), s.gnd(1040, 265)
    s.text(620, 455, "BUS +", 8.5, POWER, weight="bold"), s.wire((620, 446), (620, 430), color=POWER), s.part("r", 620, 410), s.text(607, 410, "R6 100k", 8, ha="right"), s.wire((620, 390), (620, 322)), s.dot(620, 322), s.wire((620, 322), (620, 270)), s.part("r", 620, 250), s.text(607, 250, "R7 15k\n+ 680 \u03a9", 8, ha="right"), s.wire((620, 230), (620, 215)), s.gnd(620, 215)
    s.wire((620, 322), (724, 322)), s.opamp(750, 310), s.text(752, 310, "U2A", 8), s.wire((724, 298), (690, 298)), s.text(684, 298, "REF", 8.5, CTRL, ha="right")
    s.wire((784, 310), (860, 310)), s.dot(860, 310), s.wire((860, 310), (880, 310)), s.part("r", 900, 310, True), s.text(900, 294, "R9 100 \u03a9", 8), s.wire((920, 310), (1014, 310))
    s.wire((860, 310), (860, 370)), s.dot(860, 370), s.wire((860, 370), (860, 385)), s.part("r", 860, 405), s.text(872, 405, "R8 2.2k", 8, ha="left"), s.wire((860, 425), (860, 440)), s.text(860, 450, "+12 V", 8.5, LOGIC)
    s.wire((860, 370), (770, 370)), s.part("r", 750, 370, True), s.text(750, 386, "R10 1.5M", 8), s.wire((730, 370), (660, 370), (660, 322)), s.dot(660, 322)
    s.text(752, 268, "LM393", 8)
    # 12 V and reference
    s.text(470, 188, "BUS +", 8.5, POWER, weight="bold"), s.wire((470, 179), (470, 165), color=POWER), s.part("r", 470, 145), s.text(457, 145, "R11 330 \u03a9", 8, ha="right"), s.wire((470, 125), (470, 105)), s.dot(470, 105), s.wire((470, 105), (510, 105)), s.text(516, 105, "+12 V", 8.5, LOGIC, ha="left")
    s.wire((470, 105), (470, 90)), s.part("z", 470, 70, flip=True), s.text(457, 70, "Z1 12 V", 8, ha="right"), s.wire((470, 50), (470, 40)), s.gnd(470, 40)
    s.text(640, 165, "+12 V", 8.5, LOGIC), s.wire((640, 156), (640, 150)), s.part("r", 640, 130), s.text(627, 130, "R12 2.2k", 8, ha="right"), s.wire((640, 110), (640, 105)), s.dot(640, 105), s.wire((640, 105), (680, 105)), s.text(686, 105, "REF 2.495 V", 8.5, CTRL, ha="left")
    s.wire((640, 105), (640, 90)), s.part("z", 640, 70, flip=True), s.text(627, 70, "U3 TL431", 8, ha="right"), s.wire((640, 50), (640, 40)), s.gnd(640, 40)
    s.box(790, 30, 295, 190, "How it works",
          "Bus above 18.6 V: U2A opens, R8 turns Q2 on,\nR5 burns the braking energy. Off at 17.8 V.\n"
          "U2B has swapped inputs and pulls IO33 low\nwhile the brake is on.\n"
          "IO36 and IO39 measure BAT + and BUS +\nwith the same divider as R3, R4, D5.\n"
          "100 nF at every divider and at U2.\nMinus side: one star point, not drawn.", GREY, 8)
    s.box(20, 30, 330, 140, "Why the coil and precharge share S1",
          "Pressing STOP cuts both paths at once, in hardware.\nD1 stops the bus from feeding the coil backwards.\n"
          "D2 and D3 let the coil current die quickly,\nso the contact opens fast.\nD4 and D7 block a reversed battery.", GREY, 8)
    return s.save("4_stop_precharge_brake")


if __name__ == "__main__":
    results = [f() for f in (power, communication, actuator, stop)]
    sys.exit(0 if all(results) else 1)
