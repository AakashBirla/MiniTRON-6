#!/usr/bin/env python3
"""Cable lengths from the CAD layout. Writes harness.csv next to this file.

Coordinates are millimetres in the torso frame of CAD/parametric_source/mechanism.py: x forward, y left,
z up, origin on the hip axis. Lengths are calculated, not measured on a robot. Lay a string along the
real path before cutting.
"""

import csv
import json
from math import dist
from pathlib import Path

HERE = Path(__file__).resolve().parent
D = json.loads((HERE.parents[1] / "design.json").read_text())
G, LIM = D["geometry"], D["limits"]
KNEE_X = 1e3 * G["knee_motor_x"]
THIGH, SHANK = 1e3 * G["thigh"], 1e3 * G["shank"]

# From electronics() in mechanism.py, left side
POWER, MEGA_A, MEGA_B, DUAL = (-13, 30, 89), (29, 25.4, 78), (47, 25.4, 78), (65, 0, 78)
MASTER, IMU, STOP, FAN, BATTERY = (42, 26, 112), (24, 0, 112), (-40, 27, 107), (86, 0, 71), (-12, 0, 57)
CAN = [(28 + 24 * (i // 3), -15.2 - 12.4 * (i % 3), 110.4) for i in range(6)]
SLOT = (35, 43, 40)                       # opening in the deck
MOTOR_A, MOTOR_B = (0, 48, 22), (KNEE_X, 48, 22)   # upper rim of the two motors inside the side plate

CLAMP = 30.0                              # mm from the joint axis to the cable clamps on both sides
SPARE = 1.10                              # bends and tolerance
END = 45.0                                # mm for stripping, crimping and one repair


def path(*points):
    return sum(dist(a, b) for a, b in zip(points, points[1:]))


def loop(span):
    """Free length at a joint clamped at CLAMP on both sides: the arc over the full range plus 20 %."""
    return 1.2 * CLAMP * (span[1] - span[0])


def cut(length):
    return int(-(-(length * SPARE + END) // 10) * 10)      # rounded up to 10 mm


hip_loop, knee_loop = loop(LIM["hip"]), loop(LIM["knee"])
# Wheel cable: board, deck slot, hip axis, thigh channel, knee, shin channel, axle. The planes of thigh, shin and
# wheel lie at different y, so that offset is added.
sideways = 1e3 * (G["wheel_y"] - G["hip_y"])
wheel = path(DUAL, SLOT, (0, 61, 5)) + hip_loop + THIGH + knee_loop + SHANK + sideways

ROWS = [
    # name, quantity, wire, length mm, reason
    ("Battery XT60 to power board, + and -", 1, "12 or 14 AWG silicone", cut(path(BATTERY, POWER) + 20), "58 A pulse, 40 A fuse"),
    ("Power board to leg board A, + and -", 2, "18 AWG silicone or thicker", cut(path(POWER, (10, 28, 95), MEGA_A)), "14 A pulse each, soldered at the board"),
    ("Power board to leg board B, + and -", 2, "18 AWG silicone or thicker", cut(path(POWER, (10, 28, 95), MEGA_B)), "as above"),
    ("Power board to wheel board, + and -", 1, "18 AWG silicone", cut(path(POWER, (10, 10, 95), DUAL)), "10 A short time for both wheels"),
    ("Leg board A to hip motor, 3 phases", 2, "18 AWG silicone or thicker", cut(path(MEGA_A, SLOT, MOTOR_A)), "12.2 A rms for 0.3 s, no moving joint"),
    ("Leg board B to knee motor, 3 phases", 2, "18 AWG silicone or thicker", cut(path(MEGA_B, SLOT, MOTOR_B)), "as above"),
    ("Leg board A to hip encoder, 6 cores", 2, "26 AWG", cut(path(MEGA_A, SLOT, MOTOR_A)), "SPI at 4 MHz, keep 20 mm away from the phases"),
    ("Leg board B to knee encoder, 6 cores", 2, "26 AWG", cut(path(MEGA_B, SLOT, MOTOR_B)), "as above"),
    ("Wheel board to wheel motor, 3 phases", 2, "20 AWG extra flexible silicone", cut(wheel), "3.9 A rms, crosses hip and knee"),
    ("Wheel board to wheel encoder, 6 cores", 2, "28 AWG extra flexible, twisted", cut(wheel), "SPI at 1 MHz, crosses hip and knee"),
    ("CAN chain on the top tray, twisted pair", 5, "26 AWG twisted", cut(max(dist(a, b) for a, b in zip(CAN, CAN[1:]))), "CANH and CANL only, no ground wire"),
    ("Board to its CAN module, 4 cores", 5, "26 AWG", cut(max(path(b, (b[0], b[1], 100), c) for b, c in zip((MEGA_A, MEGA_B, DUAL), (CAN[2], CAN[5], CAN[3])))), "3.3 V, GND, TX, RX"),
    ("Master to IMU, 4 cores", 1, "26 AWG twisted", cut(dist(MASTER, IMU)), "I2C at 400 kHz, as short as possible"),
    ("Power board to stop button, 2 cores", 1, "20 AWG", cut(path(POWER, (-30, 27, 100), STOP)), "3.8 A precharge pulse and relay coil"),
    ("Power board to master, 8 cores", 1, "26 AWG, 5 V and GND 22 AWG", cut(path(POWER, (0, 30, 105), MASTER)), "5 V, GND, 3 sense lines, relay, fan, chopper"),
    ("Power board to fan, 2 cores", 1, "26 AWG", cut(path(POWER, (20, 0, 95), FAN)), "0.2 A"),
]

if __name__ == "__main__":
    print(f"hip loop {hip_loop:.0f} mm for {LIM['hip'][1] - LIM['hip'][0]:.2f} rad, knee loop {knee_loop:.0f} mm for {LIM['knee'][1] - LIM['knee'][0]:.2f} rad, clamps {CLAMP:.0f} mm from the axes")
    with open(HERE / "harness.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cable", "quantity", "wire", "cut_length_mm", "note"])
        for r in ROWS:
            w.writerow(r)
            print(f"| {r[0]} | {r[1]} | {r[2]} | {r[3]} | {r[4]} |")
