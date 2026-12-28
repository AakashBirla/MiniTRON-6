#!/usr/bin/env python3
"""Bus load, control latency and policy run time of MiniTRON-6. Calculated values only, nothing measured.

Run: python3 communication/timing.py    The output is also written to timing_output.txt
"""

from pathlib import Path

TICK, LOG = 2.5, []


def say(s=""):
    print(s)
    LOG.append(s)


def bits(n, stuffed=True):
    """Standard CAN data frame with n bytes including the 3-bit gap. Up to (34 + 8n - 1) / 4 stuff bits."""
    return 44 + 8 * n + 3 + ((34 + 8 * n - 1) // 4 if stuffed else 0)


say("== CAN bus load at 1 Mbit/s ==")
table = [("Safety", 1, 2, 20), ("Command left and right", 2, 8, 400), ("Feedback, 6 axes", 6, 8, 400), ("Health, 6 axes", 6, 8, 10), ("MasterStatus", 1, 8, 10)]
total = [0, 0]
for name, n, size, rate in table:
    load = [n * rate * bits(size, s) / 1e4 for s in (False, True)]
    total = [a + b for a, b in zip(total, load)]
    say(f"{name:24s} {n} x {size} byte at {rate:3d} Hz: {load[0]:5.2f} % without stuffing, {load[1]:5.2f} % worst case")
say(f"{'sum':24s} {total[0]:.1f} % to {total[1]:.1f} %")
burst = 8 * bits(8) / 1000
say(f"one tick: 2 commands + 6 answers = {burst:.2f} ms of {TICK} ms, plus one slow burst of 7 frames {7 * bits(8) / 1000:.2f} ms every 100 ms: still inside the tick")
say(f"a stop frame waits at most for the frame that is on the wire: {bits(8) / 1000:.3f} + {bits(2) / 1000:.3f} ms")

say("\n== From body movement to motor torque ==")
i2c = (9 * 3 + 9 * 14 + 4) / 400
chain = [("gyro low-pass filter, setting 1 (register map: 1.9 ms)", 1.9, 1.9), ("age of the 1 kHz sample", 0.0, 1.0), (f"I2C burst of 14 bytes at 400 kHz, {i2c:.2f} ms on the wire", i2c, i2c + 0.15),
         ("filter and balance controller", 0.03, 0.10), ("two command frames", 2 * bits(8, False) / 1000, 2 * bits(8) / 1000 + bits(8) / 1000), ("driver: CAN task and FOC loop", 0.05, 0.4), ("current loop, 300 Hz bandwidth goal", 0.5, 1.0)]
for n, a, b in chain:
    say(f"{n:62s} {a:5.2f} to {b:5.2f} ms")
lo, hi = sum(c[1] for c in chain), sum(c[2] for c in chain)
say(f"{'sum':62s} {lo:5.2f} to {hi:5.2f} ms, then the command is held for one tick of {TICK} ms")
say("joint angles and speeds come from the answer to the previous command, so they are about 1.5 to 2.5 ms old")

say("\n== Neural network on the 240 MHz ESP32, 100 Hz ==")
say("cycles per multiply-add from the esp-dsp benchmark, 256-point float dot product: 5.1 for plain C at -O2, 16 at -Os")
for size in ([29, 64, 64, 6], [29, 128, 96, 64, 6]):
    macs = sum(a * b for a, b in zip(size, size[1:]))
    hidden = sum(size[1:-1])
    t = [(macs * c + hidden * e) / 240e3 for c, e in ((5.1, 60), (16, 250))]        # e: cycles for one expf, estimate
    say(f"{'-'.join(map(str, size)):18s} {macs:6d} multiply-adds, {2 * macs / 1e4:.2f} Mflop/s, {4 * (macs + sum(size[1:])) / 1024:5.1f} kB of RAM, estimated {t[0]:.2f} to {t[1]:.2f} ms")
say("budget inside a tick after IMU and filter: about 1.6 ms. The firmware is built with -O2, keeps the weights in RAM and reports the measured time")

(Path(__file__).resolve().parent / "timing_output.txt").write_text("\n".join(LOG) + "\n")
