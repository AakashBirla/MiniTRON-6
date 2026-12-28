#!/usr/bin/env python3
"""Compare lib/mt6_common/src/mt6_design.h with design.json. Exit code 1 when they differ.

DESIGN_CRC covers the values a trained policy depends on. When one of them changes, an old policy is
refused by the master until it has been exported again.
"""

import json
import re
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
HEADER = Path(__file__).resolve().parents[1] / "lib/mt6_common/src/mt6_design.h"


def expected(d):
    m, g, b, w = d["motor"], d["geometry"], d["battery"], d["drive"]["wheel"]
    lim, pose, s = d["limits"], d["poses"], d["knee_spring"]
    return {
        "RATIO": d["drive"]["hip"]["ratio"], "KT_DC": m["kt"], "EFFICIENCY": d["drive"]["hip"]["efficiency"],
        "WINDING_OHM": m["resistance"], "POLE_PAIRS": m["pole_pairs"], "LEG_PEAK_DC": m["peak_A"],
        "LEG_CONT_DC": m["continuous_A"], "PEAK_SECONDS": m["peak_s"], "WHEEL_PEAK_DC": w["peak_A"],
        "WHEEL_CONT_DC": min(w["peak_A"], m["continuous_A"]), "MOTOR_K_PER_W": m["thermal_K_per_W"],
        "MOTOR_J_PER_K": m["thermal_capacity_J_per_K"], "HIP_MIN": lim["hip"][0], "HIP_MAX": lim["hip"][1],
        "KNEE_MIN": lim["knee"][0], "KNEE_MAX": lim["knee"][1], "SHIN_MIN": lim["shin"][0], "SHIN_MAX": lim["shin"][1],
        "STAND_HIP": pose["stand"][0], "STAND_KNEE": pose["stand"][1], "CROUCH_HIP": pose["crouch"][0],
        "CROUCH_KNEE": pose["crouch"][1], "THIGH": g["thigh"], "SHANK": g["shank"], "WHEEL_RADIUS": g["wheel_radius"],
        "TRACK": 2 * g["wheel_y"], "LEG_SPEED": d["drive"]["hip"]["speed"], "WHEEL_SPEED": w["speed"],
        "PACK_MIN_V": b["min_V"], "PACK_MAX_V": b["max_V"], "PACK_OHM": b["resistance"], "SPRING_PRELOAD": s["preload_N"],
        "SPRING_RATE": s["rate_N_m"], "SPRING_FREE_DEG": s["free_knee_deg"],
        "SPRING_ANCHOR_X": s["anchor_x"], "SPRING_ANCHOR_Z": s["anchor_z"], "SPRING_LEVER": s["lever_radius"],
        "SPRING_LEVER_DEG": g["knee_square_deg"],
    }  # fmt: skip


def crc(want):
    return zlib.crc32(";".join(f"{k}={float(want[k]):.6g}" for k in sorted(want)).encode())


def main():
    want = expected(json.loads((ROOT / "design.json").read_text()))
    text = HEADER.read_text()
    have = {k: float(v) for k, v in re.findall(r"\b([A-Z][A-Z_]+) = (-?[\d.]+)f?\b", text)}
    bad = [f"{k}: header {have.get(k)}, design.json {v}" for k, v in want.items() if k not in have or abs(have[k] - v) > 1e-6]
    found = re.search(r"DESIGN_CRC = 0x([0-9A-F]{8})", text)
    if not found or int(found[1], 16) != crc(want):
        bad.append(f"DESIGN_CRC must be 0x{crc(want):08X}")
    print("\n".join(bad) if bad else f"mt6_design.h matches design.json ({len(want)} values, CRC 0x{crc(want):08X})")
    return bool(bad)


if __name__ == "__main__":
    sys.exit(main())
