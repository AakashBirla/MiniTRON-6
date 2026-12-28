#!/usr/bin/env python3
"""Decode frames made by the C++ packing code with communication/minitron6.dbc and compare every value.

Needs g++ and the Python package cantools (pip install cantools).
"""

import subprocess
import sys
import tempfile
from pathlib import Path

import cantools

FW = Path(__file__).resolve().parents[1]
db = cantools.database.load_file(FW.parent / "communication/minitron6.dbc")
exe = Path(tempfile.mkdtemp()) / "dump"
subprocess.check_call(["g++", "-std=c++11", "-I", FW / "lib/mt6_common/src", FW / "test_host/dump_frames.cpp", "-o", exe])
bad, count, seen = 0, 0, set()
for line in subprocess.check_output([exe], text=True).splitlines():
    can_id, data, *pairs = line.split()
    msg = db.get_message_by_frame_id(int(can_id))
    got, want = msg.decode(bytes.fromhex(data), decode_choices=False), dict(p.split("=") for p in pairs)
    seen.add(msg.name)
    if set(got) != set(want) or msg.length != len(data) // 2:
        sys.exit(f"{msg.name}: signals or length differ: {set(got) ^ set(want)}")
    for k, v in want.items():
        scale = msg.get_signal_by_name(k).scale
        count += 1
        if abs(got[k] - float(v)) > 0.51 * abs(scale) + 1e-5:
            bad += 1
            print(f"{msg.name}.{k}: DBC says {got[k]}, C++ packed {v}")
missing = {m.name for m in db.messages} - seen
print(f"{len(seen)} of {len(db.messages)} messages, {count} signal values compared, {bad} differ" + (f", never sent: {missing}" if missing else ""))
sys.exit(1 if bad or missing else 0)
