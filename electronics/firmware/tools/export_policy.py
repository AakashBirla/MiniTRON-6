#!/usr/bin/env python3
"""Write a trained policy into the master firmware (src/master/policy_weights.h).

    python tools/export_policy.py exported/policy.onnx          mapping.json is read from the same folder
    python tools/export_policy.py weights.npz                   arrays w0 b0 w1 b1 ... , w = outputs x inputs

The network must be a plain MLP with 29 inputs, 6 outputs and ELU between the layers. The script runs the
result through the C++ code of the firmware and compares it with the original before it writes the file.
Needs numpy and g++, for .onnx also the package onnx.
"""

import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

import check_design

FW = Path(__file__).resolve().parents[1]
ORDER = [f"{s}_motor_{m}" for s in ("left", "right") for m in "ABC"]


def from_onnx(path):
    import onnx
    from onnx import numpy_helper

    graph = onnx.load(path).graph
    const = {i.name: numpy_helper.to_array(i) for i in graph.initializer}
    layers, last = [], graph.input[0].name
    for node in graph.node:
        if node.input[0] != last:
            sys.exit(f"{node.op_type} breaks the chain: only a plain MLP is supported")
        if node.op_type == "Gemm":
            a = {x.name: onnx.helper.get_attribute_value(x) for x in node.attribute}
            if a.get("alpha", 1) != 1 or a.get("beta", 1) != 1 or a.get("transA", 0):
                sys.exit("unexpected Gemm attributes")
            w = const[node.input[1]]
            layers.append((w if a.get("transB", 0) else w.T, const[node.input[2]]))
        elif node.op_type == "Elu":
            if any(onnx.helper.get_attribute_value(x) != 1 for x in node.attribute if x.name == "alpha"):
                sys.exit("ELU alpha must be 1")
        elif node.op_type != "Identity":
            sys.exit(f"operation {node.op_type} is not supported")
        last = node.output[0]
    return layers


def header(layers, crc, seconds, source):
    size = [layers[0][0].shape[1]] + [w.shape[0] for w, _ in layers]
    out = [f"// Written by tools/export_policy.py from {source}. {'-'.join(map(str, size))}, ELU.", "#pragma once", '#include "mt6_policy.h"', "namespace mt6 {"]
    for i, (w, b) in enumerate(layers):
        for name, x in (("W", w), ("B", b)):
            text = [f"{v:.8e}f" for v in np.asarray(x, np.float32).ravel()]
            rows = ",\n".join(",".join(text[k : k + 8]) for k in range(0, len(text), 8))
            out.append(f"static const float P{name}{i}[] = {{\n{rows}}};")
    pick = lambda n: ", ".join(f"P{n}{i}" for i in range(len(layers)))
    out.append(f"static const PolicyNet POLICY = {{{len(layers)}, {{{', '.join(map(str, size))}}}, {{{pick('W')}}}, {{{pick('B')}}}, 0x{crc:08X}, {seconds:.1f}f}};\n}}")
    return "\n".join(out) + "\n"


def verify(text, layers):
    """Largest difference between the firmware code and numpy over 200 random inputs."""
    tmp = Path(tempfile.mkdtemp())
    (tmp / "policy_weights.h").write_text(text)
    (tmp / "run.cpp").write_text(
        '#include <cstdio>\n#include "policy_weights.h"\nint main(){float o[29],a[6];while(fread(o,4,29,stdin)==29){mt6::POLICY.run(o,a);fwrite(a,4,6,stdout);}return !mt6::POLICY.valid();}'
    )
    subprocess.check_call(["g++", "-std=c++11", "-O2", "-I", FW / "lib/mt6_common/src", tmp / "run.cpp", "-o", tmp / "run"])
    x = np.random.default_rng(0).uniform(-3, 3, (200, 29)).astype(np.float32)
    got = np.frombuffer(subprocess.run([tmp / "run"], input=x.tobytes(), stdout=subprocess.PIPE, check=True).stdout, np.float32).reshape(200, 6)
    y = x.astype(float)
    for i, (w, b) in enumerate(layers):
        y = y @ w.T + b
        if i < len(layers) - 1:
            y = np.where(y > 0, y, np.expm1(np.minimum(y, 0)))
    return np.abs(np.clip(y, -1, 1) - got).max()


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("source", type=Path)
    p.add_argument("--output", type=Path, default=FW / "src/master/policy_weights.h")
    p.add_argument("--episode_s", type=float, default=8.0, help="episode length of the training task, 8 for Balance")
    p.add_argument("--allow_untrained", action="store_true", help="only to measure size and speed")
    a = p.parse_args()
    if a.source.suffix == ".npz":
        z = np.load(a.source)
        layers = [(z[f"w{i}"], z[f"b{i}"]) for i in range(len(z.files) // 2)]
    else:
        layers = from_onnx(a.source)
        m = json.loads((a.source.parent / "mapping.json").read_text())
        if m["action_order"] != ORDER or m["input_shape"] != [1, 29] or m["rate_hz"] != 100 or m["learned_normalization"]:
            sys.exit("mapping.json does not match the firmware: action order, inputs, 100 Hz or normalisation")
        if m["simulation_research_only"]:
            sys.exit(f"{m['task']} is marked simulation research only and does not go on the robot")
        if not m["trained"] and not a.allow_untrained:
            sys.exit("this network was never trained")
    size = [layers[0][0].shape[1]] + [w.shape[0] for w, _ in layers]
    if size[0] != 29 or size[-1] != 6 or max(size) > 128 or len(layers) > 5 or any(w.shape[1] != n for (w, _), n in zip(layers, size)):
        sys.exit(f"network {size} does not fit the firmware")
    crc = check_design.crc(check_design.expected(json.loads((check_design.ROOT / "design.json").read_text())))
    text = header(layers, crc, a.episode_s, a.source.name)
    error = verify(text, layers)
    if error > 1e-4:
        sys.exit(f"C++ result differs by {error:.1e}")
    a.output.write_text(text)
    macs = sum(w.size for w, _ in layers)
    print(f"{'-'.join(map(str, size))}: {macs} multiply-adds, {4 * (macs + sum(size[1:])) / 1024:.0f} kB, C++ against numpy {error:.1e}, written to {a.output}")


if __name__ == "__main__":
    main()
