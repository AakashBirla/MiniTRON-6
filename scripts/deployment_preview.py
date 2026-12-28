"""Offline, single-packet ONNX inference. No hardware transport, arming, or motor commands are sent.

The policy reads joint angles and rates and returns six normalized motor currents. The encoders sit on the
motors, so a driver must convert: hip = A, knee = B - A. See joints_from_motors().
"""

import argparse
import json
import math
from pathlib import Path
import numpy as np
from mt6lab.spec import ACTOR, JOINTS, LIMITS, MOTORS, NEUTRAL, PEAK, SPEED, STAND, STEP, TASKS


def joints_from_motors(values):
    """Motor angles or rates at the gearbox outputs (A, B, C per leg) to (hip, knee, wheel) per leg."""
    a = np.asarray(values, dtype=np.float32).copy()
    a[[1, 4]] -= a[[0, 3]]
    return a


def pack(sample, task):
    def array(field, length):
        a = np.asarray(sample[field], dtype=np.float32)
        if a.shape != (length,) or not np.isfinite(a).all():
            raise ValueError(field)
        return a

    c = array("command", 4).copy()
    c[2] = (c[2] - STAND) / 0.1
    c[3] /= 0.2
    t = float(sample["episode_time_s"])
    if not 0 <= t <= TASKS[task].seconds + STEP:
        raise ValueError("episode timestamp out of bounds")
    if not 0 <= sample["age_s"] <= 2 * STEP or not sample["homed"]:
        raise ValueError("Stale packet or unknown multi-turn zero")
    phase = math.tau * 1.35 * t
    g = array("gravity_unit", 3)
    if abs(float(np.linalg.norm(g)) - 1.0) > 0.10:
        raise ValueError("invalid gravity estimate")
    q = array("q_rad", 6)
    for index, kind in ((0, "hip"), (1, "knee"), (3, "hip"), (4, "knee")):
        lo, hi = LIMITS[kind]
        if not lo <= q[index] <= hi:
            raise ValueError(f"position {index} outside model")
    for hip in (0, 3):
        if not LIMITS["shin"][0] <= q[hip] + q[hip + 1] <= LIMITS["shin"][1]:
            raise ValueError("shin angle outside model")
    obs = np.concatenate(
        (
            array("gyro_rad_s", 3) / 5.0,
            g,
            (q - NEUTRAL)[[0, 1, 3, 4]],
            array("qd_rad_s", 6) / SPEED,
            array("previous", 6).clip(-1, 1),
            c,
            [math.sin(phase), math.cos(phase), t / TASKS[task].seconds],
        )
    )
    return obs.clip(-10, 10).astype(np.float32).reshape(1, ACTOR)


def example():
    return dict(
        homed=True,
        age_s=0.0,
        episode_time_s=0.0,
        gyro_rad_s=[0.0] * 3,
        gravity_unit=[0.0, 0.0, -1.0],
        q_rad=NEUTRAL,
        qd_rad_s=[0.0] * 6,
        previous=[0.0] * 6,
        command=[0.0, 0.0, STAND, 0.0],
    )


def run(directory, packet):
    import onnx
    from onnx.reference import ReferenceEvaluator

    meta = json.loads((directory / "mapping.json").read_text())
    for k, v in (
        ("joint_order", JOINTS),
        ("speed_scaling", SPEED),
        ("neutral_pose", NEUTRAL),
        ("rate_hz", 1.0 / STEP),
        ("output_peak_A", PEAK),
        ("action_order", MOTORS),
    ):
        if meta[k] != v:
            raise ValueError(f"Deployment mapping mismatch at {k}")
    model = onnx.load(directory / "policy.onnx")
    obs = pack(packet, meta["task"])
    output = ReferenceEvaluator(model).run(None, {model.graph.input[0].name: obs})[0]
    if output.shape != (1, 6) or not np.isfinite(output).all():
        raise ValueError("Invalid policy output")
    return {
        "offline_only": True,
        "trained_network": meta["trained"],
        "motor_order": MOTORS,
        "normalized_action": output[0].clip(-1.0, 1.0).tolist(),
        "motor_current_A": (output[0].clip(-1.0, 1.0) * PEAK).tolist(),
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--directory", type=Path, default=Path("exported"))
    p.add_argument("--packet", type=Path)
    p.add_argument("--example", action="store_true")
    args = p.parse_args()
    if args.example:
        print(json.dumps(example(), indent=2))
    else:
        sample = json.loads(args.packet.read_text()) if args.packet else example()
        print(json.dumps(run(args.directory, sample), indent=2))
