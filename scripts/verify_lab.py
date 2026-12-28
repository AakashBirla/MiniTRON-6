"""Run every non-training check in fresh processes and write validation/lab_checks.json and .md.

Unit tests, environment listing, model probes, all task rollouts with zero and random actions, an ONNX export
of an UNTRAINED network and a hand-written (not learned) balance controller. No policy is trained or loaded.
"""

import argparse
import hashlib
import json
import os
import platform
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from importlib.metadata import version
from pathlib import Path

from mt6lab.spec import ACTOR, CRITIC, RESEARCH, ROOT, TASKS, USD, ident

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--device", default="cpu")
parser.add_argument("--backend", default="ovphysx", choices=("ovphysx", "isaacsim"))
parser.add_argument("--steps", default=200, type=int, help="Steps per action regime")
parser.add_argument("--num_envs", default=64, type=int)
parser.add_argument("--jobs", default=2, type=int, help="Simulator processes at the same time")
parser.add_argument("--out", type=Path, default=ROOT / "validation/lab_checks.json")
args = parser.parse_args()


def execute(*command):
    start = time.time()
    result = subprocess.run(
        [sys.executable, *map(str, command)],
        env={**os.environ, "OMP_NUM_THREADS": "2", "PYTHONDONTWRITEBYTECODE": "1"},
        cwd=ROOT,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        errors="replace",
    )
    if result.returncode:
        raise RuntimeError(result.stdout[-3500:])
    return result.stdout, time.time() - start


def simulate(marker, *options):
    """One check_env.py process. Returns its JSON line, or the end of its output on failure."""
    command = ["scripts/check_env.py", "--device", args.device, "--backend", args.backend, *options]
    entry = dict(command=" ".join(["python", *map(str, command)]))
    try:
        text, seconds = execute(*command)
        line = next((s for s in text.splitlines() if s.startswith(marker + " ")), None)
        if line is None:
            raise RuntimeError("No result line in the output\n" + text[-3500:])
        entry.update(passed=True, wall_s=round(seconds, 1), result=json.loads(line[len(marker) + 1 :]))
    except Exception as exc:
        entry.update(passed=False, error=str(exc))
    print("finished" if entry["passed"] else "FAILED", entry["command"], flush=True)
    return entry


def sources():
    files = [USD, ROOT / "design.json", ROOT / "engineering/mass_properties/links.json"]
    return {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}


PACKAGES = ("isaaclab", "torch", "warp-lang", "rsl-rl-lib", "gymnasium", "ovphysx", "mujoco", "onnx", "numpy")
report = {
    "utc": datetime.now(timezone.utc).isoformat(),
    "note": "No reinforcement learning was run. Every network in this file is untrained.",
    "device": args.device,
    "backend": args.backend,
    "python": sys.version.split()[0],
    "platform": platform.platform(),
    "versions": {p: version(p) for p in PACKAGES},
    "sha256": sources(),
}


def save():
    args.out.write_text(json.dumps(report, indent=1) + "\n")


print("Unit tests", flush=True)
try:
    text, _ = execute("isaaclab/tests/test_drive.py")
    ran = int(re.search(r"Ran (\d+) tests", text)[1])
    report["unit_tests"] = dict(passed=True, ran=ran, names=re.findall(r"^(test_\w+) ", text, re.M))
except RuntimeError as exc:
    report["unit_tests"] = dict(passed=False, error=str(exc))
print("Environment listing", flush=True)
try:
    text, _ = execute("scripts/list_envs.py", "--validate")
    kept = [s for s in text.splitlines() if not s.startswith(("[INFO]", "Warp "))]
    report["listing"] = dict(passed=f"{len(TASKS)} registered tasks" in text, output=kept)
except RuntimeError as exc:
    report["listing"] = dict(passed=False, error=str(exc))
save()

shape = ["--num_envs", args.num_envs, "--steps", args.steps]
jobs = {("probes",): ("MT6_PROBE", "--probe", "--num_envs", 4)}
for task in TASKS:
    # Hardest settings where the level changes the terrain or the start state.
    level = ["--level", 1] if task in ("RoughTerrain", "Landing", "Recovery") else []
    extra = ["--probe_onnx"] if task == "Balance" else []
    jobs["tasks", task] = ("MT6_CHECK", "--task", ident(task), *shape, *level, *extra)
hold = ("MT6_BALANCE", "--balance", 20)
jobs["balance_controller", "nominal"] = (*hold, "--nominal", "--num_envs", 8)
jobs["balance_controller", "randomized, level 1 pushes"] = (*hold, "--level", 1, "--num_envs", 16)
jobs["balance_controller", "randomized, stage 5 pushes"] = (*hold, "--stage", 5, "--level", 1, "--num_envs", 16)
jobs["balance_controller", "randomized, level 1 pushes, 20 ms action delay"] = (
    (*hold, "--level", 1, "--num_envs", 16, "--action_delay", 2)
)
with ThreadPoolExecutor(args.jobs) as pool:
    pending = {key: pool.submit(simulate, *job) for key, job in jobs.items()}
    for key, future in pending.items():
        entry = future.result()
        if len(key) == 1:
            report[key[0]] = entry
        else:
            report.setdefault(key[0], {})[key[1]] = entry
        save()

probe_rows = {k: v for k, v in report["probes"].get("result", {}).items() if isinstance(v, dict)}
report["probes"]["passed"] = bool(probe_rows) and all(v["passed"] for v in probe_rows.values())
report["sources_unchanged_during_run"] = report["sha256"] == sources()
groups = {
    "unit tests": report["unit_tests"],
    "listing": report["listing"],
    "probes": report["probes"],
    **report["tasks"],
    **report["balance_controller"],
}
report["passed"] = all(e["passed"] for e in groups.values()) and report["sources_unchanged_during_run"]
save()


def word(flag):
    return "pass" if flag else "FAIL"


VALUES = {
    "identity": lambda r: (
        f"simulator {r['total_kg']:.4f} kg, CAD {r['cad_total_kg']:.4f} kg, largest link error"
        f" {r['max_error']['mass_kg']:.1e} kg, 6 joints and 7 bodies by name"
    ),
    "torque_passthrough": lambda r: (
        f"6 times the knee torque gives {r['speed_ratio_at_3x_against_half_effort']:.3f} times the speed,"
        " so the simulator does not clamp it"
    ),
    "pulses": lambda r: "; ".join(
        f"{k.replace('_', ' ')} {v['+']['motor_rad_s']:+.2f} / {v['-']['motor_rad_s']:+.2f} rad/s" for k, v in r.items()
    ),
    "forward_roll": lambda r: f"positive wheel current drives the axle forward, {r['wheel_axle_vx_m_s']:.2f} m/s",
    "spring": lambda r: (
        f"{r['torque_applied_Nm']:.4f} N m applied, {r['torque_expected_Nm']:.4f} expected. Knee opens"
        f" {r['with_spring_knee_change_rad']:.2f} rad in 50 ms, {r['without_spring_knee_change_rad']:.2f} without spring"
    ),
    "linkage": lambda r: (
        f"{r['coupled']['percent_of_travel']:.1f} % of travel away from the closed-loop MuJoCo linkage,"
        f" {r['without_coupling']['percent_of_travel']:.1f} % without the rotor coupling"
    ),
    "drops": lambda r: "; ".join(
        f"{1e3 * x['drop_m']:.0f} mm: {x['peak_body_weights_10ms']:.1f} body weights, knee"
        f" {x['max_knee_flexion_rad']:.2f} rad, other bodies {x['other_body_force_N']:.0f} N"
        for x in r
    ),
    "tyre": lambda r: f"sliding friction {r['dynamic_mu_measured']:.3f}, design {r['dynamic_mu_design']:.3f}",
    "inversion": lambda r: ", ".join(f"{k}: {v}" for k, v in r.items()),
    "scripted_jump": lambda r: (
        f"centre of mass rise {1e3 * min(r['peak']):.0f} to {1e3 * max(r['peak']):.0f} mm, flight"
        f" {max(r['air_time']):.2f} s, landing {max(r['impact']):.1f} body weights,"
        f" {r['still_upright_at_1_6_s']} of {len(r['peak'])} robots upright afterwards"
    ),
    "lean_recovery": lambda r: "start lean "
    + ", ".join(f"{k} rad {'recovers' if v['back'] and v['forward'] else 'falls'}" for k, v in r.items()),
}

lines = [
    "# Isaac Lab checks",
    "",
    f"{report['utc'][:16].replace('T', ' ')} UTC, backend {args.backend}, device {args.device}."
    f" Overall: **{word(report['passed'])}**.",
    "",
    "No reinforcement learning was run. Every network mentioned here is untrained, and the balance controller is",
    "hand-written. Generated by `scripts/verify_lab.py`. Raw data: `lab_checks.json`.",
    "",
    "Versions: " + ", ".join(f"{k} {v}" for k, v in report["versions"].items()) + f", Python {report['python']}.",
    "",
    f"- Unit tests: {word(report['unit_tests']['passed'])}, {report['unit_tests'].get('ran', 0)} tests.",
    f"- Environment listing with config validation: {word(report['listing']['passed'])}, {len(TASKS)} tasks.",
    "",
    "## Tasks",
    "",
    f"Each run checks finite values, observation shapes ({ACTOR} actor, {CRITIC} critic), 6 actions, motor current and",
    "torque limits, joint speed limits and joint stops. Falls are expected, because nothing controls the robot.",
    "Hip and knee may never pass their speed limit. The ground can spin a landing wheel faster than its motor turns,",
    "so those samples are counted and must stay below 0.1 %. The shin stop is a software spring: 99.9 % of all samples",
    "must lie within 0.10 rad of it, and the peak within 0.20 rad.",
    "",
    "| Task | Level | Robots | Steps zero + random | Falls zero / random | Peak joint speed, rad/s"
    " | Wheel samples above motor speed | Peak overrun of hip, knee, shin stop, rad | Shin overrun, 99.9 % of samples, rad"
    " | Result |",
    "|---|---|---|---|---|---|---|---|---|---|",
]
for task, e in report["tasks"].items():
    name = ident(task) + (" (simulation research)" if task in RESEARCH else "")
    if not e["passed"]:
        lines.append(f"| {name} | | | | | | | | | FAIL |")
        continue
    r = e["result"]
    z, a, n = r["zero"], r["random"], r["steps_per_regime"]
    over = ", ".join(
        f"{max(z['beyond_limit_rad'][k], a['beyond_limit_rad'][k]):.4f}" for k in ("hip", "knee", "shin")
    )
    speed = max(z["joint_speed_peak_rad_s"], a["joint_speed_peak_rad_s"])
    lines.append(
        f"| {name} | {r['level']:g} | {r['envs']} | {n} + {n} | {z['falls']} / {a['falls']}"
        f" | {speed:.1f} | {z['wheel_overspeed_samples'] + a['wheel_overspeed_samples']} of {2 * r['zero']['wheel_samples']}"
        f" | {over} | {max(z['shin_beyond_limit_p999_rad'], a['shin_beyond_limit_p999_rad']):.3f} | pass |"
    )
lines += ["", "## Model probes (nominal robot, no randomization)", "", "| Probe | Result | Values |", "|---|---|---|"]
for name, e in probe_rows.items():
    value = VALUES[name](e["result"]) if e["passed"] else str(e["result"])[:400]
    lines.append(f"| {name.replace('_', ' ')} | {word(e['passed'])} | {value} |")
lines += [
    "",
    "## Hand-written balance controller",
    "",
    "Wheel LQR plus a leg PD on the true simulator state, through the full drive model with its current limits.",
    "A row passes when the run completes. Read the standing count for the outcome.",
    "",
    "| Case | Standing after 20 s | Shortest time upright, s | Largest lean, rad | Largest drift, m"
    " | RMS current, left motor B / C, A |",
    "|---|---|---|---|---|---|",
]
for name, e in report["balance_controller"].items():
    if not e["passed"]:
        lines.append(f"| {name} | FAIL | | | | |")
        continue
    r, i = e["result"], e["result"]["rms_current_A"]
    lines.append(
        f"| {name} | {r['still_standing']} of {r['robots']} | {min(r['seconds_upright']):.1f} | {r['max_lean_rad']:.3f}"
        f" | {r['max_drift_m']:.2f} | {i['left_motor_B']:.2f} / {i['left_motor_C']:.2f} |"
    )
onnx = report["tasks"]["Balance"].get("result", {}).get("untrained_onnx_max_error")
if onnx is not None:
    lines += ["", f"ONNX export of an **untrained** actor: largest difference to torch {onnx:.1e} over 64 observations."]
for name, e in groups.items():
    if "error" in e:
        lines += ["", f"## Failure output: {name}", "", "```", e["error"][-1500:], "```"]
if not report["sources_unchanged_during_run"]:
    lines += ["", "design.json, the USD or the mass table changed during the run, so this report mixes revisions."]
lines += ["", "## Not tested", "", "Isaac Sim, the GPU pipeline, viewers, any training step, any trained policy.", ""]
args.out.with_suffix(".md").write_text("\n".join(lines))
print("Overall", word(report["passed"]), args.out.with_suffix(".md"))
sys.exit(not report["passed"])
