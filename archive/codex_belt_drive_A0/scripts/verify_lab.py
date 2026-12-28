"""Run independent, non-training manager smoke tests using fresh PhysX contexts."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from datetime import datetime, timezone
from importlib.metadata import version

from mt6lab.spec import ROOT, TASKS, USD, ident

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--device", default="cpu")
parser.add_argument("--backend", default="ovphysx", choices=("ovphysx", "isaacsim"))
parser.add_argument("--steps", default=64, type=int)
parser.add_argument("--num_envs", default=4, type=int)
parser.add_argument("--out", type=Path, default=Path("lab_checks.json"))
args = parser.parse_args()


def execute(script, *params):
    result = subprocess.run(
        [sys.executable, str(ROOT / "scripts" / script), *params],
        env={**os.environ, "OMP_NUM_THREADS": "2"},
        cwd=ROOT,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        errors="replace",
    )
    if result.returncode:
        raise RuntimeError(result.stdout[-3500:])
    return result.stdout


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


report = {
    "utc": datetime.now(timezone.utc).isoformat(),
    "python": sys.version.split()[0],
    "isaaclab_release": "v3.0.0",
    "versions": {p: version(p) for p in ("torch", "warp-lang", "rsl-rl-lib", "gymnasium", args.backend)},
    "sha256": {p.name: digest(p) for p in [USD, ROOT / "design.json"]},
    "registered": execute("list_envs.py", "--validate").splitlines()[-1],
    "runs": {},
}
for task in TASKS:
    print(f"Checking {task}", flush=True)
    extra = ["--probe_axes", "--probe_onnx"] if task == "Balance" else []
    try:
        lines = execute(
            "check_env.py",
            "--device",
            args.device,
            "--backend",
            args.backend,
            "--num_envs",
            str(args.num_envs),
            "--steps",
            str(args.steps),
            "--task",
            ident(task),
            *extra,
        ).splitlines()
        data = next(s[10:] for s in lines if s.startswith("MT6_CHECK "))
        report["runs"][task] = json.loads(data)
        print(f"Passed {task}", flush=True)
    except Exception as exc:
        report["runs"][task] = {"error": str(exc)}
        print(f"Failed {task} {exc}", flush=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
if any("error" in r for r in report["runs"].values()):
    sys.exit(1)
