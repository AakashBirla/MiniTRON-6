"""SI units. Dimensions and electrical parameters always come from the released design."""

import json
import math
from pathlib import Path
from typing import NamedTuple

ROOT = Path(__file__).resolve().parents[3]
D = json.loads((ROOT / "design.json").read_text())
G, M, B = D["geometry"], D["motor"], D["battery"]
DR = json.loads(Path(__file__).with_name("uncertainty.json").read_text())
USD = ROOT / "usd/MiniTRON6.usd"
TYPES = ["hip", "knee", "wheel"] * 2
JOINTS = [f"{s}_{j}_joint" for s in ("left", "right") for j in TYPES[:3]]
SPEED = [D["drive"][k]["speed"] for k in TYPES]
EFFORT = [D["drive"][k]["effort"] for k in TYPES]
RATIO = [D["drive"][k]["ratio"] for k in TYPES]
NEUTRAL = D["poses"]["stand"] * 2
DT = D["simulation"]["dt"]
STEP = DT * D["simulation"]["decimation"]
R = G["wheel_radius"]


def height(pose):
    a, b, _ = D["poses"][pose]
    return R + G["thigh"] * math.cos(a) + G["shank"] * math.cos(a + b)


STAND = height("stand")
LOW = height("crouch")
FLIPS = {"FrontFlip": 1, "BackFlip": -1}
AIR = {*FLIPS, "Landing", "Jump"}
ACTOR = 29
CRITIC = ACTOR + 13


class Task(NamedTuple):
    seconds: float
    speed: float
    yaw: float
    tilt: float
    push: float
    tracking: float
    special: float
    iterations: int
    horizon: int
    entropy: float


# Episode duration, forward/yaw limits, pitch reset span, push, reward weights, PPO schedule.
TASKS = {
    "Balance": Task(8, 0, 0, 0.028, 0.14, 2, 0.8, 1800, 32, 0.005),
    "Roll": Task(10, 0.6, 0, 0.04, 0.12, 3, 0.6, 2200, 32, 0.005),
    "Turn": Task(10, 0.35, 1.2, 0.045, 0.12, 3, 1, 2400, 32, 0.005),
    "Height": Task(9, 0.1, 0, 0.04, 0.08, 1.2, 3, 2600, 40, 0.006),
    "Walk": Task(9, 0.21, 0, 0.035, 0.05, 2, 2, 3500, 48, 0.008),
    "RoughTerrain": Task(10, 0.3, 0.35, 0.04, 0.08, 3, 1, 4000, 48, 0.007),
    "Jump": Task(2.5, 0, 0, 0.015, 0, 0.6, 4, 5000, 64, 0.01),
    "Landing": Task(3, 0, 0, 0.13, 0, 0.8, 3, 3500, 48, 0.008),
    "Recovery": Task(5, 0, 0, 0.9, 0.2, 1.4, 2.2, 4500, 48, 0.008),
    "FrontFlip": Task(3, 0, 0, 0.01, 0, 0.5, 4, 8000, 80, 0.012),
    "BackFlip": Task(3, 0, 0, 0.01, 0, 0.5, 4, 8000, 80, 0.012),
}


def ident(task):
    return f"MiniTRON-{task}-v0"
