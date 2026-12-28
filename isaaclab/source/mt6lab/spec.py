"""SI units. Dimensions, limits, drive and spring data always come from design.json.

Motor space per leg: A turns the thigh, B turns the shin's absolute angle, C turns the wheel.
    w_A = qd_hip        w_B = qd_hip + qd_knee        w_C = qd_wheel
    tau_hip = t_A + t_B         tau_knee = t_B         tau_wheel = t_C
"""

import json
import math
from pathlib import Path
from typing import NamedTuple

ROOT = Path(__file__).resolve().parents[3]
D = json.loads((ROOT / "design.json").read_text())
G, M, B, SPRING, LIMITS = D["geometry"], D["motor"], D["battery"], D["knee_spring"], D["limits"]
DR = json.loads(Path(__file__).with_name("uncertainty.json").read_text())
USD = ROOT / "usd/MiniTRON6.usd"
LINKS = json.loads((ROOT / "engineering/mass_properties/links.json").read_text())  # exported from CAD
GRAVITY = 9.81
MASS = sum(link["mass"] for link in LINKS.values())
WEIGHT = MASS * GRAVITY

TYPES = ["hip", "knee", "wheel"] * 2
JOINTS = [f"{s}_{j}_joint" for s in ("left", "right") for j in TYPES[:3]]
MOTORS = [f"{s}_motor_{m}" for s in ("left", "right") for m in "ABC"]
HIP, KNEE, WHEEL = [0, 3], [1, 4], [2, 5]
SPEED = [D["drive"][k]["speed"] for k in TYPES]  # per motor, at the gearbox output
EFFORT = [D["drive"][k]["effort"] for k in TYPES]  # per motor, at the gearbox output
RATIO = [D["drive"][k]["ratio"] for k in TYPES]
PEAK = [D["drive"][k]["peak_A"] for k in TYPES]  # action = +-1 maps to +-PEAK, equivalent-DC ampere
ROTOR = [M["inertia"] * n**2 for n in RATIO]  # reflected rotor inertia J per motor
NEUTRAL = D["poses"]["stand"] * 2
DT = D["simulation"]["dt"]
STEP = DT * D["simulation"]["decimation"]
R = G["wheel_radius"]

# Electronics load and usable share of the bus voltage, the same values as engineering/jump_sim.py.
AUX_W, MODULATION = 8.0, 0.95

# Joint-side values for the simulator. Two motors act on the hip, and the knee speed is w_B - w_A.
_e, _s = {k: d["effort"] for k, d in D["drive"].items()}, {k: d["speed"] for k, d in D["drive"].items()}
JOINT_EFFORT = {"hip": _e["hip"] + _e["knee"], "knee": _e["knee"], "wheel": _e["wheel"]}
JOINT_SPEED = {"hip": _s["hip"], "knee": _s["hip"] + _s["knee"], "wheel": _s["wheel"]}
ARMATURE = {"hip": ROTOR[0] + ROTOR[1], "knee": ROTOR[1], "wheel": ROTOR[2]}

# tests/test_drive.py compares the spring here with scripts/generate_mjcf.py spring_length().
SPRING_ANCHOR = (SPRING["anchor_x"], -SPRING["anchor_z"])
# Output play of the planetary stage: both meshes, at the ring pitch radius.
_g = D["gearbox"]
LASH = 2.0 * _g["backlash_mm"] / (0.5 * _g["ring"] * _g["module_mm"])


def spring_geometry(flexion, cos=math.cos, sin=math.sin, sqrt=math.sqrt):
    """Length and d(length)/d(flexion) of the knee spring. flexion = -knee angle. Works on floats and tensors."""
    r, a = SPRING["lever_radius"], flexion - math.radians(G["knee_square_deg"])
    c, s = cos(a), sin(a)
    x = -r * c - SPRING_ANCHOR[0]
    z = -G["thigh"] - r * s - SPRING_ANCHOR[1]
    length = sqrt(x * x + z * z)
    return length, r * (x * s - z * c) / length


SPRING_FREE = spring_geometry(math.radians(SPRING["free_knee_deg"]))[0]


def height(pose):
    """Hip axis above flat ground with the torso upright."""
    a, b, _ = D["poses"][pose]
    return R + G["thigh"] * math.cos(a) + G["shank"] * math.cos(a + b)


STAND, LOW, HIGH = height("stand"), height("crouch"), height("extend")
COLLAPSE = 0.75 * LOW  # below every hip height the legs can hold on flat ground, so the robot has fallen

# Steady body lean the wheel motors can hold by accelerating: atan(2 tau_wheel / (R m g)).
LEAN = math.atan(2.0 * _e["wheel"] / (R * WEIGHT))
RECOVER = 0.16  # smallest start tilt of the Recovery task

# Centre of mass rise goals. engineering/dynamics/jump_results.json gives 55 mm on a vertical rail at 15 A.
HOP, JUMP = 0.02, (0.05, 0.09)
# Contact force averaged over one policy step, both wheels, in body weights. The same study shows legs
# bottoming out from a 150 mm drop (6.8 body weights) but not from 100 mm (5.5).
IMPACT_LIMIT = 6.0
DROP = (0.02, 0.10)  # Landing: wheel clearance at release for level 0 and 1

FLIPS = {"FrontFlip": 1, "BackFlip": -1}
RESEARCH = set(FLIPS)  # simulation research only: the budget hardware is not expected to complete a flip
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
    # Largest start tilt is RECOVER + tilt = 90 percent of the lean limit above.
    "Recovery": Task(5, 0, 0, 0.9 * LEAN - RECOVER, 0.2, 1.4, 2.2, 4500, 48, 0.008),
    "FrontFlip": Task(3, 0, 0, 0.01, 0, 0.5, 4, 8000, 80, 0.012),
    "BackFlip": Task(3, 0, 0, 0.01, 0, 0.5, 4, 8000, 80, 0.012),
}


class Stage(NamedTuple):
    """One step of the skill curriculum. level is the starting difficulty, cap the highest allowed one."""

    name: str
    tasks: tuple
    level: float = 0.0
    cap: float = 1.0
    push: float = 1.0
    warm: int | None = None  # stage whose checkpoint should initialise this one


STAGES = {
    1: Stage("balance", ("Balance",)),
    2: Stage("height", ("Height",), warm=1),
    3: Stage("roll", ("Roll",), warm=1),
    4: Stage("turn", ("Turn",), warm=3),
    5: Stage("disturbance", ("Balance",), level=0.5, push=3.0, warm=1),
    6: Stage("rough", ("RoughTerrain",), warm=4),
    7: Stage("small jump", ("Jump",), cap=0.4, warm=2),
    8: Stage("landing", ("Landing",), warm=7),
    9: Stage("higher jump", ("Jump",), level=0.4, warm=8),
    10: Stage("recovery", ("Recovery",), warm=5),
    11: Stage("flips, simulation research", tuple(FLIPS), warm=9),
}
OPTIONAL = {"Walk": 4}  # side branch: wheel-lifting gait, may start after this stage


def ident(task):
    return f"MiniTRON-{task}-v0"
