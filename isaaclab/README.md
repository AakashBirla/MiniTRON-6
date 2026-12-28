# MiniTRON-6 in Isaac Lab

Eleven reinforcement learning environments for the six-motor wheeled biped, built on Isaac Lab 3.0.0 manager
configurations. All dimensions, limits, motor and spring data come from `design.json`. Link masses come from the
simulator asset, which is exported from the same CAD data.

**No policy has been trained.** The repository contains environments, checks and entry points only.

## What was tested, and what was not

| Item | State |
|---|---|
| OvPhysX backend on the CPU, 4 to 16 robots, all 11 tasks | Tested. Results in `../validation/lab_checks.md` |
| Unit tests, listing, preview, ONNX export, offline deployment script | Tested, with untrained networks |
| Evaluation script `play.py` | Loads and runs an untrained checkpoint. Never used with a trained one |
| Any GPU run, including OvPhysX on `cuda:0` | Not tested with this robot revision. The NVIDIA driver was not working on the development PC |
| Isaac Sim 6.2 backend, its GUI and any viewer | Not tested |
| `train.py` past argument parsing | Not run, on purpose |

## Install on the target PC

Target: Linux x86_64, RTX 5090, Core Ultra 9 285K, 64 GB RAM. Isaac Lab 3.0.0 asks for Ubuntu 22.04 or newer,
Python 3.12 and NVIDIA driver 580.65.06 or newer. The Isaac Sim extra also needs GLIBC 2.35 or newer, 32 GB RAM and
16 GB of GPU memory.

```bash
nvidia-smi                                   # must list the GPU and driver 580.65.06 or newer
curl -LsSf https://astral.sh/uv/install.sh | sh

git clone https://github.com/isaac-sim/IsaacLab.git --branch v3.0.0 ~/IsaacLab-3.0.0
cd ~/IsaacLab-3.0.0
uv sync --extra ovphysx                      # simulator without Isaac Sim
uv sync --inexact --extra isaacsim           # optional: Isaac Sim 6.2 with its GUI

export MINITRON=~/MiniTRON-6                 # path to this repository
uv pip install --python .venv/bin/python -e "$MINITRON/isaaclab"
source .venv/bin/activate
cd "$MINITRON"
```

Isaac Sim asks for the NVIDIA Omniverse licence on its first start. A later plain `uv sync` removes
packages it does not know, so repeat the `uv pip install` line after one. The package must stay
installed with `-e`, because it reads `design.json`, the USD and the mass table from this repository.

### Versions

| Package | Version | Source |
|---|---|---|
| Isaac Lab | release 3.0.0 (`isaaclab` package 28.0.0) | tested here |
| Python | 3.12.13 | tested here |
| OvPhysX | 0.6.4.72118723 | tested here |
| PyTorch | 2.11.0, CUDA 13.0 build | tested here, CPU only |
| Warp | 1.17.0 | tested here, CPU only |
| RSL-RL (`rsl-rl-lib`) | 5.5.1 | tested here, without learning |
| Gymnasium | 1.3.0 | tested here |
| NumPy | 2.5.1 | tested here |
| ONNX | 1.22.0 | tested here |
| MuJoCo, for the linkage comparison | 3.12.0 | tested here |
| Isaac Sim | 6.2.0.0 | pinned by Isaac Lab 3.0.0, not tested |

## Check the installation

Run everything from the repository root with the environment active.

```bash
python isaaclab/tests/test_drive.py                 # unit tests, no simulator
python scripts/list_envs.py --validate              # 11 tasks and the curriculum
python scripts/check_env.py --probe                 # model probes: masses, motor directions, spring, drops
python scripts/check_env.py --task MiniTRON-Jump-v0 # 200 zero-action and 200 random steps
python scripts/check_env.py --balance 20            # hand-written balance controller for 20 s
python scripts/verify_lab.py --device cuda:0 --out validation/lab_checks_gpu.json   # all of the above, with a report
```

Without a working NVIDIA driver add `--device cpu` and keep `--num_envs` at 16 or less.

To watch the robot, use `python scripts/preview_robot.py --nominal --viz newton_gl` with OvPhysX, or
`python scripts/preview_robot.py --nominal --backend isaacsim --viz kit` with Isaac Sim. Do not combine OvPhysX with
the `kit` viewer. Isaac Lab does not support that pair.

## The model

Each leg has motor A on the thigh, motor B on the shin's absolute angle and motor C on the wheel. The six actions are
motor currents, scaled to 15 A for the legs and 4.76 A for the wheels. PhysX sees a serial chain, so
`source/mt6lab/actuation.py` adds what the chain lacks, once per 2.5 ms physics step:

- the motor-to-joint map `tau_hip = tA + tB`, `tau_knee = tB`, with friction, back EMF and speed limits per motor
- the reflected rotor inertia. The diagonal part is PhysX armature `(2J, J, J)`. The rest is a torque computed from the
  previous step's filtered acceleration
- the knee spring and the end stop of the shin angle, which PhysX cannot limit by itself
- battery sag, copper and heat limits, torque constant droop, backlash and command delay

Against the closed-loop MuJoCo linkage the PhysX model deviates by about 3 percent of the joint travel, and by about
25 percent without the rotor coupling. The 1.5 percent in `validation/linkage_equivalence.json` holds for a 0.5 ms step.

A hand-written balance controller holds the standing pose for 20 s within the motor limits, with and without
randomization, and recovers from 0.5 rad of lean but not from 0.6 rad. It reads the true simulator state, so it shows
that the drive is strong enough. It does not show that the sensors are good enough.

Randomized quantities and their reasons are in [DOMAIN_RANDOMIZATION.md](DOMAIN_RANDOMIZATION.md).

## Curriculum

Each task raises its own difficulty level from 0 to 1 when robots succeed. The stages order the tasks and choose which
checkpoint to continue from.

| Stage | Skill | Task | Level | Continue from |
|---|---|---|---|---|
| 1 | Balance | Balance | 0 to 1 | |
| 2 | Height, 0.21 to 0.36 m hip height | Height | 0 to 1 | 1 |
| 3 | Roll, up to 0.6 m/s | Roll | 0 to 1 | 1 |
| 4 | Turn, up to 1.2 rad/s | Turn | 0 to 1 | 3 |
| 5 | Disturbance, pushes up to 0.42 m/s | Balance | 0.5 to 1 | 1 |
| 6 | Rough floor, up to +-8 mm | RoughTerrain | 0 to 1 | 4 |
| 7 | Small jump, 20 to 48 mm rise | Jump | 0 to 0.4 | 2 |
| 8 | Landing from 20 to 100 mm | Landing | 0 to 1 | 7 |
| 9 | Higher jump, 50 to 90 mm rise at level 1 | Jump | 0.4 to 1 | 8 |
| 10 | Recovery from up to 0.44 rad lean | Recovery | 0 to 1 | 5 |
| 11 | Front and back flip | FrontFlip, BackFlip | 0 to 1 | 9 |

`MiniTRON-Walk-v0` lifts the wheels in turn. It is an optional branch after stage 4.

Jump rise means the rise of the whole robot's centre of mass after takeoff. The engineering study reaches 55 mm on a
vertical rail with 15 A. A scripted jump of the free-standing robot in PhysX reached 35 mm, and none of four robots
stayed upright after landing. A trained policy has to beat that script, 90 mm is a stretch goal, and level 1 may never be
reached.

**The flips are simulation research.** The drive gives about 0.2 s of flight, and a full turn in that time needs about
30 rad/s. Do not run a flip policy on the real robot. The tasks reward crouch, push, tuck, opening and landing as
separate phases, and being upside down in the air does not end an episode.

## Start training later

This has not been run. `--start_training` is required so that training cannot start by accident.

```bash
python scripts/train.py --stage 1 --num_envs 4096 --device cuda:0 --start_training
python scripts/train.py --stage 3 --num_envs 4096 --device cuda:0 --start_training \
    --checkpoint logs/MiniTRON-Balance-v0/<run>/model_<n>.pt
tensorboard --logdir logs
```

4096 robots is a starting value, not a measured limit. Watch GPU memory and adjust it. `--checkpoint` alone copies the
networks into a new stage. Add `--resume` to continue the same run with its optimizer and iteration count. Every run
stores its arguments and `design.json` next to the checkpoints.

## Evaluate and export

```bash
python scripts/play.py --stage 3 --checkpoint <model.pt> --num_envs 256 --steps 3000
python scripts/export_policy.py --stage 3 --checkpoint <model.pt> --output exported/roll
python scripts/deployment_preview.py --directory exported/roll
```

`play.py` prints success rate, speed error, jump rise, turn angle and landing load. `export_policy.py` writes
`policy.onnx` and `mapping.json`, and compares 64 inputs with PyTorch. `mapping.json` lists joint order, motor order,
scaling and the number of learning iterations. `--untrained` exports a random network for interface tests, and its
file says `"trained": false`. `deployment_preview.py` runs one packet offline and never talks to hardware.

The encoders sit on the motors, so the robot's software must convert `hip = A` and `knee = B - A` before calling the
policy. The policy expects a complete sense, compute and command cycle within the delays listed in
[DOMAIN_RANDOMIZATION.md](DOMAIN_RANDOMIZATION.md).
