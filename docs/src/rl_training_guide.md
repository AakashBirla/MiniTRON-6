# MiniTRON-6 reinforcement learning guide

For a student who knows Python and wants to train the robot later on a Linux PC with an RTX 5090. **No training has been run.** This guide explains what is ready, what was checked, and how to start.

> **Hinglish:** Is project mein koi trained policy nahi hai, kyunki aapne training mana ki thi. Sab 11 environments ready hain aur CPU par bina training ke check ho chuke hain. Training sirf tab chalu hogi jab aap khud `--start_training` likhoge.

## 1. State of the project

| Item | State |
|---|---|
| 11 environments on the CPU with OvPhysX, 64 robots each, 400 steps each | Passed, see the validation report |
| Hand-written balance controller for 20 s | Works, also with randomized robots |
| ONNX export and offline deployment script | Work, with an untrained network |
| Any GPU run, Isaac Sim, its GUI | **Not tested.** No working GPU was available |
| Learning, rewards that really lead to the skill | **Unknown until you train** |

Rewards and curriculum are a reasoned starting point. Expect to tune them.

## 2. Install on the training PC

Ubuntu 22.04 or newer, NVIDIA driver 580.65.06 or newer, about 60 GB of free disk for Isaac Sim (estimate).

```bash
nvidia-smi                                   # must show the GPU
curl -LsSf https://astral.sh/uv/install.sh | sh

git clone https://github.com/isaac-sim/IsaacLab.git --branch v3.0.0 ~/IsaacLab-3.0.0
cd ~/IsaacLab-3.0.0
uv sync --extra ovphysx                      # simulator without Isaac Sim
uv sync --inexact --extra isaacsim           # optional: Isaac Sim 6.2 with GUI

export MINITRON=~/MiniTRON-6                 # path to this project
uv pip install --python .venv/bin/python -e "$MINITRON/isaaclab"
source .venv/bin/activate
cd "$MINITRON"
```

| Package | Version | Tested here |
|---|---|---|
| Isaac Lab | 3.0.0 (`isaaclab` 28.0.0) | yes, CPU |
| Python | 3.12.13 | yes |
| OvPhysX | 0.6.4.72118723 | yes, CPU |
| PyTorch | 2.11.0, CUDA 13.0 build | yes, CPU |
| Warp | 1.17.0 | yes, CPU |
| rsl-rl-lib | 5.5.1 | yes, without learning |
| Isaac Sim | 6.2.0.0 | no |

## 3. Check before you train

```bash
python isaaclab/tests/test_drive.py
python scripts/list_envs.py --validate
python scripts/check_env.py --task MiniTRON-Balance-v0 --device cuda:0
python scripts/verify_lab.py --device cuda:0 --out validation/lab_checks_gpu.json
```

All must pass on the GPU as they did on the CPU. If the masses, motor signs or the spring probe fail, stop: training would only learn the bug.

To look at the robot: `python scripts/preview_robot.py --nominal --viz newton_gl`, or with Isaac Sim `--backend isaacsim --viz kit`.

## 4. How the environment sees the robot

**Time.** Physics runs at 2.5 ms, the policy at 10 ms (100 Hz).

**Action, 6 numbers from −1 to 1.** Motor currents for A, B and C of each leg, scaled to 15 A for the legs and 4.76 A for the wheels. There is no hidden position controller, so the policy has to learn to stand.

**Observation, 29 numbers.** Turn rate (3), gravity direction (3), leg angles (4), joint speeds (6), last action (6), command (4: speed, yaw rate, hip height, jump height), phase clock (3). The robot has sensors or software for all of them. The critic gets 13 extra values that only the simulator knows.

**Motor space.** `hip = A` and `knee = B − A` in angles, `tau_hip = tau_A + tau_B` and `tau_knee = tau_B` in torques. `actuation.py` handles it, together with rotor coupling, spring, battery sag, heat, backlash and delay.

**Rewards.** `tracking` follows the command, `objective` is specific to the task, `wear` punishes power, jerky commands, wheel slip and end stops, `failure` costs 70 points when the robot falls.

**End of an episode.** A fall, contact of the body with the floor, or time. During a flip, being upside down in the air is allowed. Lying on the back is not.

## 5. Curriculum

| Stage | Skill | Task | Continue from |
|---|---|---|---|
| 1 | Balance | Balance | |
| 2 | Height | Height | 1 |
| 3 | Roll | Roll | 1 |
| 4 | Turn | Turn | 3 |
| 5 | Pushes | Balance, harder | 1 |
| 6 | Rough floor up to ±8 mm | RoughTerrain | 4 |
| 7 | Small jump, 20 to 48 mm | Jump | 2 |
| 8 | Landing from 20 to 100 mm | Landing | 7 |
| 9 | Higher jump | Jump, harder | 8 |
| 10 | Recovery from up to 25° of lean | Recovery | 5 |
| 11 | Front and back flip, research only | FrontFlip, BackFlip | 9 |

`MiniTRON-Walk-v0` lifts the wheels in turn and is an optional branch after stage 4. Inside each stage the difficulty rises from 0 to 1 when robots succeed.

The rail study gives {{f"{NOM['com_rise_mm']:.0f}"}} mm of jump at full current. Goals of 50 to 90 mm in stage 9 therefore include heights this robot will not reach. A flip needs about {{f"{R['flips']['com_rise_needed_mm']:.0f}"}} mm. If a flip "works" in simulation, look for an exploited simulator error first.

## 6. Start training, later

```bash
python scripts/train.py --stage 1 --num_envs 4096 --device cuda:0 --start_training
tensorboard --logdir logs
```

Next stage, starting from the last network:

```bash
python scripts/train.py --stage 3 --num_envs 4096 --device cuda:0 --start_training \
    --checkpoint logs/MiniTRON-Balance-v0/<run>/model_<n>.pt
```

Without `--start_training` the script refuses. 4096 robots is a starting value: raise or lower it with the GPU memory you see in `nvidia-smi`. PPO uses a 128-96-64 network with ELU, learning rate 3e-4 (adaptive), γ 0.995, λ 0.95, clip 0.2, and 1800 to 8000 iterations depending on the task.

**What to watch**

| Curve | Healthy | If not |
|---|---|---|
| Success rate, level | Rises, then the level rises | Task too hard: lower `cap` of the stage |
| Episode length | Reaches the limit in stage 1 | Look at the robot, check signs |
| `wear` | Falls slowly | High from the start: policy shakes. Raise its weight |
| Landing load in body weights | Below 6 | Soften: lower drop height first |
| Action noise | Shrinks | Stays high: reward gives no direction |

## 7. Evaluate and export

```bash
python scripts/play.py --stage 3 --checkpoint <model.pt> --num_envs 256 --steps 3000
python scripts/export_policy.py --stage 3 --checkpoint <model.pt> --output exported/roll
python scripts/deployment_preview.py --directory exported/roll
```

`export_policy.py` writes `policy.onnx` and `mapping.json` and compares 64 inputs with PyTorch. For the master ESP32, `electronics/firmware/tools/export_policy.py` turns the network into C code. The electronics guide covers its speed.

## 8. System identification before you trust a policy

Measure these on the bench and put them into `design.json` or `uncertainty.json`. Then train again.

| Order | Quantity | How | Where |
|---|---|---|---|
| 1 | Winding resistance | Four-wire measurement between two phases, cold. Halve it for one phase | `motor.resistance` |
| 2 | Torque constant | Spin the motor with a drill, measure voltage and speed | `motor.kt` |
| 3 | Torque against current | 150 mm arm on a scale, 2 to 15 A pulses | `drive.*.efficiency`, `saturation_at_20A` |
| 4 | Friction and damping | Smallest current that moves the output, then current at three constant speeds | `drive.*.friction`, `damping` |
| 5 | Rotor inertia | Current step without load, slope of the speed | `motor.inertia` |
| 6 | Spring rate and preload | Kitchen scale and ruler at five lengths | `knee_spring` |
| 7 | Delay | Log the time from a current command to the first encoder change | `action_delay_ticks` |
| 8 | Battery resistance | Voltage before and during a 10 A load | `battery.resistance` |
| 9 | Heat | 4 A for 20 minutes with a thermistor on the winding | `thermal_K_per_W`, `thermal_capacity` |
| 10 | Mass and balance point | Scale, and tipping on a round bar in two poses | compare with CAD |
| 11 | Whole-robot check | Replay a recorded current sequence of the hanging leg in simulation and compare the angles | all |

After step 11 choose the randomization ranges so that the real curve lies inside the band of simulated ones. The present ranges are estimates and are explained in `isaaclab/DOMAIN_RANDOMIZATION.md`.

**Most important:** a fixed delay of 20 ms made most robots fall in the balance test. Keep the real loop below 10 ms, or train with the delay you measured.

## 9. From simulation to the robot

1. Run the hand-written controller from the firmware first. It must balance the real robot for 20 minutes in total without a fault.
2. Send recorded sensor data through the exported network on the PC and compare with the simulator.
3. Robot hanging on its rope, wheels off the ground, currents limited to 20 %.
4. Wheels on the floor, rope still on, 40 %, then more.
5. Balance, height, roll and turn before any jump. Jumps start at 20 mm on a foam mat.
6. Never run a flip policy on this robot.

The network replaces only the balance and motion part. Stop button, current limits, joint limits and the timeout stay in the firmware and always win.
