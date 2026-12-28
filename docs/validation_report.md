# MiniTRON-6 validation report

Revision B1. Offline checks 2026-12-28 04:37 UTC, Isaac Lab checks from `validation/lab_checks.md`.

**Passed** means that the check was run on this revision and met its limit. **Nothing has been tested on hardware**, no policy has been trained, and no check used an NVIDIA GPU or Isaac Sim.

> **Hinglish:** "Pass" ka matlab hai ki computer par check sach mein chala aur sahi aaya. Iska matlab yeh nahi ki asli robot test ho chuka hai. Asli test tab hoga jab aap pehla motor module banaoge.

## 1. Overview

| Area | State |
|---|---|
| CAD, geometry, printability | Passed |
| URDF, Xacro, MJCF, USD | Passed |
| Engineering calculations and spreadsheets | Passed as arithmetic. Inputs marked as estimates are still estimates |
| Structure | Passed for the stated load cases, with a small margin at the torso side plate |
| Isaac Lab, 11 environments, CPU | Passed |
| Firmware logic on a PC | Passed. Never ran on an ESP32 |
| Electronics | Calculated only |
| Isaac Sim, any GPU run, training | **Not tested** |
| Real parts, prints, motors, boards | **Not tested** |

## 2. Offline checks

| Check | Covers | Result | Outcome |
|---|---|---|---|
| Project tests | Kinematics, linkage, spring, gears, calculation sheet, STL files, URDF, MJCF, USD, bill of materials | 59 passed in 3.29s | pass |
| Interference, nine poses | Exact solid overlaps, watertight meshes, bed size | not watertight: []  exceed bed: [] 14.8 s | pass |
| Floating parts | Every part touches the rest of its assembly | instances 582 islands [582] | pass |
| Robot description | URDF, Xacro, MJCF and USD against CAD | 21 of 21 passed | pass |
| Reduced against closed-loop linkage | Error of the training model | sine, base fixed             travel 1.23 rad, loop error 0.171 mm | pass |
| Firmware logic on the PC | Protocol, limits, state machines, controller, policy code | 341857 checks, 0 failed | pass |
| ROS check_urdf | Second URDF parser | Successfully Parsed XML | pass |

Run them again in about 15 seconds:

```bash
env -u PYTHONPATH .venv/bin/python scripts/run_checks.py
```

`PYTHONPATH` is removed because a sourced ROS 2 installation loads its own test plugins.

## 3. Isaac Lab on the CPU

Backend OvPhysX, 64 robots per task, 200 steps with zero action and 200 with random action. Falls are expected, because nothing controls the robot in these runs. A pass means finite values, correct shapes, and respected limits for current, torque, speed and joint stops. Two limits need an explanation:

- **Wheel speed.** When a robot lands with a swinging leg, the ground can spin the wheel faster than its motor turns. These samples are counted and must stay below 0.1 %.
- **Shin stop.** It is a spring in software and gives a little in a crash. 99.9 % of all samples must lie within 0.10 rad of the stop, and the peak within 0.20 rad. The real stop will be harder.

| Task | Level | Robots | Steps zero + random | Falls zero / random | Peak joint speed, rad/s | Wheel samples above motor speed | Peak overrun of hip, knee, shin stop, rad | Shin overrun, 99.9 % of samples, rad | Result |
|---|---|---|---|---|---|---|---|---|---|
| MiniTRON-Balance-v0 | 0 | 64 | 200 + 200 | 165 / 233 | 46.6 | 0 of 51200 | 0.0012, 0.0017, 0.0855 | 0.056 | pass |
| MiniTRON-Roll-v0 | 0 | 64 | 200 + 200 | 166 / 232 | 43.7 | 0 of 51200 | 0.0007, 0.0021, 0.0855 | 0.057 | pass |
| MiniTRON-Turn-v0 | 0 | 64 | 200 + 200 | 167 / 225 | 48.8 | 0 of 51200 | 0.0005, 0.0018, 0.0722 | 0.055 | pass |
| MiniTRON-Height-v0 | 0 | 64 | 200 + 200 | 166 / 232 | 43.7 | 0 of 51200 | 0.0007, 0.0021, 0.0855 | 0.057 | pass |
| MiniTRON-Walk-v0 | 0 | 64 | 200 + 200 | 169 / 231 | 42.6 | 0 of 51200 | 0.0006, 0.0016, 0.0809 | 0.059 | pass |
| MiniTRON-RoughTerrain-v0 | 1 | 64 | 200 + 200 | 199 / 239 | 46.8 | 0 of 51200 | 0.0007, 0.0017, 0.0942 | 0.056 | pass |
| MiniTRON-Jump-v0 | 0 | 64 | 200 + 200 | 165 / 216 | 47.1 | 0 of 51200 | 0.0007, 0.0025, 0.0881 | 0.055 | pass |
| MiniTRON-Landing-v0 | 1 | 64 | 200 + 200 | 261 / 254 | 80.5 | 1 of 51200 | 0.0005, 0.0040, 0.1093 | 0.082 | pass |
| MiniTRON-Recovery-v0 | 1 | 64 | 200 + 200 | 500 / 451 | 54.0 | 0 of 51200 | 0.0003, 0.0002, 0.0610 | 0.038 | pass |
| MiniTRON-FrontFlip-v0 (simulation research) | 0 | 64 | 200 + 200 | 159 / 205 | 57.7 | 0 of 51200 | 0.0016, 0.0022, 0.0877 | 0.056 | pass |
| MiniTRON-BackFlip-v0 (simulation research) | 0 | 64 | 200 + 200 | 159 / 205 | 57.7 | 0 of 51200 | 0.0016, 0.0022, 0.0877 | 0.056 | pass |

### Model probes

| Probe | Result | Values |
|---|---|---|
| identity | pass | simulator 3.6202 kg, CAD 3.6202 kg, largest link error 9.8e-08 kg, 6 joints and 7 bodies by name |
| torque passthrough | pass | 6 times the knee torque gives 6.000 times the speed, so the simulator does not clamp it |
| pulses | pass | left motor A +3.13 / -3.15 rad/s; left motor B +2.66 / -2.42 rad/s; left motor C +4.63 / -4.68 rad/s; right motor A +3.13 / -3.16 rad/s; right motor B +2.66 / -2.42 rad/s; right motor C +4.63 / -4.68 rad/s |
| forward roll | pass | positive wheel current drives the axle forward, 0.41 m/s |
| spring | pass | 0.8662 N m applied, 0.8662 expected. Knee opens 0.41 rad in 50 ms, 0.00 without spring |
| linkage | pass | 2.9 % of travel away from the closed-loop MuJoCo linkage, 24.5 % without the rotor coupling |
| drops | pass | 0 mm: 1.1 body weights, knee 1.27 rad, other bodies 0 N; 50 mm: 3.5 body weights, knee 1.61 rad, other bodies 0 N; 100 mm: 5.2 body weights, knee 1.96 rad, other bodies 0 N; 150 mm: 7.1 body weights, knee 2.20 rad, other bodies 0 N |
| tyre | pass | sliding friction 0.728, design 0.728 |
| inversion | pass | FrontFlip: kept, BackFlip: kept, Balance: terminated, FrontFlip on its back: terminated |
| lean recovery | pass | start lean 0.2 rad recovers, 0.4 rad recovers, 0.5 rad recovers, 0.6 rad falls, 0.7 rad falls, 0.8 rad falls |
| scripted jump | pass | centre of mass rise 34 to 35 mm, flight 0.19 s, landing 4.1 body weights, 0 of 4 robots upright afterwards |

### Hand-written balance controller

It uses the true simulator state, so it shows that the motors are strong enough, not that the sensors are good enough.

| Case | Standing after 20 s | Shortest time upright, s | Largest lean, rad | Largest drift, m | RMS current, left motor B / C, A |
|---|---|---|---|---|---|
| nominal | 8 of 8 | 20.0 | 0.041 | 0.12 | 2.77 / 0.25 |
| randomized, level 1 pushes | 16 of 16 | 20.0 | 0.065 | 0.27 | 2.83 / 0.30 |
| randomized, stage 5 pushes | 16 of 16 | 20.0 | 0.128 | 0.36 | 2.84 / 0.38 |
| randomized, level 1 pushes, 20 ms action delay | 4 of 16 | 0.6 | 0.727 | 0.24 | 3.37 / 0.88 |

```bash
python scripts/verify_lab.py --device cpu
```

## 4. Structure

One leg takes a complete 100 mm landing, plus 15 % side load.

| Part | Stress, 99.9 percentile, MPa | Deflection, mm | Safety factor along layers | Safety factor across layers |
|---|---|---|---|---|
| T01 Thigh beam, ABS | 14.1 | 3.09 | 2.3 | 1.6 |
| S01 Shin, ABS | 10.7 | 3.15 | 3.1 | 3.1 |
| B01 Torso side plate, ABS | 16.0 | 4.71 | 2.1 | 1.2 |
| L05 Shin lever, 6061 | 25.5 | 0.02 | 10.8 | metal |
| L01 Knee crank, 6061 | 28.9 | 0.01 | 9.5 | metal |
| A08 Output carrier, ABS | 5.3 | 0.02 | 6.2 | 4.2 |
| W01 Wheel rim, ABS | 5.1 | 0.76 | 6.4 | 9.2 |

Mesh refinement changed the stresses by 7 % at most. The torso side plate has only a factor of 1.2 across its layers.

## 5. Checks that failed first, and what was changed

| Found | Correction | Now |
|---|---|---|
| Shin and lower deck broke in the landing load case (factor 0.74) | Gussets, a foot under every motor can, cross ribs | 3.1 for the shin |
| New ribs overlapped the motor cans by 120 mm³ | Narrower foot | no overlap in nine poses |
| Right-hand parts were exported upside down for printing | Mirrored print direction | left and right have equal overhang, covered by a test |
| Fit coupon lay 4 mm below the print bed | Moved up | covered by a test |
| Knee speed limit in URDF and USD was half the true value | Limit is now the sum of both motor speeds | covered by a test |
| Training model ignored the coupling between the rotors, 18 to 29 % error | Coupling torque added | 1 to 3 % |
| 5 mΩ wheel shunts drove the ESP32 input out of its accurate range | 2 mΩ | by calculation |
| 47 Ω precharge resistor could never start the bus | 3.9 Ω with a resettable fuse | by calculation |
| The first power board was too small for a real relay, fuses and brake resistors | Board enlarged to the full 42 × 88 mm shelf, parts laid out, flat buck module | no overlap in the CAD |
| A 5 A fuse could let a failed brake transistor cook the resistors for a minute | 3 A fuse | by calculation |
| 20 ms of action delay made most balancing robots fall | Requirement set to 10 ms, training range 0 to 10 ms | see table above |
| The landing check failed on the last run. With only 8 robots, one hard crash decided the result, and other random seeds failed too | Shin stop now acts one simulation step earlier, 64 robots per task, limits on the 99.9th percentile and on the share of samples. The rare worst overrun did not improve | see table above |
| The relay, fuse holders and prototype board in the parts list were too cheap or too small | Prices and sizes corrected | |
| 14 inserts and about 50 small screws were missing from the parts list | Added to manual and bill of materials | |

## 6. Not tested, in order of importance

1. The motor driver at 15 A. No document from the maker confirms it.
2. Winding resistance, torque constant and heating of the real motor.
3. Wear of printed ABS planets.
4. Accuracy and strength of real prints, including layer bonding.
5. The complete delay from sensor to motor on real boards.
6. Balancing with real, noisy sensors.
7. A free jump. The rail simulation gives 55 mm. The scripted free jump rose about 35 mm and none of four robots stayed upright.
8. Getting up after a fall.
9. Isaac Sim 6.2 with its GUI, every GPU run, training speed and training success.
10. The interactive viewer in Firefox, Safari and on a phone. It was checked in Chrome only.
11. The real fit of the power board. The fuse field has 10.8 × 6.2 mm per fuse, and common closed holders are larger. Plan F3 to F7 as in-line holders. Their place in the torso was not checked in the CAD.
12. Both Excel files in Excel or LibreOffice. The formulas were recalculated with a separate Python engine and agree with the stored values.

Prices and stock were read on 28 December 2026. ₹16,597 of the ₹59,131 total is an allowance without a quote.
