# MiniTRON-6 validation report

Revision {{cfg['revision']}}. Offline checks {{OFF['time'][:16].replace('T', ' ')}} UTC, Isaac Lab checks from `validation/lab_checks.md`.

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

{{offline()}}

Run them again in about 15 seconds:

```bash
env -u PYTHONPATH .venv/bin/python scripts/run_checks.py
```

`PYTHONPATH` is removed because a sourced ROS 2 installation loads its own test plugins.

## 3. Isaac Lab on the CPU

Backend OvPhysX, 64 robots per task, 200 steps with zero action and 200 with random action. Falls are expected, because nothing controls the robot in these runs. A pass means finite values, correct shapes, and respected limits for current, torque, speed and joint stops. Two limits need an explanation:

- **Wheel speed.** When a robot lands with a swinging leg, the ground can spin the wheel faster than its motor turns. These samples are counted and must stay below 0.1 %.
- **Shin stop.** It is a spring in software and gives a little in a crash. 99.9 % of all samples must lie within 0.10 rad of the stop, and the peak within 0.20 rad. The real stop will be harder.

{{lab_tasks()}}

### Model probes

{{lab_probes()}}

### Hand-written balance controller

It uses the true simulator state, so it shows that the motors are strong enough, not that the sensors are good enough.

{{lab_balance()}}

```bash
python scripts/verify_lab.py --device cpu
```

## 4. Structure

One leg takes a complete 100 mm landing, plus 15 % side load.

{{fea()}}

Mesh refinement changed the stresses by {{f"{max(abs(v['mesh_change_percent']) for v in R['parts']['fea'].values()):.0f}"}} % at most. The torso side plate has only a factor of {{f"{R['parts']['fea']['B01']['sf_layers']:.1f}"}} across its layers.

## 5. Checks that failed first, and what was changed

| Found | Correction | Now |
|---|---|---|
| Shin and lower deck broke in the landing load case (factor 0.74) | Gussets, a foot under every motor can, cross ribs | {{f"{R['parts']['fea']['S01']['sf_layers']:.1f}"}} for the shin |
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
7. A free jump. The rail simulation gives {{f"{NOM['com_rise_mm']:.0f}"}} mm. The scripted free jump rose about 35 mm and none of four robots stayed upright.
8. Getting up after a fall.
9. Isaac Sim 6.2 with its GUI, every GPU run, training speed and training success.
10. The interactive viewer in Firefox, Safari and on a phone. It was checked in Chrome only.
11. The real fit of the power board. The fuse field has 10.8 × 6.2 mm per fuse, and common closed holders are larger. Plan F3 to F7 as in-line holders. Their place in the torso was not checked in the CAD.
12. Both Excel files in Excel or LibreOffice. The formulas were recalculated with a separate Python engine and agree with the stored values.

Prices and stock were read on 28 December 2026. {{inr(BUD['allowances'])}} of the {{inr(BUD['design_A_total'])}} total is an allowance without a quote.
