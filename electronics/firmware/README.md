# Firmware

Compiled and tested on a PC only. **It has never run on a board, a motor or the robot.** All control gains are starting values.

## 1. Programs

| PlatformIO environment | Board | Pieces |
|---|---|---|
| `leg_node` | MKS ESP32 FOC Mega | 4, the same program. Two jumpers tell the board which motor it drives |
| `wheel_node` | MKS ESP32 FOC V2.0 dual with 2 mohm shunts | 1 |
| `wheel_node_5m` | the same with 5 mohm shunts, current cut to 3.8 A DC | instead of `wheel_node` |
| `master` | ESP32 DevKit V1 | 1 |
| `master_bt` | the same with a Bluetooth serial console | optional |

```
python3 -m venv ~/pio && ~/pio/bin/pip install platformio
cd electronics/firmware
~/pio/bin/pio run -e leg_node -t upload
~/pio/bin/pio device monitor
```

Versions are pinned: `espressif32@6.9.0` (Arduino core 2.0.17) and `Simple FOC@2.3.3`. SimpleFOC 2.3.4 and 2.3.5 stop with "Please update to ESP-IDF 5.x" on this core (tried).

## 2. Result of the checks

Compiled on 2026-12-28 with PlatformIO, no compiler warnings:

| Environment | Result | RAM | Flash |
|---|---|---|---|
| `leg_node` | success | 23,300 B (7.1 %) | 357,301 B (27.3 %) |
| `wheel_node` | success | 23,332 B (7.1 %) | 357,161 B (27.2 %) |
| `wheel_node_5m` | success | 23,332 B (7.1 %) | 357,161 B (27.2 %) |
| `master` | success | 22,908 B (7.0 %) | 348,633 B (26.6 %) |
| `master_bt` | success | 41,292 B (12.6 %) | 1,139,157 B (36.2 % of the larger partition) |

| Host check | Command | Result |
|---|---|---|
| Protocol, kinematics, limits, filter, policy code, state machines of one master and six drivers | `test_host/run_tests.sh` | 341,857 checks, 0 failed, with address and undefined-behaviour sanitizers |
| Frame layout against the DBC file | `tools/check_dbc.py` | 17 of 17 messages, 61,200 values, 0 differences |
| Constants against `design.json` | `tools/check_design.py` | 38 values match |
| Policy export with a random 29-128-96-64-6 network | `tools/export_policy.py` | C++ equals numpy within 1e-6. Master with these weights: 440 kB flash |
| Balance controller in MuJoCo | `test_host/sim_balance.py` | see below |

**Simulation only**, reduced model of the project, real controller and filter code, 2.5 ms delay, 3 ms current lag, sensor noise:

| Case | Result |
|---|---|
| Start with 3 degrees lean, both directions | stays upright, drifts about 0.2 m |
| Drive 0.4 m/s | reaches 0.40 m/s, largest lean 9.3 degrees |
| Turn command 1 rad/s | only 0.66 rad/s: no integral term in the turn control |
| Squat 0.25 to 0.18 m and back | stays upright |
| Push of 10 N for 0.1 s | stays upright |

The simulation has no flexible parts, no gear backlash and no wheel slip problems beyond the friction value. Real behaviour will be worse.

## 3. Where things are

| Path | Content |
|---|---|
| `lib/mt6_common` | code without hardware access: protocol, kinematics, limits, state machines, filter, balance controller, policy network |
| `lib/mt6_can` | CAN driver of the ESP32 |
| `lib/mt6_node` | encoder, current measurement, motor axis, CAN node with serial console |
| `include/board_mega.h`, `include/board_v2.h` | all pins and shunt values of the driver boards |
| `src/master` | IMU, relay logic, control tick, console |
| `test_host`, `tools` | checks on the PC |

Timing: on each driver the FOC loop runs on core 1 as fast as it can (estimate 8 kHz on the legs, 4 kHz on the wheel board, the console shows the real value, below 2 kHz is a fault). CAN runs on core 0. The master ticks at 400 Hz.

## 4. Protections in the drivers

| Protection | Leg | Wheel |
|---|---|---|
| Peak current | 15 A DC (17.3 A of Iq) | 4.76 A DC |
| I2t | full current for 0.24 s, then a slide to 4 A DC | same law |
| Overcurrent trip, two samples in a row | 24 A | 8.5 A |
| Motor temperature | reduced from 85 degC, off at 110 degC (thermistor), or 90 K rise in the model | model only |
| Bus too high | braking current reduced from 18.0 to 19.5 V, fault at 21 V | same |
| Bus too low | motoring current reduced from 11 to 10 V, fault below 9 V | same |
| No command | 25 ms | same |
| Joint range | fault 0.12 rad outside | - |

The thermistor values assume 10 kohm B3950. The model starts at 25 degC after each start and does not remember a hot motor.

## 5. States

Driver: `BOOT, DISARMED, HOMING, ARMED, BRAKING, FAULT`. Master: `BOOT, DISARMED, HOMING, READY, ARMED, SITTING, FAULT`.

After switch-on the master is in FAULT with the stop bit on purpose. The operator goes through these steps with the console or with long presses (1 s) of the ARM button:

| Step | Command | What happens |
|---|---|---|
| 1 | `clear` | faults are deleted, precharge check, relay closes |
| 2 | `home` | the legs must already rest on their crouch stops. Each joint pushes to its stop with 2 A and compares the rotor angle with the stored one |
| 3 | `arm` | only within 0.15 rad (9 degrees) of upright. The robot starts balancing and stands up slowly |
| 4 | `sit` | goes down in about 1 s, then torque off. Short press does the same |

**Why homing needs the crouch with the wheels on the ground:** the body weight pushes both joints onto the stops. In the air the knee spring pulls the leg open and 2 A cannot hold against it. The homing test accepts 0.1 rad of error. One rotor turn is 1.14 rad at the joint, so a leg that is stuck near the middle is refused in most positions, but not in a small window near the other end of the range. **Look at the legs: both must be fully folded before you type `home`.**

## 6. Commissioning, once per driver board

Order: `bench` - `align` - `spin 1 1` - `sign -1` if needed - current calibration (`motor_controllers/MOTOR_CONTROLLERS.md`) - `save`. Then, in the robot: leg fully folded on the stop, `bench` - `home` - `save` - restart.

Positive joint directions, needed for `sign`:

| Axis | Positive Iq must move |
|---|---|
| Hip (A) | the knee backward and up, towards the crouch stop |
| Shin (B) | the wheel backward, away from the crouch stop |
| Wheel (W) | the robot forward |

| Motor console | Meaning |
|---|---|
| `i` | state, voltages, encoder, calibration |
| `n 0`, `n 1` | left or right motor on the wheel board |
| `spin <A> <s>` | at most 3 A and 3 s |
| `pulse <A> <s>` | at most 17.3 A and 0.3 s, 5 s pause, output arm fixed |
| `field <A or B> <V> <s>` | steady current in one phase |
| `gain <A or B> <+ or -> <factor>` | measured divided by shown |

Master console: `i, nodes, clear, home, arm, sit, disarm, v, y, z, gain, gains, save, log on, policy on`. Speed and turn commands must be repeated every second, otherwise they go to zero.

## 7. Tuning

Values are in `lib/mt6_common/src/mt6_balance.h` under TUNE and can be changed at run time: `gain pitch 9`, `gain trim 0.02`, then `save`. `tools/lqr_gains.py` calculates start values from the masses in the CAD.

1. `gain pos 0`, `gain speed 0`, robot on a loose cord. Raise `pitch` until it fights the fall.
2. `rate` until it stops swinging. If the wheels buzz, go back 20 %.
3. `trim` until it stands without rolling away.
4. `speed`, then `pos`.
5. Turning and height last.

Also marked TUNE: gyro filter time (`gain tilt`), current loop in `axis.cpp`.

## 8. Known gaps

- Not tested on hardware. Current loop gains assume 50 uH and 0.25 ohm per phase.
- No jump program. The balance controller stands, drives, turns and squats. A jump needs a trained policy or its own sequence.
- No estimate of wheel slip or of the robot leaving the ground. Do not lift an armed robot: the wheels spin up.
- `policy on` was never tried with a trained network.
- ADC readings are not synchronised with the PWM. The amplifier filters the edges, but some ripple stays.
- Bluetooth has no password. Use the `master_bt` build only while you stand next to the robot.
