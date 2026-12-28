# Communication

Status words used in this folder: **calculated** (from a formula or script here), **datasheet** (read in the linked document), **estimated** (experience or a similar part), **unverified** (not checked by anyone yet). Nothing in this folder was tested on hardware.

![CAN bus, encoders and IMU](../wiring/2_communication.png)

## 1. Architecture

- One master (ESP32 DevKit V1) runs the IMU filter and the balance controller, or a trained policy.
- Five driver boards run the current loops of six motors. The master sends currents, not positions.
- One CAN bus, classic CAN 2.0A, 1 Mbit/s, 11-bit identifiers. Six SN65HVD230 modules form a daisy chain in this order: master, left A, left B, right A, right B, wheels.
- Each encoder has its own SPI bus to its own driver. No encoder data has to cross the CAN bus before the FOC loop can use it.

Why CAN and not UART or I2C: it is differential, so motor noise on the wires cancels, frames have a CRC and are repeated by the hardware after an error, and the stop frame wins arbitration against everything else.

**Hinglish:** Master sirf bolta hai "itna current do". Har motor ka driver apna current khud control karta hai, bahut tez. CAN ke do wires twist karke chalte hain, isliye motor ka noise dono wires par same aata hai aur cancel ho jaata hai.

### Bus wiring

| Rule | Reason |
|---|---|
| 120 ohm only at the master and at the wheel board | A bus has two ends. Six resistors in parallel give 20 ohm and overload the drivers |
| Remove the resistor from the four middle modules | Many SN65HVD230 modules carry a fixed 120 ohm. Module schematics differ, so measure yours |
| CANH to CANL must measure 60 ohm with power off | Two times 120 ohm in parallel |
| Only CANH and CANL between boards, no ground wire | The leg boards have a FET in their minus wire. A second ground path would bypass it. The transceiver accepts -2 to +7 V of common-mode voltage ([datasheet](https://www.ti.com/lit/ds/symlink/sn65hvd230.pdf)) |
| 3.3 V and GND of each module from its own board | Same reason |
| Rs pin: 0 to 10 kohm to ground | 10 kohm gives about 15 V/us edges and 105 to 185 ns loop delay (datasheet), enough for a bus shorter than 1 m |

## 2. Identifiers

| ID | Name | From | Bytes | Rate |
|---|---|---|---|---|
| 0x010 | Safety | master | 2 | at once on a change, then 20 Hz |
| 0x018 | Home | master | 6 | during homing, 10 Hz |
| 0x020, 0x021 | CommandLeft, CommandRight | master | 8 | 400 Hz |
| 0x040 | MasterStatus | master | 8 | 10 Hz |
| 0x101 ... 0x106 | Feedback | axis 1 ... 6 | 8 | 400 Hz, answer to CommandRight |
| 0x201 ... 0x206 | Health | axis 1 ... 6 | 8 | 10 Hz |

Axis numbers: 1 left A, 2 left B, 3 right A, 4 right B, 5 left wheel, 6 right wheel.

## 3. Frames

All numbers are little endian. Current is the amplitude of Iq. `design.json` counts equivalent DC: I_dc = 0.866 x Iq, so 15 A DC is 17.32 A of Iq.

**Command (0x020 left, 0x021 right)**

| Byte | Content | Scale |
|---|---|---|
| 0, 1 | Iq motor A, int16 | 1 mA |
| 2, 3 | Iq motor B, int16 | 1 mA |
| 4, 5 | Iq wheel, int16 | 1 mA |
| 6 | bits 0 to 2 mode (0 off, 1 brake, 2 home, 3 torque), bit 3 clear faults, bits 4 to 7 protocol version (1) | |
| 7 | bits 0 to 3 counter, bits 4 to 7 inverted counter | |

Example: right side, A +17.321 A, B -17.321 A, wheel +5.496 A, torque, counter 9 gives `A9 43 57 BC 78 15 13 69`. The host test checks these bytes.

**Feedback (0x100 + axis)**

| Byte | Content | Scale |
|---|---|---|
| 0, 1 | angle at the gearbox output, int16 | 0.0001 rad |
| 2, 3 | speed at the gearbox output, int16 | 0.005 rad/s |
| 4, 5 | measured Iq, int16 | 1 mA |
| 6 | bits 0 to 2 state, bit 3 homed, bit 4 limit active, bit 5 fault | |
| 7 | bits 0 to 3 echo of the command counter | |

**Health (0x200 + axis):** bytes 0, 1 bus voltage in mV; 2, 3 fault bits; 4 motor and 5 board temperature in degC + 40 (board value 0 means no sensor); 6 used I2t reserve in percent; 7 FOC loop rate in 0.1 kHz.

**Safety (0x010):** `00 FF` means go. Every other content means stop, so a damaged frame cannot release the robot.

**Home (0x018):** byte 0 axis mask, 1 to 2 signed Iq in mA towards the stop, 3 to 4 speed limit in 0.005 rad/s, 5 timeout in 0.1 s.

**MasterStatus (0x040):** byte 0 bits 0 to 3 state, bit 4 relay, bit 5 stop pressed, bit 6 homed; 1 protocol version; 2 to 3 battery mV; 4 to 5 bus mV; 6 to 7 fault bits.

[minitron6.dbc](minitron6.dbc) holds the same layout for SavvyCAN, BusMaster or python-can. `firmware/tools/check_dbc.py` packs random frames in C++, decodes them with the DBC file and compares every signal: 17 of 17 messages, 61,200 values, 0 differences.

## 4. Joints and motors

The knee motor sits in the torso and turns the shin through a rod, so it sets the absolute angle of the shin, not the knee angle. The master converts:

| | From joint to motor | From motor to joint |
|---|---|---|
| Angle and speed | A = hip, B = hip + knee | hip = A, knee = B - A |
| Torque | tau_A = tau_hip - tau_knee, tau_B = tau_knee | tau_hip = tau_A + tau_B, tau_knee = tau_B |

## 5. Bus load and delay (calculated)

Script: `timing.py`, output: `timing_output.txt`.

| Item | Value |
|---|---|
| Bus load at 400 Hz | 36 % without, 44 % with worst-case bit stuffing |
| Two commands and six answers | 1.08 ms of the 2.5 ms period |
| Body movement to motor torque | 3.1 to 5.4 ms, then held for 2.5 ms |
| Age of the joint data | 1.5 to 2.5 ms |
| Longest wait of a stop frame | 0.21 ms |

The training code randomises 0 to 10 ms of observation delay, 0 to 10 ms of action delay and a 3 to 9 ms current response (`isaaclab/source/mt6lab/uncertainty.json`). The calculated chain lies inside that range. Measure it on the robot before trusting it.

## 6. Watchdogs

| Watchdog | Limit | Action |
|---|---|---|
| Driver hears no valid command | 25 ms (10 periods) while armed or homing | torque off, phases shorted for 1 s, then gate supply off, fault latched |
| Master hears no answer from any axis | 40 ms | master fault, mode off to all, relay opens |
| Stop button | hardware | relay coil and precharge lose their supply, see `power_system/POWER_SYSTEM.md` |
| IMU gives errors or repeats the same bytes | 10 samples, 25 ms | master fault |
| Lean above 0.6 rad (34 degrees) | at once | master fault, the robot does not thrash on the floor |
| Speed command from the console not repeated | 1 s | speed and turn command go to zero |
| CAN bus-off | at once | fault, automatic recovery of the bus, `clear` needed |

Faults never clear by themselves. `clear` works only when the cause is gone and the mode is off.

## 7. Fault bits (node: Health frame, master: MasterStatus)

| Bit | Hex | Name | Typical cause and first check |
|---|---|---|---|
| 0 | 0x0001 | encoder | Cable, wrong CS wire, HVPP not at 3.3 V. In the master: IMU |
| 1 | 0x0002 | magnet | Magnet missing, too far away or magnetised along its axis |
| 2 | 0x0004 | overcurrent | Phase short, wrong current gain, unstable current loop |
| 3 | 0x0008 | current sense | Zero not near 1.65 V at start: solder joint of a shunt or a damaged amplifier |
| 4 | 0x0010 | overvoltage | Bus above 21 V: brake chopper or its fuse F9 |
| 5 | 0x0020 | undervoltage | Bus below 9 V while armed. In the master: relay contact or main path open |
| 6 | 0x0040 | motor hot | Thermistor above 110 degC or model more than 90 K above ambient |
| 7 | 0x0080 | board hot | Above 95 degC: fan, air path, dust |
| 8 | 0x0100 | CAN timeout | Cable, termination, a board without power |
| 9 | 0x0200 | CAN bus-off | CANH and CANL swapped or shorted, wrong bit rate |
| 10 | 0x0400 | not calibrated | Run the commissioning steps on this board |
| 11 | 0x0800 | homing | Leg was not on its stop, magnet slipped, or a driver restarted while armed |
| 12 | 0x1000 | range | Joint outside its range. In the master: robot has fallen |
| 13 | 0x2000 | config | In the master: relay contact is welded |
| 14 | 0x4000 | loop slow | FOC loop below 2 kHz |
| 15 | 0x8000 | stop | Stop button or stop frame. Also set after every switch-on |

## 8. Neural network on the master

Contract, read from `isaaclab/source/mt6lab` on the day of writing: 29 inputs, 6 outputs, 100 Hz, ELU, no learned normalisation. The outputs are **motor** currents in the order left A, B, wheel, right A, B, wheel, where 1.0 means 15 A (legs) or 4.76 A (wheels) equivalent DC. The inputs hold **joint** angles and speeds.

The actor in `agents.py` has hidden layers of 128, 96 and 64, not two layers of 64.

| Network | Multiply-adds | RAM | Time per run, estimated |
|---|---|---|---|
| 29-64-64-6 | 6,336 | 25 kB | 0.17 to 0.56 ms |
| 29-128-96-64-6 | 22,528 | 89 kB | 0.55 to 1.8 ms |

The estimate uses the [esp-dsp benchmark](https://docs.espressif.com/projects/esp-dsp/en/latest/esp32/esp-dsp-benchmarks.html): a 256-point float dot product takes 1,311 cycles in plain C at -O2 (5.1 per multiply-add) and 4,117 at -Os. The firmware is compiled with -O2 and copies the weights to RAM, because a 90 kB table does not fit the 32 kB flash cache. The console command `i` prints the measured time. A plain ESP32 is enough for this network.

Install a policy:

```
python firmware/tools/export_policy.py exported/policy.onnx
```

The script checks `mapping.json`, refuses untrained networks and the flip tasks that are marked simulation research only, runs 200 random inputs through the C++ code, compares them with numpy, and writes `src/master/policy_weights.h`. The master refuses weights that were made for other design values (`DESIGN_CRC`). The export was tried with a random network of the full size: largest difference 1e-6. No trained policy was available.

**Hinglish:** Neural network bas bahut saare multiply aur add hai. 22,528 multiply-add ESP32 ke liye lagbhag 1 millisecond ka kaam hai, aur hume har 10 millisecond mein ek baar chahiye. Isliye alag computer ki zaroorat nahi hai.

## 9. Optional bigger computer

Needed only for a camera, Wi-Fi logging or larger networks. Keep the 400 Hz loop, the limits and the stop logic on the ESP32 and let the computer send targets.

- Link: UART at 921,600 baud on the free pins IO4 (RX) and IO13 (TX) of the master. Inputs as 29 int16 plus header and CRC are about 64 bytes, 0.7 ms. Outputs 16 bytes, 0.2 ms (calculated).
- Watchdog: no valid packet for 30 ms means fall back to the built-in balance controller.
- Supply: a separate 5 V buck behind F2. The 3 A buck of the robot has no reserve for a computer with load peaks.
- This link is a proposal. It is **not** in the firmware.
