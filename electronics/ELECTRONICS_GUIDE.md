# MiniTRON-6 electronics: builder guide

This guide takes you from loose parts to a robot that is ready for its first balance test. Read it once completely before you solder anything.

**Status: design only.** The circuits are calculated, the firmware compiles and passes its tests on a PC, and the balance controller works in a simulation. Nothing has been built or measured yet. Where the guide says "check", the check is needed, not optional.

| More detail in | Content |
|---|---|
| `motor_controllers/MOTOR_CONTROLLERS.md` | why these boards, shunt change, calibration, test plan |
| `power_system/POWER_SYSTEM.md` | fuse, relay, precharge, brake, runtime, stop behaviour |
| `communication/COMMUNICATION.md` | CAN frames, timing, fault codes, neural network |
| `wiring/PINMAPS.md` | every pin, connectors, cable lengths |
| `firmware/README.md` | programs, console commands, tuning |
| `parts_needed.csv` | shopping list with exact values, spares and prices. `price_basis` says where each price comes from: project BOM, page opened, shop search result or ESTIMATE. Shipping is not included, and DigiKey prices may come without tax |

## 1. How the electronics work

![Power](wiring/1_power.png)

A 4-cell LiPo battery feeds two paths.

- **Logic path, always on:** a 5 V converter runs the master ESP32, the motion sensor (IMU) and the fan.
- **Motor path, switched:** a 40 A fuse and a relay feed five driver boards. The red button at the back opens this path without any software.

Six motors are driven by five boards. Each leg board drives one motor, the wheel board drives two. A magnet on each motor shaft and a sensor chip above it tell the board the rotor angle, 16,384 steps per turn.

![Communication](wiring/2_communication.png)

The master reads the IMU 400 times per second, calculates how hard each motor has to push, and sends six numbers over a two-wire CAN bus. Each driver answers with angle, speed and current.

**Hinglish:** Isko insaan ki tarah samjho. Master ESP32 dimaag hai, IMU kaan ke andar ka balance sensor hai, CAN bus nerves hain, aur driver boards muscles ko control karte hain. Dimaag sirf bolta hai "kitna zor lagana hai", muscle khud dekhta hai ki utna zor laga ya nahi.

### Words you will meet

| Word | Meaning | Hinglish |
|---|---|---|
| FOC | way of driving a motor so that all current makes torque | current ko bilkul sahi angle par dena |
| Shunt | very small resistor for measuring current | current naapne wala chhota resistor |
| Precharge | filling the capacitors slowly | capacitor ko dheere bharna |
| Homing | moving to a known stop to learn the position | stop se position seekhna |
| I2t | heat budget of a motor | thodi der zyada current chalega, lambe time nahi |
| Regeneration | a braking motor gives energy back | brake lagane par motor generator ban jaati hai |

## 2. Safety

Read this before you order the battery.

**LiPo battery**

1. Charge only with a balance charger, 4S setting, 1.5 A, on a tile or metal tray, and stay in the room.
2. Never below 3.3 V per cell under rest, never above 4.20 V. Store at 3.8 V.
3. A pack that is swollen, dented or warm without load is finished. Keep it outside in a metal box and take it to a battery or e-waste dealer. Do not repair it.
4. Never cut both battery wires at once. The scissors make a short circuit: this pack can give more than 200 A.
5. Unplug the pack after every session. The master keeps running and would empty and destroy it within a day.

**Moving parts**

6. Leg motors reach 1.75 Nm at the joint. A folding leg pinches fingers. Wear safety glasses, tie back hair, no loose sleeves.
7. The robot stays on a cord or a stand until it has balanced for 20 minutes in total without a fault.
8. No hands between thigh and shin while the relay is closed.

**First power-up of anything**

9. Use a bench supply with a current limit, never the battery. A mistake at 0.3 A is smoke-free. The same mistake at 200 A is a fire.
10. Multimeter first, power second.

**Hinglish:** LiPo battery bahut current de sakti hai, isliye galti maaf nahi karti. Pehli baar hamesha bench supply se 0.3 A limit laga kar chalu karo. Battery sabse aakhri step hai.

## 3. Tools

- Soldering iron 60 W or more, leaded solder, flux, solder wick. Hot air station or a repair shop for the shunts
- Bench supply 0 to 20 V, 3 A or more, with adjustable current limit
- Multimeter with a 10 A range. A DC clamp meter makes the calibration easier
- LiPo balance charger, cell checker with buzzer
- Crimp tool for JST and Dupont contacts, heat shrink, Kapton tape
- USB cable with data wires, a laptop with PlatformIO
- Kitchen scale and a 150 mm arm for the torque test

## 4. Order of work

Do not build everything and then switch on. Build one part, test it, continue.

| Stage | Build | You may go on when |
|---|---|---|
| A | one Mega board: shunts, encoder, one motor | the 12 steps in `MOTOR_CONTROLLERS.md` pass |
| B | the other three Mega boards and the wheel board | each board is calibrated and labelled |
| C | power board | section 5 passes |
| D | master, IMU, CAN bus on the table | all five boards answer, no motor power |
| E | everything into the robot | section 6 passes |
| F | first movement and balance | section 7 |

**Buy only one Mega board for stage A.** Whether it carries the peak current is the largest open question of the whole design.

### One leg actuator

![Leg actuator](wiring/3_leg_actuator.png)

1. Glue the magnet on the rotor shaft, centred within 0.3 mm. It must be a magnet that is magnetised across its diameter.
2. Set the encoder board 1.2 mm above the magnet.
3. Check with a multimeter that HVPP and VCC of the encoder board are connected.
4. Solder power and motor wires directly into the board. The screw terminals are too weak for the leg boards.
5. Solder a 2 x 5 pin header into H1. Connect the CAN module, the two thermistors with their 10 kohm resistors, and the identity jumpers.
6. Put one thermistor on the motor windings with thermal epoxy, the other next to the FETs.
7. Write the position on the board: LEFT A, LEFT B, RIGHT A or RIGHT B.

## 5. Power board

![Stop circuit](wiring/4_stop_precharge_brake.png)

Build it on a prototype board with copper strips (2 mm2 or more) for the motor current. The thin tracks of a prototype board carry only the small signals.

Place the parts as in `power_system/POWER_SYSTEM.md`, "Size on the shelf". Four points decide whether it fits:

- U1 is a small **MP1584EN** module (5 V, 3 A, at most 22 x 17 mm and 5 mm tall). It sits under the body of the stop button. An LM2596 board does not fit there.
- R1 and the two halves of R5 are the same part: **3.9 ohm, 10 W, wire-wound cement**, 48 mm long. Three are needed, buy five.
- F9 is **3 A**. F10 is a PTC (RXEF065) in series with R1.
- Check your mini fuse clips against the fuse field first. If they are too wide, put F3 to F7 as in-line holders into the feed wires.

Test without the driver boards, bench supply at 14.8 V:

| Step | Supply limit | Do | Expect |
|---|---|---|---|
| 1 | - | Multimeter from plus to minus, both directions, STOP pressed and released | no short |
| 2 | 0.1 A | Supply on, STOP pressed | only the buck U1 runs (MP1584EN module). Set it to 5.0 V, then connect the master |
| 3 | 0.5 A | Release STOP | bus rises to about 14 V in less than a second, relay silent |
| 4 | 0.5 A | On the master console: `i` | battery, bus and stop line agree with the multimeter within 3 % |
| 5 | 0.5 A | `clear` | one click, relay closed. `i` shows `relay 1` |
| 6 | 0.5 A | Press STOP | click at once. The bus falls below 5 V within 3 s when a 1 kohm load is connected |
| 7 | 0.5 A | Release STOP | nothing happens until `clear` |
| 8 | 0.5 A | Swap the supply wires on purpose, STOP released | current stays below 10 mA, no click |
| 9 | 0.5 A | Correct polarity, relay closed, raise slowly to 19 V | R5 (two 3.9 ohm 10 W cement resistors in parallel) draws current from about 18.6 V, stops near 17.8 V. Keep the 0.5 A limit and end the test after 30 s |

After step 9 check F9 (3 A) with the multimeter. In step 9 the TVS diode D6 can start to conduct near 20 V, so stop at 19 V. In step 6 without a load the capacitors hold their charge for minutes and the master will report a welded relay (0x2000). That is correct behaviour: use the 1 kohm resistor.

## 6. Bring-up in the robot

Robot on a stand, **wheels off the ground**, battery not yet connected, bench supply at 14.8 V.

**Before power**

- [ ] Resistance bus plus to minus above 1 kohm after the capacitors have charged from the meter
- [ ] CANH to CANL is 60 ohm. 120 ohm: one end resistor is missing. 40 ohm or less: resistors left on middle boards
- [ ] No connection between the minus terminals of two leg boards except at the star point, and none between their signal grounds
- [ ] Every leg moves by hand from stop to stop, no cable gets tight or pinched
- [ ] Fuses: F1 40 A, F2 3 A, F3 to F6 15 A, F7 7.5 A, F8 2 A, F9 3 A. F9 must not be larger: a 5 A fuse may never open when Q2 fails
- [ ] STOP pressed

**Logic only, supply limit 0.5 A**

- [ ] Plug in, LED of the master flickers fast (fault, stop bit)
- [ ] `i`: IMU 1 and zero 1 after two seconds without movement. Tilt the nose down: pitch gets positive. Lower the right side: roll gets positive
- [ ] Release STOP: the five driver boards start. `nodes` shows all six axes with age below 5 ms and state 5 (stopped)

**Relay closed, supply limit 1 A**

- [ ] `clear`: relay clicks, all nodes show state 1
- [ ] Turn each joint by hand. In `nodes` only the matching axis moves, with the right sign: folding the thigh backward and up makes q of A grow, moving the wheel backward makes q of B grow
- [ ] Turn each wheel forward: w is positive

If an axis has the wrong sign, repeat the `sign` step on that board. **A wrong wheel sign makes the robot accelerate into its fall.**

**First torque, supply limit 3 A**

- [ ] On each board in turn: `bench`, `spin 1 1`, then `spin -1 1`. The motor moves freely in both directions, no noise. For the legs hold the leg in the middle of its range
- [ ] Legs folded fully on their stops: `bench`, `home`, `save` on each leg board, restart

**Battery**

- [ ] Pack charged, cell checker plugged in, STOP pressed, then plug in. There must be no spark
- [ ] Release STOP, `clear`. Voltage on `i` equals the cell checker

## 7. First balance

Two people. One holds the cord, the other has the laptop and a hand near the STOP button. Soft floor, 2 m free space.

1. Robot on its wheels, fully folded, held upright by the handles. The body weight must rest on the crouch stops.
2. `clear`, then look at both legs: fully folded? Then `home`. After about one second the LED blinks faster (ready).
3. `gain pos 0`, `gain speed 0`.
4. Hold it upright within 9 degrees and type `arm`. It stands up in about one second. Keep your hands loosely around the handles and feel in which direction it pushes.
5. If it pushes **with** the fall: `disarm` at once, a wheel sign or the IMU direction is wrong.
6. Tune in the order of `firmware/README.md`, section 7. Save after each good step.
7. End with `sit`, hold the robot, then press STOP, then unplug.

Stop the session when a motor is above 60 degC, a cell is below 3.5 V, or you are tired.

The robot is ready for driving when it stands 5 minutes without help. Jumps come much later: they need a trained policy or a jump program, which do not exist for the hardware yet.

**Hinglish:** Pehle din ka goal sirf "khada rehna" hai. Chalna, mudna, jump sab baad mein. Agar robot girne ki taraf hi dhakka de raha hai to sign ulta hai, tuning se theek nahi hoga.

## 8. Why the robot needs homing after every stop

The encoder measures the rotor. The rotor turns 5.5 times for one turn of the joint, so the same reading comes back every 65 degrees. After power loss the board does not know in which turn it is. On the crouch stop there is only one answer.

Pressing STOP cuts the supply of the drivers, so homing is needed again. This takes about one second.

## 9. Everyday use

| Start | End |
|---|---|
| 1. Look for loose screws, rubbed cables, cell voltages | 1. `sit`, hold the robot |
| 2. STOP pressed, plug in | 2. Press STOP |
| 3. Fold the robot, hold it upright, release STOP | 3. Unplug the battery |
| 4. `clear`, `home`, `arm`. Or three long presses of the ARM button | 4. Cells back to 3.8 V for storage |

LED: slow blinking = disarmed, faster = ready, steady = armed, flicker = fault. Buzzer: one beep per second = battery low.

Calculated runtime: about 60 minutes standing, 30 minutes slow driving. Do not hold the crouch with the motors: it needs 7.4 A in the knee motors, and they are rated for 4 A.

## 10. Troubleshooting

`nodes` shows the fault number of each axis, `i` the number of the master. The full table is in `COMMUNICATION.md`, section 7.

| What you see | Likely cause | Check |
|---|---|---|
| Driver boards restart again and again, bus stays near 6 V | precharge resistor too large, or the PTC F10 has tripped | R1 must be 3.9 ohm, not 39 or 47 |
| Relay does not close after `clear` | bus below 80 % of the battery, or a fault is still there | `i`, F8, F10, R1, D1 |
| R1 gets hot right after releasing STOP | the motor bus is shorted, or Q2 is shorted | press STOP at once, measure bus plus to minus, then Q2 |
| Bus voltage climbs above 19 V while braking | brake chopper dead | F9 blown, then Q2 |
| Fault 0x2000 in the master | bus still charged 3 s after STOP: welded contact, or no load on the bus | measure across the relay contact without power |
| A node is "never heard" | CAN wires swapped, module without 3.3 V, wrong jumper so two boards have the same number | 60 ohm test, `i` on the USB port of that board shows its axis |
| All nodes disappear when the motors run | noise on CAN or encoder cables | twist the wires, keep distance from phases, check the end resistors |
| Fault 0x0001 encoder | broken wire, CS on the wrong pin, HVPP not at 3.3 V | `i`: angle and error count while turning by hand |
| Fault 0x0002 magnet | too far, or magnetised along its axis | gap 1 to 2 mm, try another magnet |
| `align` says FAILED | phase open, bad shunt joint, motor blocked, wrong pole pairs | resistance between the three phases must be equal |
| Fault 0x0008 at start | sensor zero is not near 1.65 V | shunt soldering, flux residue |
| Motor weak, current shown much too high | board still has 10 mohm shunts | read the marking, R010 = 10 mohm |
| Motor whistles or shakes at stand-still | current loop too aggressive for this motor | halve P and I in `axis.cpp` |
| Homing fails, 0x0800 | leg not on its stop, magnet slipped, robot held in the air | fold the legs, wheels on the ground, repeat |
| Robot stands but rolls away | balance angle not matched | `gain trim`, steps of 0.005 rad |
| Robot swings with growing amplitude | pitch gain too low or rate gain too low | raise `rate`, then `pitch` |
| Wheels buzz | rate gain too high, loose encoder magnet | lower `rate` by 20 % |
| Falls after some minutes | motor hot, I2t limit, battery low | `nodes`: temperature and I2t |
| Master restarts when the fan or motors start | 5 V drops | buck setting, 22 AWG wires, 470 uF at the master |

## 11. What is still open

- 15 A on the Mega board: calculated, never measured, no data sheet. Test one board.
- Winding resistance and inductance of the 5010 motor are assumptions of the project.
- The size of the shunts (1206) was estimated from a photo.
- The power board layout of the CAD (42 x 88 mm) has no overlaps, but no fuse clip with a drawing at hand fits eight times into the fuse field. See `POWER_SYSTEM.md`, "Size on the shelf". Lay the real parts out before soldering.
- The brake resistors and F9 were calculated from data-sheet limits, never loaded.
- Balance in a simulation does not prove balance on the floor.
