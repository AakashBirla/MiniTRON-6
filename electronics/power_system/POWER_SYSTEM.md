# Power system

Numbers marked *calc* come from `power_budget.py` (output in `power_budget_output.txt`), which reads `design.json` and the CAD masses. *Datasheet* values carry a link. Everything else is an estimate or a design choice. No part of this board has been built or tested.

![Power diagram](../wiring/1_power.png)

## 1. What the battery has to deliver

| Case | Bus power | Battery current |
|---|---|---|
| Electronics only, disarmed | 6 W | 0.4 A |
| Standing | 18 W | 1.2 A |
| Slow driving | 33 W (estimate) | 2.2 A |
| Holding the crouch pose with the motors | 90 W | 6.1 A |
| Four leg motors at 15 A, 16.8 V rest voltage | 642 to 744 W | 47 to 58 A |
| Four leg motors at 15 A, 14.8 V rest voltage | 630 W | 58 A, bus drops to 10.9 V |

**Design pulse: 58 A for 0.2 s** *(calc)*. The master scales the leg currents when copper loss plus mechanical power would pass 600 W, so the pulse cannot grow with a fast movement.

Two results matter for the way you use the robot:

- **Crouch hold needs 7.4 A in each knee motor, continuous rating is 4 A.** Let the legs rest on their stops instead of holding the crouch with the motors. The I2t limiter cuts the current after a short time anyway.
- At the end of the pack (13.2 V) a full-power jump pulls the bus to 9.3 V. The drivers reduce the current from 11 V and stop at 9 V. Do not jump below about 14.4 V rest voltage.

## 2. Schematic

![Stop, precharge, relay and brake](../wiring/4_stop_precharge_brake.png)

Path of the motor current: battery, XT60, **F1**, relay contact **K1**, motor bus, one branch fuse per board. The logic has its own path **F2** and stays on when the motors are off, so the master can report why it stopped.

| Ref | Part | Why this value |
|---|---|---|
| F1 | 40 A ATO blade fuse and 12 AWG holder, in the battery lead | 58 A is 144 % of 40 A. The [Littelfuse ATOF table](https://static.chipdip.ru/lib/614/DOC034614307.pdf) allows 135 % for at least 0.75 s and 200 % for at least 0.15 s. A 30 A fuse would see 192 % and could open during a jump. Interrupt rating 1000 A, the pack can give about 250 A into a short *(calc)* |
| F2 | 3 A mini blade | Logic, 0.3 A typical |
| F3 to F6 | 15 A mini blade, one per leg board | Largest input current 14.2 A for 0.2 s *(calc)*. A shorted FET drives about 30 A through a motor winding. F1 would carry that for ever, F3 opens within 5 s |
| F7 | 7.5 A mini blade | Wheel board |
| F8 | 2 A mini blade | Short to minus in the stop and coil wires. It does **not** protect R1, see F10 |
| F10 | PTC resettable fuse RXEF065, 0.65 A hold, in series with R1 | A shorted bus draws only 2.7 to 3.8 A through R1. F8 may need minutes for that or never open. The PTC trips in 4 to 8 s *(calc)* |
| F9 | **3 A** mini blade | Opens when Q2 fails as a short, section 6. A 5 A fuse may never open |
| D4, D7 | 1N5822 | Block a reversed battery from the coil circuit, the sense line and the buck |
| D1 | 1N5822 | With STOP pressed the charged bus must not feed the relay coil through R1 |
| S1 | 22 mm latching push button, normally closed, 5 A DC at 24 V or better | Hardware stop |
| R1 | 3.9 ohm 10 W wire-wound cement, the same part as R5 | Section 4. With a shorted bus it takes 28 to 57 W until F10 trips: 218 J, 70 to 78 % of its 5 s limit *(calc)*. A 7 W part would be at 100 to 112 % |
| K1 | 40 A mini ISO relay, 12 V coil, make contact, **with a data sheet** | See section 3 |
| R2 | 22 ohm 2 W | Keeps a 12 V, 90 ohm coil at 13.5 V when the pack is full and at 8.8 V when the bus sags to 11 V *(calc)* |
| D2, D3 | 1N4007 and a 15 V zener (1N4744A, or ZMM15V) across the coil | A plain diode slows the release. The zener lets the current fall faster |
| Q1 | 2N2222A, 330 ohm at the base, 10 kohm to ground | 8 mA of base current for 150 mA of coil current. Without the master the coil stays off. The 40 V rating covers 16.8 V + 15.7 V from the clamp |
| C1, C2 | 1000 uF 35 V 105 degC low ESR | Section 5 |
| D6 | SMCJ18A | Fast spikes. Typical clamp value 29 V, just below the 30 V of the driver FETs |
| U2, U3 | LM393, TL431, R6 to R12 as drawn, 1 % resistors | Brake chopper |
| Q2, R5 | IRFZ44N, two 3.9 ohm 10 W wire-wound cement resistors in parallel = 1.95 ohm | Brake chopper, section 6 |
| Z1, R11 | 1N4742A, 330 ohm 0.5 W | 12 V supply for U2 and the gate of Q2 |
| U1 | MP1584EN buck module, 5 V, 3 A, 4.5 to 28 V in, at most 22 x 17 mm and 5 mm tall | Section 7. An LM2596 board does not fit under the stop button |
| Q3 | 2N2222A with 330 ohm, 1N4007 across the fan | Fan switch, IO26 |
| Q4 | 2N2222A with 1 kohm | Buzzer, IO27 |
| R3, R4, D5 | 75 kohm, 10 kohm 1 %, BAT85, 100 nF | Three dividers: battery IO36, bus IO39, stop line IO34. Ratio 8.5, 16.8 V gives 1.98 V |

### Size on the shelf

Layout of the CAD board, 42 x 88 mm. The origin is the board centre, x points forward, y to the left, all in mm.

| Part | Room | Centre x, y | Note |
|---|---|---|---|
| K1 | 28 x 28 x 25 | -6.5, -29 | mini ISO, without a socket. Solder the wires to its blades or use crimped 6.3 mm receptacles |
| F2 to F9 | 21.6 x 25 x 14 | -10, -0.8 | eight mini blade fuses in two rows, see below |
| R5, first half | 9.5 x 48 x 9 | 5.9, 19.6 | along y |
| R5, second half | 9.5 x 48 x 9 | 16.1, 19.6 | along y |
| R1 | 9.5 x 48 x 9 | 16.1, 19.6 | above the second half of R5, 2 mm of air between them |
| C1, C2 | 10 x 10 x 20 each | 14.6, -36 and -24 | |
| U1 | 17 x 22 x 5 | -10, 27 | under the body of the stop button. The 22 mm side goes along y |
| F1 | - | - | in the battery lead, not on the board |

These boxes do not overlap *(calc)*. The smallest gaps are 0.35 mm between fuses and R5 and 0.7 mm between the two halves of R5. Lay out the real parts before you solder:

- **The fuse field is tight.** Each fuse gets 10.8 x 6.2 mm, and a mini fuse itself is about 11 x 3.9 mm. A closed holder is 16.0 x 6.7 mm (Keystone 3588, [drawing](https://www.farnell.com/datasheets/1703973.pdf)), and none of the three clip types on that page fits eight times either. If your clips are larger, keep F2, F8 and F9 on the board: three such holders fit side by side. Put F3 to F7 as in-line mini fuse holders into the feed wires, close to the board. Room for the in-line holders in the torso is not checked in the CAD.
- The two R5 resistors may touch each other, they only work for moments. Their leads leave at the ends, 0.4 mm from the board edge, so bend them down at the body. The TE type SQZ has its pins below the body and avoids this.
- About 880 mm2 stay free for all small parts (Q1 to Q4, U2, U3, D1 to D7, F10, dividers, wires) *(calc)*. Nothing on the shelf has been test-fitted.
- The printed ABS shelf softens near 100 degC. The resistors warm up by less than 30 K as a whole even in the fault cases (218 to 234 J at about 8 J/K, estimate), but a wire element is hotter inside. Keep 2 mm of air below them.

## 3. Is a cheap 30 A automotive relay good enough?

**Not proven, so do not use one without a data sheet.**

| Relay | Published data | Verdict for 58 A, 0.2 s |
|---|---|---|
| TE Power Relay F4 (mini ISO, 40 A) | 60 A continuous at 23 degC, make 120 A, break 60 A, overload 2.0 x 40 A for 5 s, 3.5 x 40 A for 0.5 s, operate 7 ms, release 2 ms ([datasheet](https://www.farnell.com/datasheets/2262441.pdf)) | Yes, with reserve |
| TE V23134J1052D642 | listed with 70 A, 12 V, 90 ohm coil, in stock ([DigiKey India](https://www.digikey.in/en/products/detail/te-connectivity-potter-brumfield-relays/V23134J1052D642/5399512), 28 Dec 2026). Data sheet not opened | Suitable by its rating. Check size and terminals first |
| Songle SLD | 40 A at 14 V DC, no overload table ([datasheet](https://www.piekarz.pl/pdf/19575)) | Not proven |
| Unbranded "30 A 12 V" cube | none found | No |

The current itself would probably pass: 0.2 s is short. The risk is the contact **welding** when it closes on empty capacitors or opens under load. A welded stop relay looks normal until you need it. That is why the board has a precharge, why the firmware tests the contact after every stop, and why the relay needs a break rating.

A MOSFET switch would be smaller, but FETs usually fail as a short, which is the wrong direction for a stop. The relay is the better choice here.

## 4. Precharge (anti-spark)

The boards and the power board hold 4,578 uF. Closing the relay on empty capacitors would draw about 250 A.

- R1 = 3.9 ohm plus the PTC F10 (0.31 to 0.72 ohm) limits it to 3.8 A. Time constant 21 ms *(calc)*.
- The five driver boards already draw about 3 W while they boot. **With a 47 ohm resistor the bus never comes up**: the boards start, pull the voltage down and restart for ever. With 3.9 ohm and the PTC the bus settles at 85 to 90 % of the battery *(calc)*.
- The master closes K1 when the bus is above 80 % of the battery for 0.1 s. The remaining step gives about 50 A for 0.3 ms, below the 120 A make rating.
- If the bus falls below 85 % while K1 is commanded on, the contact is not really closed: fault.
- If the bus is shorted, R1 heats up and the master cannot switch it off. That is the job of F10. RXEF065: 0.65 A hold at 20 degC and 0.41 A at 60 degC, trips within 5.3 s at 3.25 A, 72 V ([Littelfuse RXEF sheet](https://store.comet.bg/download-file.php?id=28452)). The driver logic needs 0.20 to 0.27 A *(calc)*, so it does not trip in normal use. After a trip press STOP, find the short, wait a minute.

The XT60 plug sees only the logic branch when you connect the pack with STOP pressed. **Always plug in with STOP pressed**, then there is no spark.

**Hinglish:** Khaali capacitor battery ke liye short circuit jaisa hota hai. Precharge resistor pehle capacitor ko dheere bharta hai, phir relay band hota hai. Isse contact jalta nahi aur spark bhi nahi aata.

## 5. Bulk capacitance

| Item | Value |
|---|---|
| Already on the boards | 4 x 519 uF + 503 uF = 2,578 uF (from the official schematics) |
| Added: C1, C2 | 2,000 uF |
| Wiring energy at 58 A, 1 uH | 1.7 mJ, raises the bus by 22 mV *(calc)* |
| Ripple current per leg board in the pulse | about 7.5 A rms for 0.2 s *(calc)* |

The wires are short, so the added capacitors are not needed for spikes. They share the 25 kHz ripple current with the 470 uF capacitor on each Mega. Place them within 50 mm of the bus star and use low ESR types.

## 6. Overvoltage while braking

A braking motor pushes energy back into the bus. With the battery connected this only charges it: 129 W give 0.4 V more *(calc)*. The danger is a bus without a battery: relay open, fuse blown or plug pulled while the legs still move.

| Barrier | Level | Acts on |
|---|---|---|
| Driver firmware | 18.0 to 19.5 V | reduces braking current to zero |
| Brake chopper | on 18.6 V, off 17.8 V (18.1 to 19.1 V with 1 % parts) | burns up to 177 W in 1.95 ohm |
| TVS D6 | about 20 V and above | short spikes |
| Driver firmware | 21 V | fault, phases shorted: energy stays in the motor |
| FET rating | 30 V | must never be reached |

Largest braking power of all six motors at full speed: 129 W with the 0.5 ohm winding of `design.json`, 208 W if the winding has only 0.25 ohm. In the second case the firmware limit has to help the chopper. A coasting wheel motor makes at most 8.8 V, so a passive spin cannot raise the bus *(calc)*.

### Are two 10 W cement resistors enough?

**Yes, by calculation.** They only work without a battery, so the energy is limited to what is stored in the moving robot. The limits come from the [Yageo SQP sheet](https://www.tti.com/content/dam/tti-commons/supplier/yageo/ecom/yageo-sqp-nsp-cement-resistors-datasheet-specifications-ap.pdf): 4 x rated voltage for 1 s (16 x rated power, 10,000 times) and 2.5 x rated voltage for 5 s (6.25 x rated power). The TE SQ series allows 10 x rated power for 5 s.

| Pulse, both halves together *(calc)* | Energy | Time at 177 W | Each resistor | Limit of a 10 W part |
|---|---|---|---|---|
| Robot at 0.6 m/s (speed limit of the firmware), all rotors at full speed, 10 cm fall | 8.7 J | 49 ms | 89 W, 4.4 J | 160 W for 1 s |
| Same at 1.5 m/s | 12.1 J | 68 ms | 89 W, 6.1 J | |
| Runaway at 3.8 m/s | 34.4 J | 194 ms | 89 W, 17.2 J | F9 may open, then the driver limits protect the bus alone |

The real problem is a **shorted Q2 with the battery connected**. Then both resistors carry current until F9 opens:

| Battery | F9 = 5 A | F9 = 3 A, slowest fuse and 5 % resistor tolerance | Share of the limit, 10 W part | 7 W part | 5 W part |
|---|---|---|---|---|---|
| 16.8 V | up to 56 s, 3,800 J each | 0.5 s, 42 J each | 48 % | 68 % | 95 % |
| 14.8 V | up to 77 s | 1.8 s, 99 J each | 48 % | 68 % | 96 % |
| 13.2 V | up to 310 s | 3.4 s, 145 J each | 54 % | 78 % | 109 % |
| 12.0 V | **may never open**, 39 W each | 6.7 s, 234 J each | 75 % | 107 % | 150 % |

Opening times are the maximum values of the [Littelfuse 297 table](https://docs.rs-online.com/fc43/0900766b8002e90e.pdf) (600 s at 135 %, 5 s at 200 %, 0.25 s at 350 %), interpolated in between. So **3.9 ohm, 10 W and a 3 A fuse belong together**. With 4.7 ohm the fault current is too small for the fuse: at 13.2 V F9 can need 20 s. A normal pulse needs 6 A2s, the 3 A fuse melts at 9.4 A2s or more.

Rules: take wire-wound parts, not "fusible" ones. Set a bench supply never above 17 V when it can give more than 1 A: it would feed the chopper without end. When F9 has blown, the robot still works, but the chopper is dead. Check F9 every month.

Test the chopper alone with a bench supply limited to 0.5 A: raise the voltage slowly, D6 removed if your supply has no fine limit, and note where R5 starts to draw current.

## 7. Low-voltage supplies

| Load on the 5 V rail | Typical | Peak |
|---|---|---|
| Master ESP32, radio off | 90 mA | 160 mA |
| Radio, only in the Bluetooth build | 0 | 340 mA |
| Fan 40 mm | 150 mA | 200 mA |
| IMU, master CAN module, buzzer, LED (through the DevKit) | 30 mA | 120 mA |
| **Sum** | **270 mA** | **820 mA** |

**U1 is a small MP1584EN module, not an LM2596 board.** It sits under the body of the stop button, where only 22 x 17 mm and 5 mm of height are free. A usual LM2596 board is about 43 x 21 mm and more than 10 mm tall. The MP1584EN takes 4.5 to 28 V, and shops list the module with 22 x 17 x 4 mm (search results, not measured). The 0.27 A of normal use and the 0.82 A peak are far below the printed 3 A. That is wanted: one shop gives only 1.8 A as the usual current. Cover the module with Kapton tape, the contacts of the stop button are above it. Take a version with fixed 5 V if you find one, then no trimmer can be turned by accident. Set the output to 5.0 V **before** connecting the master. The 3.3 V for IMU and CAN come from the regulator of the DevKit (about 25 mA typical, 80 mA peak). Every driver board makes its own 3.3 V from the motor bus and supplies its encoder and CAN module with 25 to 80 mA (estimate).

These currents are estimates from typical part data. Measure the real one with the USB cable removed.

## 8. Battery and runtime

CNHL 4S 1500 mAh, 22.2 Wh, 80 % used: 17.8 Wh *(calc)*.

| Use | Average power | Time |
|---|---|---|
| Disarmed, electronics only | 6 W | 178 min |
| Standing | 18 W | 60 min |
| Slow driving (estimate) | 33 W | 33 min |
| Crouch held by the motors | 90 W | 12 min, but the motors overheat first |
| One jump every 5 s (estimate, 130 J each) | 44 W | 24 min |

58 A is 39C for this pack. The printed 120C is a marketing value. The 55 mohm used here is a cautious assumption for pack, plug and age: measure your pack with a charger that shows the resistance per cell. A pack above 100 mohm in total cannot feed a jump.

### Voltage limits

| Rest voltage | Per cell | Action |
|---|---|---|
| 16.8 V | 4.20 V | full |
| 15.2 V | 3.80 V | storage |
| 14.4 V | 3.60 V | last voltage for jumps (rule of thumb) |
| 13.2 V | 3.30 V | buzzer, `arm` refused, an armed robot sits down |
| 12.0 V | 3.00 V | damage begins. Nothing on the robot disconnects the pack at this point |

**The logic keeps drawing about 0.15 A when the motors are off.** A forgotten pack is empty in less than a day and then destroyed. Unplug it after every session and use a cell checker with a buzzer on the balance plug.

## 9. Current and voltage measurement

- Three voltages in the master (battery, bus, stop line) and the bus voltage in every driver.
- There is no battery current sensor. The master calculates the power from the commanded currents and measured speeds. An optional ACS758 or INA240 board fits on IO35 of the master (free ADC pin), the firmware does not read it.
- Compare the three voltages with a multimeter once. Differences above 3 % disturb the relay test.

## 10. Wires and connectors

| Path | Wire | Load | Check *(calc)* |
|---|---|---|---|
| Battery, F1, K1, bus star | 12 or 14 AWG silicone | 58 A, 0.2 s | 12 AWG: 1.6 mohm, 90 mV. 14 AWG: 2.6 mohm, 150 mV, 0.8 K per pulse. Amass recommends 12 AWG for the XT60 |
| Leg board feed | 18 AWG or thicker | 14.2 A, 0.2 s | 18 AWG: 107 mV, 0.3 K per pulse |
| Leg motor phases | 18 AWG or thicker | 12.2 A rms, 0.3 s | 18 AWG: 56 mV, 0.3 K per pulse |
| Wheel board feed | 18 AWG | about 7 A short | |
| Wheel motor phases | 20 AWG, extra flexible | 3.9 A rms | 25 mohm per wire, 97 mV |
| 5 V to master and fan | 22 AWG | 0.8 A | |

| Connector | Rating | Use |
|---|---|---|
| XT60 | 30 A rated, 60 A momentary, 0.55 mohm ([Amass data](https://mrsdprojects.ri.cmu.edu/2025teamb/wp-content/uploads/sites/84/2025/05/xt60.pdf)) | Battery. 58 A is at the limit: buy genuine parts, replace them when they turn brown |
| Screw terminals of the MKS boards | drawn as DB301V-3.5, listed with 7 A to 10 A and 18 to 24 AWG | **Not for the leg boards.** Remove them and solder the wires into the holes. For the wheel board they are enough |
| Mini blade fuse clips | 15 to 30 A types. 15 A clips have no reserve for F3 to F6 | F2 to F9 |
| JST-XH or locking Dupont | 3 A | 5 V, sense and control wires |

## 11. What happens when STOP is pressed

A two-wheeled robot cannot stop safely by losing power. It falls. Calculated for standing height, motors without torque:

- Phases shorted by the drivers or not, the legs fold to their stops in about 0.26 s and hit them at about 1 m/s, like a fall from 5 cm.
- A lean of 2 degrees becomes 20 degrees in about 0.4 s.

So there are two ways to stop:

| | Soft stop | Hard stop |
|---|---|---|
| Trigger | `sit`, short press of the ARM button, battery low | red button, driver fault, CAN loss, lean above 34 degrees |
| Reaction | legs go down to the crouch in 1 s while balancing, then torque off | torque off at once, relay open |
| Robot | sits, then tips slowly | falls from its present height |
| Use | always, when there is time | danger |

What the red button does, in order: relay coil and precharge lose supply (hardware, relay opens in a few ms) - the master sees the stop line drop and sends the stop frame within about 5 ms - the drivers switch to shorted phases while the capacitors still hold the bus (about 0.15 s, calculated for a 3 W load) - after that all FETs are off.

Rules that follow from this:

1. The first weeks: a cord from the roof rail to a stand above, loose, 2 cm longer than needed.
2. One person keeps a hand near the button. Reaching behind a falling robot is slow, so a hard stop is for a runaway, not for saving a fall.
3. Releasing the button does nothing by itself. The sequence is release, `clear`, `home`, `arm`. Homing is needed again because the drivers lost power and with it the turn count of the rotor.
4. If the bus is still above 5 V three seconds after pressing STOP, the contact is welded. The master reports fault 0x2000 and refuses everything. Replace the relay.

**Hinglish:** Yeh robot do pahiyon par balance karta hai, isliye power kaatne par woh girega hi. Aaram se rokna ho to `sit` use karo. Laal button sirf khatre ke liye hai. Button chhodne se robot kabhi apne aap chalu nahi hota.
