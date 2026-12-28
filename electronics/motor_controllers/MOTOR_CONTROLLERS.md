# Motor controllers

*Verified* means read in a document from the manufacturer (linked). *Calculated*, *estimated* and *unverified* are named as such. Nobody has tested these boards at the robot's currents yet, so **the first Mega board is an experiment, not a finished part.**

## 1. What each motor needs

| Axis | Peak | Continuous | Iq amplitude at the peak |
|---|---|---|---|
| Leg A (hip), leg B (knee), 4 motors | 15 A DC for 0.3 s | 4 A DC | 17.3 A |
| Wheel, 2 motors | 4.76 A DC | 4 A DC | 5.5 A |

`design.json` counts equivalent DC current. An FOC driver works with the amplitude of Iq. I_dc = 0.866 x Iq.

## 2. Comparison

| Board | Price seen | For six axes | Fits 15 A peak? | Remarks |
|---|---|---|---|---|
| **MKS ESP32 FOC Mega, shunts changed to 1 mohm** | INR 2,714 ([robosap.in](https://robosap.in/product/mks-esp32-foc-mega-high-power-bldc-motor-driver-board-with-esp32-wroom-32d/), 15 in stock) | 4 pieces INR 10,856 | By calculation yes, **unverified** | ESP32, one motor, 30 V FETs, schematic published |
| **MKS ESP32 FOC V2.0 dual, shunts changed to 2 mohm** | INR 3,953 ([robosap.in](https://robosap.in/product/mks-esp32-foc-v2-0-dual-current-loop-board-for-simplefoc/), 27 in stock) | 1 piece for both wheels | Wheels only | Maker table: 6 A per motor, 12 A in total with good cooling |
| MKS ESP32 FOC V2.0 as delivered | same | - | No | 10 mohm shunts read to about 2.9 A, accurate to 1.6 A |
| MKS ODrive V3.6 dual | INR 7,988.60 (search page of robosap.in) | 3 pieces INR 23,966 | Designed for far more | INR 9,157 more than the chosen set. Board size and rating not checked here |
| MKS XDrive Mini | INR 5,856.34 (search page of robosap.in) | 6 pieces INR 35,138 | Yes by its class, data not checked | Encoder on the board, so the board has to sit on the motor shaft |
| ST B-G431B-ESC1 | INR 2,790.70, sold out, or INR 5,074 (prices given by the project lead, not checked here) | 6 pieces INR 16,744 or 30,444 | **Yes: 40 A peak with airflow, 60 V FETs, up to 6S** ([ST data brief](https://static.rapidonline.com/pdf/10-7054_v1.pdf)) | Best data of all. 30 x 41 mm, CAN on board, hall or encoder input. The MT6816 would connect through its A, B, Z outputs. The node firmware would have to be ported to the STM32 |

### Decision

4 x Mega and 1 x V2.0 dual: INR 14,809 plus shunts. It is the only set in stock that leaves room in the INR 50,000 budget, uses one processor family for all boards and has published schematics.

**Buy one Mega first** and run section 6. If it fails, the B-G431B-ESC1 is the next candidate for the legs. The CAN protocol of this project does not depend on the driver board.

### Risks

| Risk | Facts | What to do |
|---|---|---|
| 20 A is not confirmed anywhere | The shop page states no current. The schematic has AP30H80Q FETs, listed with 30 V, 70 A and below 6 mohm at 10 V ([LCSC](https://www.lcsc.com/product-detail/C2828592.html)), but board copper and cooling decide | Thermal test, one board first |
| Voltage margin | 30 V FETs, 16.8 V pack, brake chopper at 18.6 V | Never use 5S or 6S. Keep the chopper and the TVS |
| No overcurrent protection in hardware | FD6287T gate driver has no current input ([data](https://shop.mev-elektronik.com/wp-content/uploads/FD6287T.pdf)) | Software trip at 24 A, 15 A branch fuse |
| Screw terminals | Drawn as DB301V-3.5, listed with 7 to 10 A | Remove them and solder the wires |
| Different board revision | Schematic is dated 2026/3/9. The product photo prints "IO5" where the schematic has IO15 | Check pins with a multimeter first |

**Hinglish:** Yeh sasta board 20 A tak chalega ya nahi, iska koi official proof nahi hai. Isliye pehle ek board kharido, shunt badlo, test karo. Pass ho jaye tab baaki teen kharido.

## 3. Facts from the official schematics

Source: [makerbase-motor/MKS-ESP32FOC](https://github.com/makerbase-motor/MKS-ESP32FOC), branch `MKS-ESP32-FOC-Mega` commit 7c3b8b1 and branch `MKS-ESP32-FOC-V2.0` commit af31804.

| | Mega | V2.0 dual |
|---|---|---|
| PWM | IO32, IO33, IO25 | M0: IO32, IO33, IO25. M1: IO26, IO27, IO14 |
| Current sensors, phases A and B | IO39, IO36 | M0: IO39, IO36. M1: IO35, IO34 |
| Amplifier | INA240A2, gain 50, middle 1.65 V | same |
| Shunt | 10 mohm, marked R010 | 10 mohm, marked R010 |
| Bus voltage | IO13, 7.5k over 1k | same |
| M_EN, IO12 | switches the 10 V gate supply | same, shared by both motors |

Three consequences that are easy to miss:

1. **M_EN is not a normal enable pin.** It switches the converter that feeds the gate drivers. PWM at zero does not free the motor: the three low FETs turn on and short the phases, which brakes. The motor becomes free only when the gate supply has decayed, about 40 ms on the Mega and 100 ms on the V2.0 (estimate). Some maker examples use IO22 for this pin on the Mega. The schematic says IO12.
2. **The shop text for the V2.0 shows 1 mohm and 33 A in a picture, but schematic, sample code and photo show 10 mohm.** Read the marking on your board: R010 is 10 mohm, R001 is 1 mohm.
3. **The Mega has its reverse-polarity FET in the minus wire.** The signal ground of the board is not the battery minus. Do not join the grounds of two boards.

## 4. Shunt modification

### Which value

| Board | Shunt | mV per A | Accurate range (0.15 to 2.45 V) | End of the amplifier | Needed |
|---|---|---|---|---|---|
| Mega as delivered | 10 mohm | 500 | -3.0 to +1.6 A | 2.9 A | 17.3 A |
| **Mega** | **1 mohm** | 50 | -30 to +16 A | 29 A | 17.3 A = 2.52 V |
| V2.0, first plan | 5 mohm | 250 | -6.0 to **+3.2 A** | 5.8 A | 5.5 A = 3.02 V |
| **V2.0, recommended** | **2 mohm** | 100 | -15 to +8.0 A | 14.5 A | 5.5 A = 2.20 V |

The first plan, 5 mohm for +-6.6 A, looked only at the amplifier. The ESP32 ADC is specified up to 2,450 mV with 11 dB attenuation ([ESP-IDF v4.4.7](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/peripherals/adc.html)). Above that the curve bends, and with 5 mohm the positive peak lies near the end of the scale. **Order 2 mohm for the wheels.** If you only get 5 mohm, build `wheel_node_5m`, which cuts the wheel current to 3.8 A DC. 1 mohm works too: set `-DWHEEL_SHUNT_OHM=0.001f`.

### Parts

The shunts look like size **1206** (estimated from the shop photo: about 3.2 x 1.6 mm). Measure yours before you order. 1206, 1 mohm, 1 W, 1 % parts exist, for example Vishay WSLP1206 (`WSLP12061L000FEA`) or Stackpole `CSNL1206FT1L00`. Larger 2512 parts do not fit the pads. You need 2 per motor: 8 x 1 mohm and 4 x 2 mohm, plus spares.

### Procedure

Time: about 20 minutes per board. If you have never used hot air on small parts, pay a phone repair shop. Give them the board, the new parts and this page.

1. Photograph the board. The shunts are the two parts marked R010 between the FETs and the motor terminals, next to the INA240 chips.
2. Measure and write down with a multimeter, board without power: VIN to GND, each phase to VIN, each phase to GND.
3. Cover the plastic connectors and the ESP32 module with Kapton tape.
4. Preheat the board to about 100 to 120 degC from below. The copper planes take the heat away, a small iron alone does not work.
5. Add fresh leaded solder and flux to both ends of the shunt. Hot air 330 to 350 degC, lift the part with tweezers when it floats. Do not pull.
6. Clean the pads with solder wick. Thin, even solder on both pads.
7. Place the new part flat. Both ends must be fully wetted: **0.2 mohm of bad joint is a 20 % current error.** Marking on top.
8. Let it cool slowly, clean the flux with isopropyl alcohol. Flux residue next to the INA240 inputs causes offset.
9. Repeat the measurements of step 2. Phase values must be equal to each other and close to the old ones. A dead short to VIN or GND means solder under a part.
10. Write "1 mohm" or "2 mohm" on the board with a marker. Two boards with different shunts and the same firmware are dangerous: with the old shunts the board reads ten times too much and stays weak, but with new shunts and firmware for the old ones it would push ten times the current.

A millivolt check without the ADC: send 2.0 A from a bench supply through one phase output and the motor terminal side of the shunt and measure across it with the 200 mV range. 1 mohm must show 2.0 mV, 2 mohm 4.0 mV.

## 5. Current calibration, every board

Why: 1 A is only 50 mV on the Mega. The ESP32 datasheet allows an ADC error of about +-60 mV after its factory calibration, which would be 1.2 A. The firmware measures the zero at every start and stores one gain per phase and direction.

You need a bench supply with current limit and a DC clamp meter or a multimeter with a 10 A range in series with the phase.

1. Motor free, no gearbox load, supply 12 V with a 2 A limit. The supply current is much smaller than the phase current.
2. Serial monitor, 115200 baud: `bench`, then `i`. Both zeros must be 1,500 to 1,800 mV.
3. `align`. The rotor turns one electrical turn. The answer must be `ok`. The command also finds the direction of both current amplifiers.
4. Meter in series with **phase A**. `field A 0.5 2` holds a steady current for 2 s. With 0.25 ohm per phase 0.5 V gives about 2 A. Note the meter and the shown value.
5. Repeat with 1.0 V and 1.5 V, not above 6 A for longer than 2 s. Then with -0.5, -1.0 and -1.5 V.
6. gain = measured / shown, average of the points. Enter `gain A + 1.034` and `gain A - 1.021`. Values outside 0.7 to 1.4 are refused, because then the shunt or a joint is wrong.
7. The same with **phase B**.
8. `save`, restart, and repeat one point per direction. Error below 5 % is good enough.

Do not trust the range above 6 A until the torque test in section 6 agrees. Shunt and amplifier are linear, but the ADC bends above 2.45 V (16 A).

The stage after that: the current loop starts with P = 0.10 V/A and I = 470 V/(A s) for an assumed 0.25 ohm and 50 uH per phase. If the motor sings or the current shakes, halve both. Values are in `lib/mt6_node/src/axis.cpp`.

## 6. Test plan, one Mega first

Wheels and legs are not involved: one motor with its gearbox bolted to the table, encoder fitted, fan running, safety glasses. Stop at the first failed step.

| Step | How | Pass |
|---|---|---|
| 1. First power | Bench supply 12 V, limit 0.3 A, no motor | Below 0.1 A, 3.3 V present, no part gets warm |
| 2. Encoder | `i` while you turn the rotor by hand | Angle runs smoothly over 0 to 6.28, errors stay 0 |
| 3. Encoder linearity | Mark one turn in 8 parts on the rotor, read the angle at each mark | Less than 0.05 rad from the mark. A larger wave means the magnet is off centre |
| 4. Calibration | Section 5 | Gains 0.9 to 1.1 |
| 5. Both directions | `spin 1 2` and `spin -1 2` | Same speed within 10 %, opposite sign, Id near 0. Set `sign` if the joint turns the wrong way |
| 6. Low speed | `spin 0.3 3`, then higher in 0.1 A steps | It starts smoothly below about 1 A, no jumps of 51 degrees at the rotor (that would be a wrong pole-pair count or zero angle) |
| 7. Torque, small | 150 mm arm on the output presses on a kitchen scale, `pulse 4.6 0.3` | 4 A DC should give about 0.50 Nm = 0.34 kg on the scale |
| 8. Torque, up to the peak | `pulse 6`, `9`, `12`, `15`, `17.3`, always 0.3 s, both directions, on the LiPo with the 15 A fuse | 1.75 Nm = 1.19 kg at 17.3 A. A curve that flattens early means less current than shown or iron saturation |
| 9. Heat, short pulses | Ten pulses of 17.3 A, 5 s apart. Thermistor or thermal camera on the FETs and shunts | FETs below 80 degC, no smell, no colour change |
| 10. Heat, long | 4.6 A of Iq for 5 minutes with the fan in its final place | FETs below 80 degC, motor below 80 degC |
| 11. Stop | Pull the CAN plug while the motor runs under the master | Torque off within 25 ms, fault 0x0100 |
| 12. Low voltage | `spin 1 3` while you turn the bench supply down to 9 V | The current fades out between 11 and 10 V, the board does not restart |

Calculated loss of one Mega at the peak: 4.1 W in the bridge, 1.8 W in the polarity FET, 0.6 W switching, 0.3 W in the shunts, 6.8 W in total for 0.3 s. That is small for the copper of a 50 x 55 mm board, so the calculation says yes. Step 9 decides.

Step 10 needs a steady current without the master: use `field A 1.15 2` again and again, or wait until the master can command it. The `spin` command is limited to 3 A and 3 s on purpose.

Write the results into a table per board: serial number, shunts, gains, zero angle, temperatures. Board, motor and magnet stay together after that.

## 7. Encoder

MT6816 on SPI, facts from the [datasheet Rev 2.0](https://www.zagroselec.ir/stfiles/getappdocument/1/true/e502684e-80de-41cc-b220-f331621c8763.pdf):

- SPI mode 3. HVPP (pin 2) must be tied to VDD, otherwise the chip is not in SPI mode. The shop page of the module does not say whether this is done. Measure from HVPP to VCC: below 1 ohm is right.
- 14 bits per rotor turn, that is 0.07 mrad per count at the gearbox output.
- At least 30 mT at the chip. The datasheet recommends a 10 x 2.5 mm magnet. The planned 6 x 2.5 mm magnet gives a calculated 119 mT at the 1.2 mm gap of the CAD and 81 mT at 2 mm, so it is strong enough. Centre it within 0.3 mm.
- The magnet must be magnetised **across** its diameter. A normal disc magnet, magnetised through its thickness, does not work and gives fault 0x0002 or a jumping angle.

The encoder sits on the rotor, so the same reading repeats every 65.5 degrees at the joint. Hip and shin move 81 degrees. For 39 % of the range two joint positions fit one reading. That is why the robot homes against its crouch stops after every switch-on.

**Hinglish:** Encoder rotor par hai, joint par nahi. Rotor 5.5 baar ghoomta hai tab joint ek baar. Isliye switch-on ke baad robot ko nahi pata ki leg kis turn mein hai. Homing mein leg ko stop tak le jaate hain, wahan se ginti shuru hoti hai.
