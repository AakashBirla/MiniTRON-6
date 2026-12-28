# Wiring: pin maps, connectors, cables

Pins of the MKS boards come from the official schematics (Mega dated 2026/3/9, V2.0 dated 2024/11/15, [repository](https://github.com/makerbase-motor/MKS-ESP32FOC)). Your board can be a different revision. **Before you connect anything, check each used pin with a multimeter: board without power, one probe on the connector pin, the other on the pin of the ESP32 module.**

Drawings: `1_power`, `2_communication`, `3_leg_actuator`, `4_stop_precharge_brake`, each as SVG, PDF and PNG. `make_diagrams.py` draws them.

## 1. Leg board, MKS ESP32 FOC Mega (four pieces)

![Leg actuator](3_leg_actuator.png)

| Connector | Pin | ESP32 | Function in this robot |
|---|---|---|---|
| Power terminal | + | | bus plus through F3 to F6, solder |
| Power terminal | - | | bus minus star point, solder |
| Motor terminal | A, B, C | PWM IO32, IO33, IO25 | motor, any order, solder |
| U6, 6 pins, about 1.25 mm pitch | 1 | GND | encoder GND |
| | 2 | IO5 | encoder CSN |
| | 3 | IO18 | encoder SCK |
| | 4 | IO19 | encoder MISO |
| | 5 | IO23 | encoder MOSI |
| | 6 | 3.3 V | encoder VCC and HVPP |
| H1, 2 x 5 holes, 2.54 mm (solder a header) | 1 | GND | both thermistors |
| | 2 | IO34 | thermistor of the motor, 10 kohm to 3.3 V |
| | 3 | GND | CAN module GND, identity jumpers |
| | 4 | IO35 | thermistor of the FETs, 10 kohm to 3.3 V |
| | 5 | 3.3 V | CAN module and the two 10 kohm resistors |
| | 6 | IO21 | free |
| | 7 | IO17 | CAN module CTX (D) |
| | 8 | IO26 | identity bit 0 |
| | 9 | IO16 | CAN module CRX (R) |
| | 10 | IO27 | identity bit 1 |
| J1, SH1.0 5 pins | | IO22, IO18, IO19 | leave empty, shares SCK and MISO with U6 |
| J3, 1.25 mm 4 pins | | IO15, IO4 | leave empty |
| on the board | | IO12 | gate supply. Never pull it high at power-up: the ESP32 would not start |
| on the board | | IO39, IO36, IO13 | current A, current B, bus voltage |

Identity jumpers, read once at start:

| Board | IO26 to GND | IO27 to GND | Axis |
|---|---|---|---|
| Left A, hip | open | open | 1 |
| Left B, knee | yes | open | 2 |
| Right A, hip | open | yes | 3 |
| Right B, knee | yes | yes | 4 |

## 2. Wheel board, MKS ESP32 FOC V2.0 dual

| Connector | Pin | ESP32 | Function in this robot |
|---|---|---|---|
| Power terminal | +, - | | bus through F7. **No reverse-polarity protection on this board** |
| Motor terminal 0 | A0, B0, C0 | IO32, IO33, IO25 | left wheel motor |
| Motor terminal 1 | A1, B1, C1 | IO26, IO27, IO14 | right wheel motor |
| J5, SH1.0 5 pins | CS0 | IO22 | left encoder CSN |
| | SCL0 | IO18 | left encoder SCK |
| | SDA0 | IO19 | left encoder MISO |
| | GND, 3.3 V | | left encoder supply |
| J6, SH1.0 5 pins | CS1 | IO21 | right encoder CSN |
| | SCL1 | IO5 | right encoder SCK |
| | SDA1 | IO23 | right encoder MISO |
| | GND, 3.3 V | | right encoder supply |
| J2, 1.25 mm 4 pins | 1 GND | | |
| | 2 | IO15 | left encoder **MOSI** |
| | 3 | IO4 | right encoder **MOSI** |
| | 4 | 3.3 V | |
| J1, 1.25 mm 4 pins | 1 GND | | CAN module GND |
| | 2 | IO16 | CAN module CRX (R) |
| | 3 | IO17 | CAN module CTX (D) |
| | 4 | 3.3 V | CAN module supply |

All ten signal pins are used. There is no pin left for a wheel thermistor, so the wheel motors are protected by the I2t limit and a thermal model only. MOSI needs a wire from J2, because the two encoder sockets have only three signals. The schematic names M0 and M1, the print on the board says 0 and 1.

## 3. Master, ESP32 DevKit V1

| Pin | Function | Connection |
|---|---|---|
| VIN | 5 V supply | buck U1. **Do not connect USB and battery supply together** unless the board has a diode between them. Check your DevKit |
| GND | ground | power board star point |
| 3V3 | 3.3 V output | IMU, CAN module |
| IO17 | CAN TX | CTX of the SN65HVD230 |
| IO16 | CAN RX | CRX of the SN65HVD230 |
| IO21, IO22 | I2C SDA, SCL | IMU |
| IO36 (VP) | battery voltage | divider 75k over 10k |
| IO39 (VN) | bus voltage | divider 75k over 10k |
| IO34 | stop line | divider 75k over 10k, BAT85 to GND |
| IO25 | relay | 330 ohm to the base of Q1, 10 kohm to GND |
| IO26 | fan | 330 ohm to the base of Q3 |
| IO27 | buzzer, 5 V active type | 1 kohm to the base of Q4 |
| IO32 | ARM button to GND | internal pull-up |
| IO33 | brake chopper active, low = on | output of U2B, internal pull-up |
| IO2 | LED on the DevKit | state display |
| IO35 | free ADC input | optional current sensor |
| IO4, IO13, IO14, IO18, IO19, IO23 | free | |
| IO0, IO5, IO12, IO15 | strapping pins | leave open |

IMU: VCC to 3V3, GND, SDA, SCL, **AD0 to GND** (address 0x68). Mounting: parts side up, X arrow forward. If your module has to sit differently, change the one line in `src/master/imu.h`.

Some MPU-6050 modules have a small regulator on VCC. Feed those with 5 V from VIN, the I2C lines stay at 3.3 V only if their pull-ups go to the 3.3 V side. Measure SDA and SCL before connecting: they must not be above 3.4 V.

## 4. CAN module SN65HVD230

| Module | Goes to |
|---|---|
| 3V3 | 3.3 V of **its own** board |
| GND | GND of **its own** board |
| CTX (D) | TX pin of the ESP32. No crossing: TX to TX |
| CRX (R) | RX pin of the ESP32 |
| CANH | CANH of the neighbours |
| CANL | CANL of the neighbours |

120 ohm stays on the master module and on the wheel module. Remove it from the four others.

## 5. MT6816 module

| Module | Leg board U6 | Left wheel | Right wheel |
|---|---|---|---|
| VCC (+ HVPP) | 6 | J5 3.3 V | J6 3.3 V |
| GND | 1 | J5 GND | J6 GND |
| CSN | 2 | J5 CS0 | J6 CS1 |
| SCK | 3 | J5 SCL0 | J6 SCL1 |
| MISO | 4 | J5 SDA0 | J6 SDA1 |
| MOSI | 5 | J2 pin 2 | J2 pin 3 |
| OUT_A, B, Z | open | open | open |

Put 100 ohm in series with SCK at the driver end and 100 nF between VCC and GND at the encoder for the two long wheel cables. Clock is 4 MHz on the legs and 1 MHz on the wheels.

## 6. Connector table

| Place | Connector | Mating part to buy | Note |
|---|---|---|---|
| Battery | XT60 | XT60 female with 12 or 14 AWG tail | genuine Amass |
| Leg boards, power and motor | none, soldered | - | the screw terminals carry only 7 to 10 A |
| Leg boards, encoder | 6 pins, about 1.25 mm pitch | ready-made cable with six wires, **measure the pitch and the latch first** | not in the box of the board |
| Leg boards, H1 | 2 x 5 pin header 2.54 mm | crimped 2 x 5 housing | solder the header yourself |
| Wheel board, encoder | JST SH1.0 5 pins | two cables SH1.0-5P to PH2.0-5P 20 cm are in the box | cut the PH end, extend with flexible wire |
| Wheel board, MOSI and CAN | 4 pins 1.25 mm | two ready-made cables | not in the box |
| CAN modules | pin header or screw terminals | depends on the module | |
| Encoder modules | 2.54 mm holes | solder the wires, then hot glue as strain relief | no plug on the moving shin |
| Wheel motors | 3.5 mm bullet connectors | 6 pairs | in the torso, so a leg can be removed |

## 7. Cable lengths

Calculated from the CAD positions by `harness_lengths.py`, with 10 % extra and 45 mm for stripping and one repair. **Lay a string along the real path before cutting.** Lengths are per wire, one way. The table is also in `harness.csv`.

| Cable | Pieces | Wire | Length mm | Note |
|---|---|---|---|---|
| Battery XT60 to power board, + and - | 1 | 12 or 14 AWG silicone | 120 | 58 A pulse, 40 A fuse |
| Power board to leg board A, + and - | 2 | 18 AWG silicone or thicker | 100 | 14 A pulse each, soldered at the board |
| Power board to leg board B, + and - | 2 | 18 AWG silicone or thicker | 120 | as above |
| Power board to wheel board, + and - | 1 | 18 AWG silicone | 150 | 10 A short time for both wheels |
| Leg board A to hip motor, 3 phases | 2 | 18 AWG silicone or thicker | 140 | 12.2 A rms for 0.3 s, no moving joint |
| Leg board B to knee motor, 3 phases | 2 | 18 AWG silicone or thicker | 140 | as above |
| Leg board A to hip encoder, 6 cores | 2 | 26 AWG | 140 | SPI at 4 MHz, keep 20 mm away from the phases |
| Leg board B to knee encoder, 6 cores | 2 | 26 AWG | 140 | as above |
| Wheel board to wheel motor, 3 phases | 2 | 20 AWG extra flexible silicone | 670 | 3.9 A rms, crosses hip and knee |
| Wheel board to wheel encoder, 6 cores | 2 | 28 AWG extra flexible, twisted | 670 | SPI at 1 MHz, crosses hip and knee |
| CAN chain on the top tray, twisted pair | 5 | 26 AWG twisted | 90 | CANH and CANL only, no ground wire |
| Board to its CAN module, 4 cores | 5 | 26 AWG | 150 | 3.3 V, GND, TX, RX |
| Master to IMU, 4 cores | 1 | 26 AWG twisted | 80 | I2C at 400 kHz, as short as possible |
| Power board to stop button, 2 cores | 1 | 20 AWG | 90 | 3.8 A precharge pulse and relay coil |
| Power board to master, 8 cores | 1 | 26 AWG, 5 V and GND 22 AWG | 120 | 5 V, GND, 3 sense lines, relay, fan, chopper |
| Power board to fan, 2 cores | 1 | 26 AWG | 180 | 0.2 A |

### Hip and knee crossing

The wheel cable passes the hip (81 degrees of movement) and the knee (113 degrees of joint range). A tight wire breaks there after a few thousand steps.

- Clamp the cable 30 mm before and 30 mm after each axis, never on the axis.
- Free length between the clamps on top of the straight path: 51 mm at the hip, 71 mm at the knee.
- Route it over the axis, not around the outside of the joint, so that it twists more than it bends.
- Use silicone wire with many thin strands. PVC hook-up wire breaks.
- Move the leg by hand from stop to stop 20 times before you connect the battery and look for pinching at the drive rod, the crouch stop and the spring.
- Phase wires on one side of the channel, encoder cable on the other. Twist the three phase wires together.

The wheel phase wires add 2 x 22 mohm to a winding of about 500 mohm, and the encoder clock is only 1 MHz because of this length.
