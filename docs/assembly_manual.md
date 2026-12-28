# MiniTRON-6 assembly manual

For someone who has used a 3D printer, a soldering iron and hex keys before. Build and test **one actuator first**. Order the rest only when it works.

![Exploded view](../renders/14_exploded_assembly.png)

> **Hinglish:** Poora robot ek saath mat banao. Pehle ek motor module banao aur test karo. Agar woh 15 A par theek chalta hai, tab baaki paanch ke parts order karo. Isse paisa aur time dono bachega.

Side names are seen from the robot: +x is forward, left is +y. Part codes such as A12 are the file names in `CAD/stl`, `CAD/step` and the drawings in `CAD/drawings/MiniTRON6_drawings.pdf`.

**Status:** this order was derived from the CAD. All parts were checked for collisions in nine leg positions, but nobody has built the robot yet. If a step does not fit, stop and measure. Do not force it.

## 1. Tools

- Hex keys 2, 2.5, 3 mm with straight ends, small torque driver up to 2 N m if you have one
- Soldering iron with an M3 insert tip
- M4 tap and 3.3 mm drill for the plates, 3.0 mm reamer or drill, 3.2 mm drill
- Bench vice with flat soft jaws, calliper, kitchen scale
- Slow epoxy, contact cement, plastic-safe grease (PTFE or silicone), medium threadlocker

**Glue warning.** Anaerobic products such as threadlocker and bearing retainer can crack ABS. Use them only where metal meets metal and wipe off the rest. Where a bearing touches ABS, use a thin film of slow epoxy.

## 2. Order the metal parts

| Part | Qty | How | File |
|---|---|---|---|
| A12 motor plate | 6 | 5 mm 6061, laser or water jet, countersink four holes, tap two holes M3 | `CAD/dxf/A12_5mm_6061.dxf` |
| L01 knee motor crank | 2 | 5 mm 6061, tap the pin hole M4 | `CAD/dxf/L01_5mm_6061.dxf` |
| L02 hip bell crank | 2 | same, bore 37 mm for the 6805 bearing, tap both pin holes M4 | `CAD/dxf/L02_5mm_6061.dxf` |
| L03 drive rod, L04 thigh rod | 2 + 2 | same, bore 13 mm at both ends | `CAD/dxf/L03…`, `L04…` |
| L05 shin lever | 2 | same, bore 8 mm, countersink three holes, tap the pin hole M4 | `CAD/dxf/L05_5mm_6061.dxf` |
| A02 rotor pinion | 6 | EN8 steel, turned and hobbed or wire-cut, 12 teeth, module 1, 20° | drawing A02, `CAD/step/A02.step` |
| L10 knee sleeve | 2 | aluminium, 8 mm h7 × 29.6, bore 5.2 | drawing |
| L07, L12, S02 spacers | 6, 2, 2 | turned, or stacked M4 shims | drawing |
| L11 knee spring | 2 | music wire 1.2 mm, 9.2 mm outside, 1 N/mm, 18 N preload | drawing |

The hole distance of L04 must equal the distance between hip and knee axis (150.0 mm), and L03 must equal the distance between hip and knee motor (66.0 mm). Ask the shop for ±0.05 mm there. An error makes the linkage bind.

## 3. Print

1. Print `CAD/stl/TEST_fit_coupon.stl` first. Try a 6806 bearing (42 mm), a 608 (22 mm), a 623 (10 mm), a dowel, an M3 screw and an insert.
2. Correct the scale in the slicer. 1.006 is a starting value for ABS.
3. Print one actuator set: A04 × 3, A07, A08, A10, A11, A15.
4. After the actuator test, print the rest.

Slicer: ABS, 0.4 mm nozzle, 0.2 mm layers, 0.45 mm lines, 4 walls, 5 top and 5 bottom layers, nozzle 240 to 255 °C, bed 100 to 110 °C, closed chamber, part fan 0 to 20 %. The STL and 3MF files already lie the right way up.

<div class="wide" markdown="1">

| File | Part | Qty | Infill | Walls | Supports | Brim | Height, mm | Filament each, g | Time each, h | Note |
|---|---|---|---|---|---|---|---|---|---|---|
| A04 | Planet gear 21T module 1 | 18 | 100% | solid | none | 5 mm brim | 10.8 | 3.0 | 0.4 | Teeth must be round and smooth, slow outer wall 30 mm/s |
| A07 | Rear planet carrier | 6 | 100% | solid | none | none | 3.4 | 5.1 | 0.3 | Flat |
| A08 | Output carrier | 6 | 100% | solid | tree supports | 5 mm brim | 24.0 | 15.6 | 1.4 | Posts up, solid |
| A10 | Gear housing with 54T ring | 6 | 60% | 4 | tree supports | 5 mm brim | 24.9 | 29.5 | 2.0 | Teeth vertical, seam between two teeth, slow outer wall |
| A11 | Motor can | 4 | 100% | solid | small, tree | 5 mm brim | 24.0 | 15.7 | 1.4 | Open side up |
| A15 | Encoder cap | 6 | 100% | solid | none | none | 5.7 | 5.8 | 0.4 |  |
| B01L | Torso side plate | 1 | 100% | solid | none | 5 mm brim | 9.6 | 44.7 | 2.3 | Flat, largest side on the bed |
| B01R | Torso side plate | 1 | 100% | solid | none | 5 mm brim | 9.6 | 44.7 | 2.3 | Flat, largest side on the bed |
| B02 | Lower deck and battery cradle | 1 | 100% | solid | tree supports | 5 mm brim | 24.2 | 68.5 | 3.7 | Cradle up |
| B03 | Electronics frame | 1 | 80% | 4 | tree supports | 5 mm brim | 62.5 | 44.5 | 3.7 | Top tray on the bed, posts up |
| B04 | Power shelf | 1 | 100% | solid | none | 5 mm brim | 8.6 | 12.8 | 0.8 |  |
| B05 | Nose shell with visor | 1 | 100% | solid | tree supports | 5 mm brim | 43.5 | 66.5 | 4.2 | Nose up, tree supports inside |
| B06 | Rear battery door | 1 | 100% | solid | none | none | 2.4 | 9.6 | 0.5 |  |
| B07 | Torso hood | 1 | 100% | solid | tree supports | 5 mm brim | 101.3 | 112.3 | 7.8 | Roof down on the bed |
| B08 | Roof rail | 2 | 100% | solid | none | 5 mm brim | 4.2 | 1.6 | 0.2 |  |
| B09 | Side handle | 2 | 60% | 4 | small, tree | 5 mm brim | 9.8 | 6.1 | 0.5 |  |
| B10 | Knee drive cover | 2 | 100% | solid | small, tree | none | 18.9 | 16.0 | 1.2 |  |
| B11 | Visor strip | 1 | 100% | solid | small, tree | 5 mm brim | 3.3 | 1.3 | 0.1 |  |
| B12 | Driver card plate, single boards | 2 | 100% | solid | small, tree | 5 mm brim | 65.9 | 11.3 | 2.3 |  |
| B13 | Driver card plate, dual board | 1 | 100% | solid | small, tree | 5 mm brim | 65.9 | 8.9 | 2.2 |  |
| S01L | Shin with wheel motor can | 1 | 40% | 4 | tree supports | 5 mm brim | 26.4 | 64.3 | 3.6 | Load runs along the layers |
| S01R | Shin with wheel motor can | 1 | 40% | 4 | tree supports | 5 mm brim | 26.4 | 64.3 | 3.6 | Load runs along the layers |
| T01L | Thigh beam | 1 | 55% | 4 | tree supports | 5 mm brim | 27.8 | 88.9 | 4.7 | Load runs along the layers |
| T01R | Thigh beam | 1 | 55% | 4 | tree supports | 5 mm brim | 27.8 | 88.9 | 4.7 | Load runs along the layers |
| T02L | Inner knee cheek | 1 | 100% | solid | none | 5 mm brim | 7.5 | 11.8 | 0.7 |  |
| T02R | Inner knee cheek | 1 | 100% | solid | none | 5 mm brim | 7.5 | 11.8 | 0.7 |  |
| T03 | Hip drum cap | 2 | 100% | solid | small, tree | none | 9.2 | 13.7 | 0.9 |  |
| W01 | Wheel rim, split spoke | 2 | 100% | solid | tree supports | 5 mm brim | 28.5 | 85.9 | 4.6 | Hub face up, round tread seat |

</div>

Total: about 1.47 kg of filament and roughly 103 hours of printing (estimate). Buy two 1 kg spools.

After printing: remove supports, ream dowel holes to 3.0 mm, clear M3 holes with a 3.2 mm drill, brush the gear teeth. Check that A10 is round within 0.1 mm.

## 4. Heat-set inserts

152 inserts M3 × 5 × 4.5. Set the tip to about 230 °C, press slowly until flush, then hold a flat metal block on it until it is cool. A crooked insert will pull the plates out of line.

| Part | Inserts each | Where |
|---|---|---|
| A10 gear housing | 4 rear, plus 4 front for hip and knee modules | in the lugs |
| A08 output carrier | 3 in the posts, 6 in the front face | |
| A11 motor can | 2 | in the deck foot |
| T01 thigh | 3 outside, 3 inside | cap and cheek |
| S01 shin | 3 | behind the lever slot |
| B01 side plate | 5 for handle, hood and nose, 2 for the power shelf | |
| B02 lower deck | 8 in the side blocks, 4 in the posts | |
| B12, B13 card plates | 2 | in the feet, from below |

## 5. Actuator module, build six

![Actuator and housing](../renders/28_actuator_assembly.png)

![Section](../renders/22_gearbox_cross_section.png)

1. **Magnet.** Clean the rear end of the motor shaft. Glue the 6 × 2.5 mm diametric magnet A13 on it, centred within 0.3 mm. Let it cure.
2. **Pinion.** Put A02 on the front of the motor bell, four M3 × 8 countersunk screws, threadlocker. Turn the motor by hand and look at the pinion: it must not wobble more than 0.05 mm.
3. **Motor plate.** Screw the motor to A12 with four M3 × 8 countersunk screws from behind, threadlocker. The screws must not touch the windings. Check with a multimeter that no phase has contact with the plate.
4. **Planets.** Press two 623ZZ bearings into each A04, one from each side. Use a flat pin on the outer ring.
5. **Carrier.** Press three 3 × 18 dowels into A08. Slide the planets on. They must spin freely and have a little end play.
6. **Bearing.** Slide the 6806ZZ into A10 from the motor side until it touches the front lip. If it is loose, use a thin film of epoxy on the outer ring.
7. Push the journal of A08 with its planets through the bearing from the same side. Turn it so the teeth find the ring gear. A thin film of epoxy between the journal and the inner ring stops it from sliding back. **Without it only 0.9 mm of play keeps the carrier off the motor.**
8. Close the carrier with A07: three M3 × 8 countersunk screws into the posts.
9. Grease the teeth lightly.
10. **Close the module.** Hip and knee: A12 with motor, then A11, then A10. Four M3 × 35 screws from behind into the rear inserts of A10. Tighten crosswise, 0.6 N m. Turn the output while tightening: if it gets stiff, loosen, wiggle and repeat. For the wheel module the shin S01 takes the place of A11.
11. **Encoder.** Put the MT6816 board into the cap A15, chip toward the magnet. Fix the cap with two M3 × 10 screws. The gap between chip and magnet is 1.2 mm.

**Check each module before you go on**

- [ ] The output turns by hand in both directions without a tight spot
- [ ] Backlash at the output is below 1.5° (0.6° is the design value)
- [ ] The encoder angle runs smoothly through one motor turn
- [ ] One module passes the bench test in the electronics guide: 15 A for 0.3 s and 4 A for 20 minutes

## 6. Torso frame

![Chassis without shells](../renders/29_chassis_without_shell.png)

1. Put a hip module and a knee module into each side plate B01. The round nose of the housing goes through the plate. Four M3 × 10 countersunk screws per module, from outside.
2. Put the lower deck B02 between the side plates. Four M3 × 10 countersunk screws per side.
3. From the top of the deck, two M3 × 10 countersunk screws into the foot of each motor can. These eight screws stop the modules from rocking. Do not leave them out.
4. Lay the frame on a flat table. Both side plates must be parallel within 0.5 mm.

## 7. Legs

![Leg mechanism](../renders/24_leg_mechanism.png)

Build the left leg, then the mirrored right leg.

1. Press the 6805ZZ into the bell crank L02, and a 624ZZ into every eye of L03 and L04. These are metal joints, so bearing retainer is allowed.
2. Press one 608ZZ into the thigh T01 and one into the cheek T02.
3. **Crank.** Bolt L01 to the output of the knee module with six M3 × 12 screws. The six holes are not symmetric, so it fits only one way.
4. **Bell crank.** Slide L02 with its bearing on the hub at the back of the thigh. It must turn freely.
5. **Thigh.** Bolt T01 to the output of the hip module: four M3 × 20 from outside and two M3 × 12 countersunk.
6. **Drive rod.** Connect L01 and L02 with L03: M4 × 12 button screws, spacer L12 (2.8 mm) at the crank, L07 (1.5 mm) at the bell crank. Threadlocker.
7. **Shin.** Put the lever L05 into the slot of S01 with three M3 × 10 countersunk screws.
8. **Knee.** Place the shin between T01 and T02 with the sleeve L10 and the shim S02. M5 × 40 screw, two washers, nyloc nut. The screw clamps sleeve and inner rings only. The knee must fall by its own weight.
9. Close the cheek T02 to the thigh with three M3 × 12 countersunk screws.
10. **Thigh rod.** Connect L02 and L05 with L04. M4 × 12 with L07 at the top. At the bottom use the M4 × 22 with L07: its inner end also carries the spring.
11. **Test without the spring.** Move the leg by hand through its whole range. The shin must keep its angle to the body when only the thigh moves. Any tight spot means a wrong hole distance or a bent rod.
12. **Spring.** Hook L11 on the M4 × 22 and on the M4 × 16 anchor screw in the cheek. Wear glasses. Pull with pliers, not with fingers.
13. **Wheel module.** The shin is already its motor can: motor with A12 from inside, A10 outside, four M3 × 35.
14. Hip cap T03 with three M3 × 10, knee drive cover B10 with three M3 × 16.

## 8. Wheels

1. Cut the 6 mm rubber strip to 22.8 mm width. The bonded length at the strip's centre is about 380 mm. Cut both ends at 45°.
2. Roughen rim and rubber, contact cement on both, wait until dry to the touch, press on. Put the joint between two spokes.
3. Let it cure for a day. Spin the wheel in a drill and sand the tread round and slightly crowned.
4. Bolt the wheel to the wheel module with six M3 × 12 countersunk screws.

## 9. Electronics

![Electronics](../renders/17_electronics.png)

Follow the electronics guide. The mechanical order is:

1. Battery cradle on the deck, stop button in the rear of the hood, power board on the shelf B04. The body of the stop button sits above the left rear corner of the board, so nothing there may be taller than 5 mm. Keep the brake resistors 5 mm above the board and away from cables.
2. Shelf B04 to the side plates.
3. Two Mega boards on each card plate B12, the dual board on B13. The slots allow about 2 mm of error in the hole pattern, because it was read from pictures and must be checked on the real boards.
4. Cards on the deck, screws from below.
5. Frame B03 over the cards, with the fan, the master board, the IMU and the CAN modules on the tray.
6. The IMU must sit flat with its x axis forward. Its angle error goes straight into the balance.
7. Leg cables: through the channel in the thigh, with a loop at hip and knee. Move the leg through its full range and check that no cable gets tight.

![Battery](../renders/18_battery_placement.png)

These small screws have holes in the CAD but are not drawn there and not in the fastener list of the drawings:

| Place | Screws |
|---|---|
| Frame B03 on the deck posts, through the side windows | 4 × M3 × 8 into inserts |
| Card plates B12, B13, from below the deck | 6 × M3 × 8 into inserts |
| Power shelf B04 on the side plates | 4 × M3 × 14 into inserts |
| Driver boards on their plates | 20 × M3 × 8, cut their own thread in the plastic |
| Fan | 4 × M3 × 16 with nuts |
| Master and IMU boards | 8 × M2 × 6, cut their own thread |
| Battery door | 4 × M3 × 8, cut their own thread |
| Roof rails | 4 × M3 × 10 with nuts |
| Hood to nose, from above | 2 × M3 × 20, cut their own thread |

The CAN modules are held with double-sided foam tape.

## 10. Shells

Nose B05, hood B07, battery door B06, visor B11, roof rails B08 and handles B09. Fit them only after the electronics tests in section 6 of the electronics guide. The handles use four M3 × 16 screws, the shells M3 × 8 button screws.

To change the battery, open the rear door. Pull the XT60 plug after every session.

## 11. Torque values

| Screw | Into | Torque |
|---|---|---|
| M3 | brass insert in ABS | 0.5 to 0.6 N m |
| M3 | motor bell, motor base | 0.8 N m, threadlocker |
| M4 | tapped 5 mm aluminium | 1.5 N m, threadlocker |
| M5 with nyloc nut | knee | until the play is gone, then stop. The joint must turn freely |

These are usual values for the sizes and materials (estimates), not test results. Check all screws after the first hour and then every five hours.

## 12. Finished check

- [ ] Mass between 3.3 and 4.0 kg. The CAD says 3.62 kg
- [ ] Balance point: on a round bar under the wheels' axis in standing pose, the robot tips with equal ease to both sides
- [ ] Left and right leg reach both stops, no contact between rod and shin
- [ ] Both wheels touch a flat table at the same time
- [ ] The stop button opens the relay
- [ ] A safety rope is tied to both roof rails for the first weeks

## 13. Service

| When | What |
|---|---|
| After 2 h of running | Open one leg module, look at the planet teeth, renew the grease |
| After every fall | Side plates, shins and hip hubs: look for white marks and cracks |
| Every 10 h | Rod bearings, spring hooks, wheel screws |
| Every 3 months | Battery cell voltages, XT60 for brown spots |

A spare kit that saves weeks: 6 planets, 1 pinion, 1 motor, 2 springs, 10 bearings 623ZZ.
