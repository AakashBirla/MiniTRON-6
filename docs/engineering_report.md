# MiniTRON-6 engineering report

Revision B1. A 3D-printed, six-motor wheeled biped that looks like a half-size LimX TRON 1 and drives its legs from the body, as Mondo Robotics' Beni does.

![Finished robot, rendered from the CAD](../renders/30_finished_robot.png)

**Nothing in this report has been measured on hardware.** Each result carries one of these labels:

| Label | Meaning |
|---|---|
| Vendor | Printed by the manufacturer or seller |
| Calculated | Follows from geometry, CAD mass and the motor model |
| Simulation | Result of a physics simulation that was run for this project |
| Estimate | Engineering judgement or a handbook value |
| Unverified | Must be measured on the bench before you rely on it |

## 1. The result in one page

| Quantity | Value | Basis |
|---|---|---|
| Size, standing | 206 × 208 × 453 mm | CAD |
| Overall height range | 336 to 500 mm | Calculated |
| Mass | 3.62 kg | Calculated from CAD |
| Actuated joints | 6: hip pitch, knee pitch and wheel on each side | CAD |
| Peak joint torque, one leg motor | 1.76 N m for 0.3 s | Calculated |
| Standing | 2.8 A per knee motor, 8 W of motor heat | Calculated |
| Top speed | 5.9 m/s | Calculated |
| Jump, centre-of-mass rise | **55 mm** on a vertical rail | Simulation |
| Survivable drop | 100 mm on two wheels | Simulation |
| Battery time, balancing | about 54 min | Calculated |
| Cost of one robot | **₹59,131**, of which ₹16,597 still needs a local quote | Listed prices and allowances |

| Capability | Verdict | Reason | Basis |
|---|---|---|---|
| Self-balance | expected | LQR model recovers 30 deg pitch and a 7.5 N s push with real torque limits | calculated |
| Stand still | expected | 2.8 A in the knee motor, 8 W copper heat in total with the spring (154 W without) | calculated |
| Roll forward and back | expected | about 5.9 m/s top speed, 4.7 m/s2 | calculated |
| Turn | expected | differential wheel torque, sideways tipping starts at 3.2 m/s2 | calculated |
| Variable height | expected | 336 to 500 mm overall height | calculated |
| Squat | expected, time limited | deep crouch needs 7.4 A in the knee motors, above the 4 A continuous rating | calculated |
| Step (lift one leg) | only while rolling or for an instant | six joints have no hip roll, so the robot cannot shift its weight over one wheel. Single-leg stance is dynamic only | calculated |
| Small obstacles | expected, small | 9 mm kerb from standstill on wheel torque alone, more with speed and leg compliance | calculated |
| Jump | about 50 mm | 55 mm COM rise on a vertical rail at 15 A, 25 mm at 10 A. 100 mm and more is out of reach | simulation |
| Land | to 100 mm drop | 100 mm drop absorbed without hitting the knee stop (5.4 body weights), 150 mm hits the stop | simulation |
| Disturbance recovery | expected, limited | push up to 7.5 N s at the COM, uses 0.4 m of floor | calculated |
| Front or back flip | not possible with Design A | needs 88 mm rise, the robot has 55 mm. Simulation research task only | calculated |
| Get up after a fall | not proven | static reach check only, see results.json. Hand restart is the plan until a policy proves otherwise | calculated |

> **Hinglish:** Yeh robot balance karega, chalega, mudega, upar-neeche hoga aur chhota jump karega (lagbhag 55 mm). Flip aur 100 mm se bada jump is budget ke motors se nahi hoga. Woh sirf simulation mein research ke liye hai.

## 2. What comes from TRON 1 and Beni

**Outside: TRON 1.** The reference is LimX's published wheeled model WF_TRON1A (Apache-2.0), scaled by 0.499. No LimX mesh is used in the MiniTRON-6 CAD.

![Same scale, same camera: TRON 1 reference and MiniTRON-6](../renders/comparison_tron1.png)

| Proportion | TRON 1 | MiniTRON-6 |
|---|---|---|
| Width / height | 0.422 | 0.450 |
| Length / height | 0.401 | 0.448 |
| Wheel diameter / height | 0.280 | 0.275 |
| Hip height / height | 0.701 | 0.700 |
| Silhouette overlap | side view 81% | front view 62% |

The front view matches less well because TRON 1 has eight motors. Its two hip-roll joints do not exist here, so the space between legs and body looks different.

**Inside: Beni.** Three ideas are used: motors for hip and knee sit in the body, a spring helps the knee, and the wheel has its own motor. Beni's public documents do not disclose its gear ratios, belt layout or motor part numbers. The planetary modules and the rod linkage in this robot are therefore our own design, not a copy.

## 3. Leg architecture

All layouts were compared with the same link lengths, masses and motor. Holding heat is the copper loss of one leg at standing height.

| Layout | Leg inertia about the hip, g m² | Holding heat per leg, W | Compliance | Extra cost, ₹ (estimate) | Machining | Impact tolerance |
|---|---|---|---|---|---|---|
| Serial, knee motor on the knee | 47.8 | 52.9 | direct | 0 | low | poor |
| Serial, knee motor on thigh top with belt 1:1 | 41.3 | 52.9 | belt stretch | 1500 | medium | fair |
| Both in torso, belt to knee (codex A0 idea) | 40.6 | 77.2 | belt stretch, idlers | 2600 | medium | good |
| Five-bar, two hip motors, wheel motor at foot | 41.4 | 77.2 | extra pivots | 1800 | medium | good |
| Coaxial hollow shaft | 40.6 | 77.2 | direct | 5000 | high | good |
| CHOSEN: both in torso, double parallelogram + spring | 40.3 | 3.9 | rod bearings only | 3300 | medium | good |
| Same without spring | 40.3 | 77.2 | rod bearings only | 2800 | medium | good |

**Chosen: both leg motors in the torso, two parallelogram linkages to the knee, and a knee spring.**

- The leg stays light, so landings load the gears less.
- Motor B sets the angle of the shin against the *body*, not against the thigh. Hip and knee torque split over two motors.
- Without the spring this layout needs *more* holding current than a plain serial leg: 77 W against 53 W per leg. The spring turns that round, to 3.9 W. The spring is essential, not an accessory.
- Rods and small bearings do not slip or stretch the way a belt does, and every plate is cut from one 5 mm sheet.

| Drive type | Efficiency | Backlash | Cost for six, ₹ | Backdrivable | Why it was or was not used |
|---|---|---|---|---|---|
| Direct drive | 100 % | none | 9,000 motors only | best | Needs about 5 times the current |
| Belt, single stage | 95 % | low | about 6,000 more | very good | Wide pulleys, tensioners, long lead times in small quantities |
| **Printed planetary, 5.5:1** | **85 %** | 0.6° | about 8,000 with pinions and bearings | good | Compact, coaxial, printable. Wear is the open question |
| Cycloidal | 75 to 85 % | low | about 9,000 | fair | Many precise pins, vibration at speed |
| Commercial QDD (AK80-9) | about 90 % | low | about 430,000 | good | Works, but far outside the budget |

Values in this table are estimates, except the AK80-9 price, which is a listing at Robokits in India.

### Motor space and joint space

`tau_hip = tau_A + tau_B` and `tau_knee = tau_B`, with `w_A = hip speed` and `w_B = hip speed + knee speed`. Software that treats the two motors as independent hip and knee motors will push the leg the wrong way during fast movements. Every model and the firmware use this mapping.

## 4. Geometry, workspace and mass

![Dimensions](../renders/25_dimensioned.png)

- Thigh and shank 150 mm each, wheel diameter 127 mm, track 176 mm.
- Hip −11° to 70°, knee −126° to −13°. The shin angle against the body has its own limits, −72° to 10°.
- Wheel position from the hip: `x = −a sin h − b sin(h+k)`, `z = −a cos h − b cos(h+k)`. The inverse has a closed form, and the round-trip error over the workspace is 1e-16 m.
- The leg is singular when straight or fully folded. The knee limits stay 13° away from straight, and the smallest Jacobian determinant is 49 cm².

![Reachable wheel positions](../engineering/figures/workspace.png)

| Link | Mass, g |
|---|---|
| base link | 2222 |
| left thigh | 218 |
| left shank | 307 |
| left wheel | 174 |
| right thigh | 218 |
| right shank | 307 |
| right wheel | 174 |
| **Total** | **3620** |

The centre of mass is 266 mm above the floor when standing. Pitch inertia is 0.058 kg m² and yaw inertia 0.015 kg m².

## 5. The actuator

One module design is used six times. Only the current limit and the housing differ.

![Section through one module](../renders/22_gearbox_cross_section.png)

| Item | Leg module | Wheel module | Basis |
|---|---|---|---|
| Motor | 5010 360KV, 12N14P, 92 g, Ø50 × 26 mm | same | Vendor |
| Torque constant | 0.0265 N m/A | same | Calculated from KV |
| Winding resistance | up to 0.5 Ω | same | Unverified, upper bound from the vendor's propeller test |
| Inductance | about 50 µH per phase | same | Estimate, measure it |
| Rotor inertia | 220 g cm² | same | Estimate from the drawing |
| Peak current | 15 A for 0.3 s | 4.76 A | Design choice |
| Continuous current | 4 A | 4 A | Estimate from an assumed 8 K/W |
| Gear ratio | 5.5, sun 12, planet 21, ring 54, module 1 | same | CAD |
| Efficiency | 85 % | 85 % | Estimate for printed planets |
| Peak output torque | 1.76 N m | 0.59 N m | Calculated |
| Continuous output torque | 0.49 N m | 0.49 N m | Calculated |
| No-load output speed, 14.8 V | 101 rad/s | same | Calculated |
| Reflected rotor inertia | 6.7 kg cm² | same | Calculated |
| Backlash at the output | 0.6° | same | Calculated from tooth clearance |
| Encoder | MT6816, 14 bit, rotor side | same | Vendor |
| Driver | MKS ESP32 FOC Mega, 1 mΩ shunts | MKS ESP32 FOC V2.0 dual, 2 mΩ shunts | Unverified at these currents |

The vendor's own test table ends at 10.7 A and 3000 rpm. **15 A is our target, not a vendor rating.** That is why the first purchase is one motor, one driver and one gear set.

![Torque against speed](../engineering/figures/torque_speed.png)

### Why 5.5 to 1

| Ratio | Ideal jump, mm | Holding current, A | Holding heat per motor, W | Peak bus power, W | Lowest bus voltage, V |
|---|---|---|---|---|---|
| 4.5 | 66 | 2.6 | 3.3 | 616 | 12.0 |
| 5 | 73 | 2.3 | 2.6 | 643 | 11.8 |
| 5.5 | 79 | 2.1 | 2.2 | 671 | 11.6 |
| 6 | 85 | 1.9 | 1.8 | 686 | 11.5 |
| 6.5 | 91 | 1.8 | 1.6 | 686 | 11.5 |
| 7 | 97 | 1.6 | 1.3 | 686 | 11.5 |
| 8 | 107 | 1.4 | 1.0 | 686 | 11.5 |

"Ideal" ignores losses that the full simulation includes, which reaches about 70 % of these values. A higher ratio would jump higher and hold with less current. We stayed at 5.5 because a 12-tooth sun already is the smallest that avoids weak teeth with this bore, the 64 mm housing still fits between body and leg, and more ratio makes the leg stiffer against impacts. A 7:1 set is the third upgrade step.

### Encoder on the rotor or on the output?

| | Rotor side (chosen) | Output side | Both |
|---|---|---|---|
| Commutation for FOC | direct | impossible with 0.6° of backlash | direct |
| Resolution at the joint | 0.0040° | 0.022° | best |
| Sees backlash | no | yes | yes |
| Knows the joint angle at switch-on | no, must home | yes | yes |
| Extra cost for six | none | not usable alone | about ₹2,100 and new parts |

The robot homes against its crouch stops after every start. A second encoder is only worth it if homing becomes a nuisance.

### Gears

At 15 A each planet carries 23 N. The ABS planet tooth sees 6.5 MPa against an assumed 33 MPa static limit, and against an assumed 10 MPa fatigue limit the factor is only 1.5. Contact ratio is 1.32 at the sun and 1.82 at the ring. Strength is fine. Wear and heat of ABS teeth are **not proven**: inspect them after two hours and keep a printed spare set.

> **Hinglish:** Sun gear steel ka hai kyunki uske sirf 12 daant hain aur woh sabse zyada ghoomta hai. Planet aur ring ABS mein print hote hain. Agar planet ghis jaye to POM ya nylon wale lagao, yeh pehla upgrade hai.

## 6. Standing and the knee spring

![Holding heat with and without the spring](../engineering/figures/stance_heat.png)

| Pose | Height, mm | Knee torque, N m | From the spring, N m | Motor A, A | Motor B, A | Heat, W | Heat without spring, W |
|---|---|---|---|---|---|---|---|
| Stand | 453 | 1.21 | 0.87 | 0.3 | 2.8 | 8 | 154 |
| Crouch | 350 | 1.83 | 0.92 | 5.0 | 7.4 | 80 | 414 |
| Extended | 494 | 0.56 | 0.32 | 0.5 | 1.9 | 4 | 25 |

The motors can hold any hip height from 275 to 355 mm without time limit. The deep crouch is above the 4 A rating, so rest the legs on their stops there instead of holding them. The spring's shear stress is 838 MPa at full flexion, close to the 900 MPa we allow for music wire. Treat it as a wear part.

Standing on one leg: the leg motors could carry it at standing height (13 A), but the robot has no hip roll and cannot move its weight over one wheel. Stepping is only possible for an instant while rolling.

## 7. Driving and balance

| Quantity | Value |
|---|---|
| Acceleration, limited by wheel torque | 4.7 m/s², needs 25° of lean |
| Acceleration, limited by grip at µ = 0.8 | 7.8 m/s² |
| Steepest slope, continuous | 26° on wheel torque, less in practice because of grip and balance |
| Kerb from standstill | 9 mm |
| Sideways acceleration at which it tips | 3.2 m/s², or 1.3 m/s on a 0.5 m radius |
| Largest lean the balance model recovers | 30° |
| Largest push the balance model recovers | 7.5 N s at the centre of mass |

The balance numbers come from a planar pendulum with an LQR controller, real torque limits and 10 ms of delay. In the 3D simulator a hand-written controller stood for 20 s in all 16 randomized robots, and it failed in most of them when the delay was raised to 20 ms. **Keep the full loop from sensor to motor below 10 ms.**

## 8. Jumping, landing and flips

![Jump on the rail](../engineering/figures/jump.png)

| Case | Rise, mm | Takeoff, m/s | Wheel clearance, mm | Peak bus power, W | Lowest bus voltage, V |
|---|---|---|---|---|---|
| nominal: 15 A, 0.5 ohm, 14.8 V | 55 | 1.04 | 87 | 604 | 12.0 |
| optimistic: 15 A, 0.25 ohm, 16.8 V | 55 | 1.04 | 87 | 379 | 15.4 |
| pessimistic: 12 A, 0.5 ohm, 13.2 V | 37 | 0.85 | 63 | 397 | 11.2 |
| no knee spring | does not take off |  |  |  |  |
| reduced: 10 A | 25 | 0.70 | 47 | 287 | 13.6 |

The rail holds the body upright. A real jump also has to balance. A scripted jump of the free robot in PhysX rose about 35 mm, and none of four robots was still upright afterwards. A trained policy has to do better than that script.

| Target rise, mm | Takeoff, m/s | Energy, J | Air time, s | Mean push force, N | Force against available | Design A |
|---|---|---|---|---|---|---|
| 50 | 0.99 | 1.8 | 0.20 | 53 | 0.97 | yes, on the rail |
| 100 | 1.40 | 3.6 | 0.29 | 71 | 1.29 | no |
| 150 | 1.72 | 5.3 | 0.35 | 89 | 1.61 | no |
| 200 | 1.98 | 7.1 | 0.40 | 107 | 1.93 | no |

What limits the jump is motor torque, not battery voltage: halving the winding resistance changes nothing at 15 A, and 10 A gives only 25 mm.

| Drop, mm | Contact force, N | Body weights | Knee flexion, deg | Result |
|---|---|---|---|---|
| 50 | 139 | 3.9 | 84 | absorbed |
| 100 | 193 | 5.4 | 104 | absorbed |
| 150 | 232 | 6.5 | 128 | hits the knee stop |
| 200 | 277 | 7.8 | 132 | hits the knee stop |

**Flips.** A flip needs about 88 mm of rise even with an optimistic estimate of the spin at takeoff. Design A reaches 55 mm. The flip environments exist for simulation research. Do not try one on this robot.

## 9. Heat and battery

- Thermal model: 8 K/W and 45 J/K per motor, both estimates. At 4.0 A the winding settles at 100 °C in a 35 °C room.
- Time to 100 °C from cold: 105 s at 8 A, 27 s at 15 A. One jump heats a motor by about 0.5 K.
- ABS softens near 100 °C. The firmware limits a motor long before that, and the motor cans are vented.

| Mode | Battery power, W | Runtime, min |
|---|---|---|
| balancing at stand height | 20 | 54 |
| driving 1 m/s at stand height | 23 | 46 |
| driving 2 m/s | 28 | 37 |
| holding the crouch | 92 | 12 |

The battery stores 22 Wh and 80 % is used. In the rail simulation a jump pulls the bus down to 12 V. The electronics are sized for the worst case, 58 A for 0.2 s at about 11 V. Landing energy mostly turns into winding heat. A brake circuit protects the 30 V driver transistors from the rest.

## 10. Strength

Load case: a 100 mm drop where **one leg takes the whole landing**, plus 15 % side load. Forces come from the simulated landing. Quadratic tetrahedra, two mesh sizes, linear static analysis.

| Part | Stress, 99.9 percentile, MPa | Deflection, mm | Safety factor along layers | Safety factor across layers |
|---|---|---|---|---|
| T01 Thigh beam, ABS | 14.1 | 3.09 | 2.3 | 1.6 |
| S01 Shin, ABS | 10.7 | 3.15 | 3.1 | 3.1 |
| B01 Torso side plate, ABS | 16.0 | 4.71 | 2.1 | 1.2 |
| L05 Shin lever, 6061 | 25.5 | 0.02 | 10.8 | metal |
| L01 Knee crank, 6061 | 28.9 | 0.01 | 9.5 | metal |
| A08 Output carrier, ABS | 5.3 | 0.02 | 6.2 | 4.2 |
| W01 Wheel rim, ABS | 5.1 | 0.76 | 6.4 | 9.2 |

- The torso side plate is the weakest part across its layers. Print it in one go without pauses, in a closed chamber, and look for white stress marks after every fall.
- An earlier version failed this check: the shin had a factor of 0.74 and the lower deck 0.74. Gussets, a foot under every motor can and cross ribs fixed that.
- Not covered: fatigue, creep in heat, bolt preload, poor layer bonding and impacts at an angle.

## 11. Printing in ABS

74 printed pieces from 28 files, about 1.47 kg of filament with supports and roughly 103 machine hours (estimate at 6 mm³/s). Everything fits a 220 × 220 × 250 mm bed.

- Closed chamber, bed 100 to 110 °C, nozzle 240 to 255 °C, 0.4 mm nozzle, 0.2 mm layers, fan off or below 20 %.
- Scale 1.006 for shrinkage, then correct it with `CAD/stl/TEST_fit_coupon.stl`.
- Holes for M3 inserts are 4.0 mm, clearance holes 3.3 mm, bearing seats 0.04 to 0.06 mm over size.

The full table per part is in the assembly manual and in `CAD/print_settings.csv`.

## 12. Simulation models

| Model | File | Use |
|---|---|---|
| Closed-loop linkage | `usd/MiniTRON6_closed_loop.usd`, `robot_description/mjcf/MiniTRON6_closed_loop.xml` | Shows the real rods, slow |
| Reduced tree | `usd/MiniTRON6.usd`, URDF, Xacro | Training and controllers |

The reduced tree replaces the rods by a hip and a knee joint and adds three things in software: the motor mapping, the coupling between the rotors, and the spring. Compared with the closed-loop model it deviates by about 1 to 1.5 % of joint travel at a 0.5 ms step, and by 2.9 % in PhysX at the 2.5 ms training step. Leaving out the rotor coupling raises that to 18 to 29 %. Not modelled: bearing play in the rods, bending of the printed parts and friction that depends on temperature.

## 13. Cost

| Group | Cost |
|---|---|
| Motors and drives | ₹27,633 |
| Control | ₹3,440 |
| Power and safety | ₹10,808 |
| Gearbox and joints | ₹7,679 |
| Structure | ₹5,709 |
| Fasteners | ₹2,611 |
| Shipping | ₹1,250 |
| **Total** | **₹59,131** |

The first brief set a limit of ₹50,000 with a target of ₹45,000. Design A is ₹9,131 above that limit. The limit was later relaxed. If the quotes for the ₹16,597 of open items come in 20 % higher, the total is ₹62,450.

**Design B, for 150 to 200 mm jumps and flips.** Four CubeMars AK80-9 leg drives alone cost about ₹287,000 in India. With wheel drives, a 6S battery and a stiffer structure the total is about ₹330,000 to ₹400,000 (estimate). It would be a new, heavier robot, not an upgrade of this CAD.

**Staged path**, in this order:

1. POM or nylon planet gears, about ₹2,700.
2. ODrive V3.6 boards for the legs, about ₹5,100 more, only if the Mega board fails its test.
3. A 7:1 gear set and 20 A, after the winding resistance is measured. Expected rail jump 80 to 95 mm.
4. A larger battery, because at 25 A and more the bus voltage collapses.

## 14. Open risks

| Risk | How bad | What settles it |
|---|---|---|
| The Mega driver may not survive 15 A | Design stops here | Bench test of one board, step 8 to 10 in the electronics guide |
| Winding resistance and heat are assumed | Jump height and continuous torque change | Four-wire measurement and a 20 minute run at 4 A |
| ABS planets wear or melt | New planets needed | Inspect after 2 h |
| Local prices for pinions and plates | ₹16,597 is not quoted | Three quotes per item |
| Free-standing jump lands badly | Falls, broken shells | Policy training, rope, foam mat |
| No joint-side encoder | Wrong homing gives wrong torque | Homing check in the firmware |

Recalculate everything with `python engineering/analyse.py`. The spreadsheet `engineering/MiniTRON_calculations.xlsx` holds the main formulas in a form you can change.
