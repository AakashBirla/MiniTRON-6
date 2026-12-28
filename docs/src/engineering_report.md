# MiniTRON-6 engineering report

Revision {{cfg['revision']}}. A 3D-printed, six-motor wheeled biped that looks like a half-size LimX TRON 1 and drives its legs from the body, as Mondo Robotics' Beni does.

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
| Overall height range | {{f"{1e3*R['kinematics']['total_height_min_m']:.0f} to {1e3*R['kinematics']['total_height_max_m']:.0f}"}} mm | Calculated |
| Mass | {{f"{R['mass_kg']:.2f}"}} kg | Calculated from CAD |
| Actuated joints | 6: hip pitch, knee pitch and wheel on each side | CAD |
| Peak joint torque, one leg motor | {{f"{R['actuator']['leg']['peak_Nm']:.2f}"}} N m for 0.3 s | Calculated |
| Standing | {{f"{ST['stand']['iB']:.1f}"}} A per knee motor, {{f"{ST['stand']['copper_W_total']:.0f}"}} W of motor heat | Calculated |
| Top speed | {{f"{R['wheels']['top_speed_mps']['14.8']:.1f}"}} m/s | Calculated |
| Jump, centre-of-mass rise | **{{f"{NOM['com_rise_mm']:.0f}"}} mm** on a vertical rail | Simulation |
| Survivable drop | 100 mm on two wheels | Simulation |
| Battery time, balancing | about {{f"{R['energy']['modes'][0]['minutes']:.0f}"}} min | Calculated |
| Cost of one robot | **{{inr(BUD['design_A_total'])}}**, of which {{inr(BUD['allowances'])}} still needs a local quote | Listed prices and allowances |

{{capabilities()}}

> **Hinglish:** Yeh robot balance karega, chalega, mudega, upar-neeche hoga aur chhota jump karega (lagbhag {{f"{NOM['com_rise_mm']:.0f}"}} mm). Flip aur 100 mm se bada jump is budget ke motors se nahi hoga. Woh sirf simulation mein research ke liye hai.

## 2. What comes from TRON 1 and Beni

**Outside: TRON 1.** The reference is LimX's published wheeled model WF_TRON1A (Apache-2.0), scaled by {{f"{TR['scale_applied']:.3f}"}}. No LimX mesh is used in the MiniTRON-6 CAD.

![Same scale, same camera: TRON 1 reference and MiniTRON-6](../renders/comparison_tron1.png)

| Proportion | TRON 1 | MiniTRON-6 |
|---|---|---|
| Width / height | {{f"{TR['tron1']['width_over_height']:.3f}"}} | {{f"{TR['minitron6']['width_over_height']:.3f}"}} |
| Length / height | {{f"{TR['tron1']['length_over_height']:.3f}"}} | {{f"{TR['minitron6']['length_over_height']:.3f}"}} |
| Wheel diameter / height | {{f"{TR['tron1']['wheel_dia_over_height']:.3f}"}} | {{f"{TR['minitron6']['wheel_dia_over_height']:.3f}"}} |
| Hip height / height | {{f"{TR['tron1']['hip_height_over_height']:.3f}"}} | {{f"{TR['minitron6']['hip_height_over_height']:.3f}"}} |
| Silhouette overlap | side view {{f"{TR['silhouette_iou']['side']:.0%}"}} | front view {{f"{TR['silhouette_iou']['front']:.0%}"}} |

The front view matches less well because TRON 1 has eight motors. Its two hip-roll joints do not exist here, so the space between legs and body looks different.

**Inside: Beni.** Three ideas are used: motors for hip and knee sit in the body, a spring helps the knee, and the wheel has its own motor. Beni's public documents do not disclose its gear ratios, belt layout or motor part numbers. The planetary modules and the rod linkage in this robot are therefore our own design, not a copy.

## 3. Leg architecture

All layouts were compared with the same link lengths, masses and motor. Holding heat is the copper loss of one leg at standing height.

{{architecture()}}

**Chosen: both leg motors in the torso, two parallelogram linkages to the knee, and a knee spring.**

- The leg stays light, so landings load the gears less.
- Motor B sets the angle of the shin against the *body*, not against the thigh. Hip and knee torque split over two motors.
- Without the spring this layout needs *more* holding current than a plain serial leg: {{f"{R['architecture'][6][2]:.0f}"}} W against {{f"{R['architecture'][0][2]:.0f}"}} W per leg. The spring turns that round, to {{f"{R['architecture'][5][2]:.1f}"}} W. The spring is essential, not an accessory.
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
- Wheel position from the hip: `x = −a sin h − b sin(h+k)`, `z = −a cos h − b cos(h+k)`. The inverse has a closed form, and the round-trip error over the workspace is {{f"{R['kinematics']['ik_error_m']:.0e}"}} m.
- The leg is singular when straight or fully folded. The knee limits stay {{f"{abs(cfg['limits']['knee'][1])*57.3:.0f}"}}° away from straight, and the smallest Jacobian determinant is {{f"{1e4*R['kinematics']['min_det_J_m2']:.0f}"}} cm².

![Reachable wheel positions](../engineering/figures/workspace.png)

{{masses()}}

The centre of mass is {{f"{1e3*R['com_stand_m'][2]:.0f}"}} mm above the floor when standing. Pitch inertia is {{f"{R['wheels']['Iyy']:.3f}"}} kg m² and yaw inertia {{f"{R['wheels']['Izz']:.3f}"}} kg m².

## 5. The actuator

One module design is used six times. Only the current limit and the housing differ.

![Section through one module](../renders/22_gearbox_cross_section.png)

| Item | Leg module | Wheel module | Basis |
|---|---|---|---|
| Motor | 5010 360KV, 12N14P, 92 g, Ø50 × 26 mm | same | Vendor |
| Torque constant | {{f"{cfg['motor']['kt']:.4f}"}} N m/A | same | Calculated from KV |
| Winding resistance | up to {{cfg['motor']['resistance']}} Ω | same | Unverified, upper bound from the vendor's propeller test |
| Inductance | about 50 µH per phase | same | Estimate, measure it |
| Rotor inertia | {{f"{1e7*cfg['motor']['inertia']:.0f}"}} g cm² | same | Estimate from the drawing |
| Peak current | {{f"{cfg['drive']['hip']['peak_A']:.0f}"}} A for 0.3 s | {{cfg['drive']['wheel']['peak_A']}} A | Design choice |
| Continuous current | {{f"{cfg['motor']['continuous_A']:.0f}"}} A | {{f"{cfg['motor']['continuous_A']:.0f}"}} A | Estimate from an assumed 8 K/W |
| Gear ratio | 5.5, sun 12, planet 21, ring 54, module 1 | same | CAD |
| Efficiency | 85 % | 85 % | Estimate for printed planets |
| Peak output torque | {{f"{R['actuator']['leg']['peak_Nm']:.2f}"}} N m | {{f"{R['actuator']['wheel']['peak_Nm']:.2f}"}} N m | Calculated |
| Continuous output torque | {{f"{R['actuator']['leg']['cont_Nm']:.2f}"}} N m | {{f"{R['actuator']['wheel']['cont_Nm']:.2f}"}} N m | Calculated |
| No-load output speed, 14.8 V | {{f"{R['actuator']['leg']['noload_rad_s']:.0f}"}} rad/s | same | Calculated |
| Reflected rotor inertia | {{f"{1e4*R['actuator']['leg']['rotor_inertia_out']:.1f}"}} kg cm² | same | Calculated |
| Backlash at the output | {{f"{R['gears']['at_15A']['backlash_deg']:.1f}"}}° | same | Calculated from tooth clearance |
| Encoder | MT6816, 14 bit, rotor side | same | Vendor |
| Driver | MKS ESP32 FOC Mega, 1 mΩ shunts | MKS ESP32 FOC V2.0 dual, 2 mΩ shunts | Unverified at these currents |

The vendor's own test table ends at 10.7 A and 3000 rpm. **15 A is our target, not a vendor rating.** That is why the first purchase is one motor, one driver and one gear set.

![Torque against speed](../engineering/figures/torque_speed.png)

### Why 5.5 to 1

{{ratios()}}

"Ideal" ignores losses that the full simulation includes, which reaches about 70 % of these values. A higher ratio would jump higher and hold with less current. We stayed at 5.5 because a 12-tooth sun already is the smallest that avoids weak teeth with this bore, the 64 mm housing still fits between body and leg, and more ratio makes the leg stiffer against impacts. A 7:1 set is the third upgrade step.

### Encoder on the rotor or on the output?

| | Rotor side (chosen) | Output side | Both |
|---|---|---|---|
| Commutation for FOC | direct | impossible with 0.6° of backlash | direct |
| Resolution at the joint | {{f"{360/16384/5.5:.4f}"}}° | 0.022° | best |
| Sees backlash | no | yes | yes |
| Knows the joint angle at switch-on | no, must home | yes | yes |
| Extra cost for six | none | not usable alone | about ₹2,100 and new parts |

The robot homes against its crouch stops after every start. A second encoder is only worth it if homing becomes a nuisance.

### Gears

At 15 A each planet carries {{f"{R['gears']['at_15A']['tooth_N']:.0f}"}} N. The ABS planet tooth sees {{f"{R['gears']['at_15A']['planet_MPa']:.1f}"}} MPa against an assumed 33 MPa static limit, and against an assumed 10 MPa fatigue limit the factor is only {{f"{R['gears']['sf_fatigue_planet']:.1f}"}}. Contact ratio is {{f"{R['gears']['at_15A']['contact_ratio_sun']:.2f}"}} at the sun and {{f"{R['gears']['at_15A']['contact_ratio_ring']:.2f}"}} at the ring. Strength is fine. Wear and heat of ABS teeth are **not proven**: inspect them after two hours and keep a printed spare set.

> **Hinglish:** Sun gear steel ka hai kyunki uske sirf 12 daant hain aur woh sabse zyada ghoomta hai. Planet aur ring ABS mein print hote hain. Agar planet ghis jaye to POM ya nylon wale lagao, yeh pehla upgrade hai.

## 6. Standing and the knee spring

![Holding heat with and without the spring](../engineering/figures/stance_heat.png)

| Pose | Height, mm | Knee torque, N m | From the spring, N m | Motor A, A | Motor B, A | Heat, W | Heat without spring, W |
|---|---|---|---|---|---|---|---|
| Stand | {{f"{1e3*ST['stand']['total_height_m']:.0f}"}} | {{f"{ST['stand']['knee_Nm']:.2f}"}} | {{f"{ST['stand']['spring_Nm']:.2f}"}} | {{f"{ST['stand']['iA']:.1f}"}} | {{f"{ST['stand']['iB']:.1f}"}} | {{f"{ST['stand']['copper_W_total']:.0f}"}} | {{f"{ST['stand']['copper_W_total_no_spring']:.0f}"}} |
| Crouch | {{f"{1e3*ST['crouch']['total_height_m']:.0f}"}} | {{f"{ST['crouch']['knee_Nm']:.2f}"}} | {{f"{ST['crouch']['spring_Nm']:.2f}"}} | {{f"{ST['crouch']['iA']:.1f}"}} | {{f"{ST['crouch']['iB']:.1f}"}} | {{f"{ST['crouch']['copper_W_total']:.0f}"}} | {{f"{ST['crouch']['copper_W_total_no_spring']:.0f}"}} |
| Extended | {{f"{1e3*ST['extend']['total_height_m']:.0f}"}} | {{f"{ST['extend']['knee_Nm']:.2f}"}} | {{f"{ST['extend']['spring_Nm']:.2f}"}} | {{f"{ST['extend']['iA']:.1f}"}} | {{f"{ST['extend']['iB']:.1f}"}} | {{f"{ST['extend']['copper_W_total']:.0f}"}} | {{f"{ST['extend']['copper_W_total_no_spring']:.0f}"}} |

The motors can hold any hip height from {{f"{1e3*ST['continuous_hip_height_range_m'][0]:.0f}"}} to {{f"{1e3*ST['continuous_hip_height_range_m'][1]:.0f}"}} mm without time limit. The deep crouch is above the 4 A rating, so rest the legs on their stops there instead of holding them. The spring's shear stress is {{f"{R['parts']['spring']['shear_MPa']:.0f}"}} MPa at full flexion, close to the {{f"{R['parts']['spring']['music_wire_allow_MPa']:.0f}"}} MPa we allow for music wire. Treat it as a wear part.

Standing on one leg: the leg motors could carry it at standing height ({{f"{ST['stand']['one_leg_iB']:.0f}"}} A), but the robot has no hip roll and cannot move its weight over one wheel. Stepping is only possible for an instant while rolling.

## 7. Driving and balance

| Quantity | Value |
|---|---|
| Acceleration, limited by wheel torque | {{f"{R['wheels']['accel_torque_limit']:.1f}"}} m/s², needs {{f"{R['wheels']['lean_for_accel_deg']:.0f}"}}° of lean |
| Acceleration, limited by grip at µ = 0.8 | {{f"{R['wheels']['accel_traction_limit']:.1f}"}} m/s² |
| Steepest slope, continuous | {{f"{R['wheels']['grade_cont_deg']:.0f}"}}° on wheel torque, less in practice because of grip and balance |
| Kerb from standstill | {{f"{R['wheels']['static_kerb_mm']:.0f}"}} mm |
| Sideways acceleration at which it tips | {{f"{R['wheels']['lateral_tip_mps2']:.1f}"}} m/s², or {{f"{R['wheels']['tip_speed_at_0p5m_radius']:.1f}"}} m/s on a 0.5 m radius |
| Largest lean the balance model recovers | {{f"{R['balance']['stand']['max_pitch_deg']:.0f}"}}° |
| Largest push the balance model recovers | {{f"{R['balance']['stand']['max_push_Ns']:.1f}"}} N s at the centre of mass |

The balance numbers come from a planar pendulum with an LQR controller, real torque limits and 10 ms of delay. In the 3D simulator a hand-written controller stood for 20 s in all 16 randomized robots, and it failed in most of them when the delay was raised to 20 ms. **Keep the full loop from sensor to motor below 10 ms.**

## 8. Jumping, landing and flips

![Jump on the rail](../engineering/figures/jump.png)

{{rail()}}

The rail holds the body upright. A real jump also has to balance. A scripted jump of the free robot in PhysX rose about 35 mm, and none of four robots was still upright afterwards. A trained policy has to do better than that script.

{{targets()}}

What limits the jump is motor torque, not battery voltage: halving the winding resistance changes nothing at 15 A, and 10 A gives only {{f"{RAIL['reduced: 10 A']['com_rise_mm']:.0f}"}} mm.

{{drops()}}

**Flips.** A flip needs about {{f"{R['flips']['com_rise_needed_mm']:.0f}"}} mm of rise even with an optimistic estimate of the spin at takeoff. Design A reaches {{f"{NOM['com_rise_mm']:.0f}"}} mm. The flip environments exist for simulation research. Do not try one on this robot.

## 9. Heat and battery

- Thermal model: 8 K/W and 45 J/K per motor, both estimates. At {{f"{R['thermal']['continuous_A_for_100C']:.1f}"}} A the winding settles at 100 °C in a 35 °C room.
- Time to 100 °C from cold: {{f"{R['thermal']['seconds_to_100C']['8']:.0f}"}} s at 8 A, {{f"{R['thermal']['seconds_to_100C']['15']:.0f}"}} s at 15 A. One jump heats a motor by about {{f"{R['thermal']['jump_rise_K_per_motor']:.1f}"}} K.
- ABS softens near 100 °C. The firmware limits a motor long before that, and the motor cans are vented.

{{power()}}

The battery stores {{f"{R['energy']['energy_Wh']:.0f}"}} Wh and 80 % is used. In the rail simulation a jump pulls the bus down to {{f"{NOM['min_bus_V']:.0f}"}} V. The electronics are sized for the worst case, 58 A for 0.2 s at about 11 V. Landing energy mostly turns into winding heat. A brake circuit protects the 30 V driver transistors from the rest.

## 10. Strength

Load case: a 100 mm drop where **one leg takes the whole landing**, plus 15 % side load. Forces come from the simulated landing. Quadratic tetrahedra, two mesh sizes, linear static analysis.

{{fea()}}

- The torso side plate is the weakest part across its layers. Print it in one go without pauses, in a closed chamber, and look for white stress marks after every fall.
- An earlier version failed this check: the shin had a factor of 0.74 and the lower deck 0.74. Gussets, a foot under every motor can and cross ribs fixed that.
- Not covered: fatigue, creep in heat, bolt preload, poor layer bonding and impacts at an angle.

## 11. Printing in ABS

{{PRN['pieces']}} printed pieces from {{PRN['files']}} files, about {{f"{PRN['filament_g']/1000:.2f}"}} kg of filament with supports and roughly {{PRN['machine_hours_estimate']}} machine hours (estimate at 6 mm³/s). Everything fits a 220 × 220 × 250 mm bed.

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

{{groups()}}

The first brief set a limit of ₹50,000 with a target of ₹45,000. Design A is {{inr(BUD['over_limit'])}} above that limit. The limit was later relaxed. If the quotes for the {{inr(BUD['allowances'])}} of open items come in 20 % higher, the total is {{inr(BUD['plus20_on_allowances'])}}.

**Design B, for 150 to 200 mm jumps and flips.** Four CubeMars AK80-9 leg drives alone cost about ₹287,000 in India. With wheel drives, a 6S battery and a stiffer structure the total is about {{inr(round(BUD['design_B_low'], -4))}} to {{inr(round(BUD['design_B_high'], -4))}} (estimate). It would be a new, heavier robot, not an upgrade of this CAD.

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
| Local prices for pinions and plates | {{inr(BUD['allowances'])}} is not quoted | Three quotes per item |
| Free-standing jump lands badly | Falls, broken shells | Policy training, rope, foam mat |
| No joint-side encoder | Wrong homing gives wrong torque | Homing check in the firmware |

Recalculate everything with `python engineering/analyse.py`. The spreadsheet `engineering/MiniTRON_calculations.xlsx` holds the main formulas in a form you can change.
