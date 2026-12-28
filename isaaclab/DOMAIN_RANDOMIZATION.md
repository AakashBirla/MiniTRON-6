# Domain randomization

Ranges live in `source/mt6lab/uncertainty.json`. Nominal values come from `design.json`. All draws are uniform.
The ranges are engineering estimates. No hardware measurement exists yet, so replace them once parts are on the bench.

## Drawn at every episode reset

| Quantity | Range | Nominal | Why this range |
|---|---|---|---|
| Spring rate | 0.90 to 1.10 x | 1000 N/m | Usual tolerance of catalogue extension springs is about 10 percent |
| Spring preload | 0.80 to 1.20 x | 18 N | Initial tension is less controlled than rate, and 1 mm of anchor error already adds 1 N |
| Battery open-circuit voltage | 13.2 to 16.8 V | 14.8 V | Empty to full charge, taken directly from `design.json` |
| Battery and wiring resistance | 0.8 to 1.8 x | 0.055 ohm | Resistance rises with age, cold and extra connectors, and rarely drops below nominal |
| Motor winding resistance | 0.4 to 1.0 x | 0.5 ohm | 0.5 ohm is an upper bound from a propeller test that includes ESC and lead losses |
| Motor strength, per motor | 0.87 to 1.04 x | 1 | Covers torque constant spread and a gearbox efficiency between about 0.74 and 0.88 (nominal 0.85) |
| Current loop time constant | 3 to 9 ms | 3 ms | 3 ms is the engineering assumption, and hobby drivers with slow filters are up to three times slower |
| Action delay | 0 or 10 ms | 0 | One policy period for inference and the motor bus. See the latency note below |
| Observation delay | 0 or 10 ms | 0 | One policy period for sensor reading and the return path |
| Gear friction, per motor | 0.7 to 1.3 x | 0.05 N m legs, 0.03 N m wheels | Printed gears vary with fit, grease and wear |
| Viscous drag, per motor | 0.75 to 1.25 x | 0.006 legs, 0.002 wheels, N m s/rad | Grease viscosity changes with temperature |
| Backlash, per motor | 0.3 to 1.6 x | 10.4 mrad | Nominal is 0.14 mm at both meshes. A print can be 0.1 mm tighter or looser, and rod pins add play |

## Drawn once per robot at start-up

| Quantity | Range | Nominal | Why this range |
|---|---|---|---|
| Torso mass | 0.93 to 1.07 x | CAD mass | Wiring, screws and infill are estimated in CAD |
| Leg and wheel mass | 0.91 to 1.09 x | CAD mass | Small printed parts have a larger relative error in infill and fasteners |
| Torso centre of mass, each axis | +-4 mm | CAD | Covers cable routing and CAD mass errors. It equals moving the 0.189 kg battery by about 45 mm, so it is generous |
| Leg and wheel centre of mass, each axis | +-2 mm | CAD | Half the torso value, because these parts hold no loose items |
| Tyre friction on the floor | 0.55 to 0.97 | 0.8 | Dusty laminate to clean rubber on wood. The sliding value is 0.91 times this |
| Restitution | 0.01 to 0.09 | 0.04 | Rubber tyres at low speed barely bounce |

## Drawn once per run

| Quantity | Range | Nominal | Why this range |
|---|---|---|---|
| Wheel radius | +-0.8 mm | 63.5 mm | Tyre and print tolerance. One value per run, since the cylinder is part of the shared asset |
| Terrain relief, RoughTerrain only | 2, 4, 6 or 8 mm, both ways | flat | Chosen by curriculum level. 8 mm is 13 percent of the wheel radius |

## Every step

| Quantity | Value | Why |
|---|---|---|
| Gyro noise | 0.018 rad/s (1 sigma) | Above the noise of common MEMS parts, to include vibration |
| Gravity direction noise | 0.009 (1 sigma) | About 0.5 degree of attitude error |
| Joint angle noise | 2.5 mrad (1 sigma) | Magnetic encoder noise plus linearity error at the motor, seen at the joint |
| Joint rate noise | 0.09 rad/s (1 sigma) | Differentiated encoder signal |
| Pushes | every 2.0 to 3.6 s, up to the task's `push` in `spec.py` | Hand contact and cable tugs. Curriculum stage 5 triples them |

## Latency note

The previous revision allowed a 20 ms action delay. This revision allows 10 ms, which makes training easier and
puts a requirement on the electronics. The reason is a simulation result: with a fixed 20 ms action delay the
hand-written balance controller loses most robots within seconds, while it holds all of them at 0 and 10 ms. See
the balance table in `validation/lab_checks.md`. If the real command path is slower than 10 ms, set
`action_delay_ticks` back to 2 before training, or run the leg position loops on the motor drivers.

## Not randomized

- Gear efficiency is the same when driving and when braking. Real gears help braking, so the simulated landing torque
  is on the low side.
- Housing flex, sensor mounting angle and gyro bias are not modelled.
- Backlash is a short loss of torque after each reversal, computed from the free rotor's travel. It is not a second
  contact in the gear train.
