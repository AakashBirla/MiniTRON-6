# MiniTRON-6 project status

Revision B1, 28 December 2026. Designed and simulated, not built. No training was run.

## Done

| Area | Result |
|---|---|
| Architecture | Body-mounted planetary modules, double parallelogram to the knee, knee spring. Compared with six other layouts |
| CAD | 74 part types, 582 placed parts, STEP, STL, 3MF, DXF, drawings, exploded assembly, print settings |
| Calculations | `engineering/results.json`, spreadsheet, FEA of seven parts |
| Robot description | URDF, Xacro, three MJCF models, four USD files, ROS 2 launch file |
| Isaac Lab | 11 environments, 11-stage curriculum, checks, export, all on the CPU |
| Electronics | Power board, wiring, CAN protocol, firmware that compiles and passes its PC tests |
| BOM | 65 lines, suppliers, alternatives, Design B, upgrade path |
| Pictures | 30 renders, TRON 1 comparison, interactive viewer |
| Documents | Report, assembly manual, electronics guide, RL guide, validation report |

## Decisions

| Decision | Reason |
|---|---|
| New mechanism instead of the first belt-drive design (A0) | Belts, idlers and tensioners cost space and were hard to source. A0 is in `archive/` |
| Budget may exceed ₹50,000 | Decided by the project owner on 28 December 2026. Honest total is reported against the old limit |
| Rotor-side encoders only | Cheap and precise enough. The robot homes after every start |
| 15 A leg current, 1 mΩ shunts | Needed for the jump. Must be proven on one board first |
| Action delay limit 10 ms | At 20 ms most simulated robots fell |
| No GPU runs for now | Decided by the project owner. Everything is checked on the CPU |
| Flips are simulation research only | They need about 1.6 times the jump height this robot has |

## Open

1. Buy and test one motor, one Mega board and one gear set.
2. Measure winding resistance and torque constant, update `design.json`.
3. Get quotes for pinions, aluminium plates and springs.
4. Test in Isaac Sim and on a GPU when one is available.
5. Lay out the real power board parts on the 42 × 88 mm board. Find room for the in-line fuse holders.
6. Train, starting with stage 1.

## How to continue

All values come from `design.json`. After any change run the commands of README step 2, then `python scripts/run_checks.py` and `python scripts/verify_lab.py --device cpu`.
