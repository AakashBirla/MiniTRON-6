# MiniTRON-6

A 3D-printed wheeled biped with six brushless motors. It looks like a half-size LimX TRON 1 and drives its knees through rods from motors in the body, an idea taken from Mondo Robotics' Beni.

![MiniTRON-6](../renders/30_finished_robot.png)

| | |
|---|---|
| Size standing | 206 × 208 × 453 mm, {{f"{R['mass_kg']:.2f}"}} kg (calculated) |
| Joints | hip pitch, knee pitch, wheel, on each side |
| Expected skills | balance, drive, turn, change height, land from 100 mm, jump about {{f"{NOM['com_rise_mm']:.0f}"}} mm |
| Not possible | flips, jumps of 100 mm and more |
| Cost | {{inr(BUD['design_A_total'])}}, of which {{inr(BUD['allowances'])}} still needs a local quote |

**Status: designed and simulated, never built.** No policy has been trained. Nothing was tested on a GPU or in Isaac Sim. The [validation report](docs/validation_report.md) lists what passed and what is open.

> **Hinglish:** Sabse pehle sirf ek motor, ek driver board aur ek gearbox banao. Agar yeh 15 A ka test pass karta hai, tab baaki saman order karo. Poora BOM ek saath mat kharido.

## Where to start

| You want to | Open |
|---|---|
| See the robot and move the joints | `interactive_viewer/index.html` in a browser |
| Understand the design | [Engineering report](docs/engineering_report.md) |
| Buy parts | `BOM/MiniTRON_BOM.xlsx` |
| Print and build | [Assembly manual](docs/assembly_manual.md), drawings in `CAD/drawings/` |
| Wire and program it | [Electronics guide](electronics/ELECTRONICS_GUIDE.md) |
| Train it later | [RL guide](docs/rl_training_guide.md) |

PDF versions are in `docs/pdf/`.

## Commands

Linux, from the project folder. Commands marked *not run here* need hardware or software that was not available.

**1. Install the CAD and analysis tools** (Python 3.12, [uv](https://docs.astral.sh/uv/))

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python -r requirements.txt
source .venv/bin/activate
unset PYTHONPATH          # only if ROS 2 is sourced in this terminal
```

**2. Regenerate everything from `design.json`**

```bash
python scripts/generate_cad.py            # STEP, STL, 3MF, DXF, assembly, masses
python scripts/generate_drawings.py
python scripts/generate_urdf.py           # URDF and Xacro
python scripts/generate_mjcf.py
python scripts/generate_usd.py
python engineering/jump_sim.py
python engineering/finite_element.py
python engineering/analyse.py
python engineering/build_workbook.py
python scripts/print_settings.py
python scripts/render.py                  # 30 pictures, needs a display
python interactive_viewer/build_viewer.py
python BOM/build_bom.py
python scripts/run_checks.py
python docs/build_docs.py                 # needs Google Chrome for the PDFs
```

**3. Open the CAD assembly**

```bash
freecad CAD/assembly/MiniTRON6.step       # not run here, any STEP viewer works
```

**4. View the URDF**

```bash
source /opt/ros/jazzy/setup.bash
ros2 launch robot_description/view_urdf.launch.py              # RViz
ros2 launch robot_description/view_urdf.launch.py pose:=crouch
python -m mujoco.viewer --mjcf=robot_description/mjcf/MiniTRON6_reduced.xml   # with physics
```

**5. Generate the USD files**

```bash
python scripts/generate_usd.py            # writes usd/MiniTRON6.usd, .usda, _crouch.usd, _closed_loop.usd
```

**6. Install the Isaac Lab project** (training PC)

```bash
git clone https://github.com/isaac-sim/IsaacLab.git --branch v3.0.0 ~/IsaacLab-3.0.0
cd ~/IsaacLab-3.0.0
uv sync --extra ovphysx
uv sync --inexact --extra isaacsim        # optional, for Isaac Sim 6.2, not run here
export MINITRON=~/MiniTRON-6
uv pip install --python .venv/bin/python -e "$MINITRON/isaaclab"
source .venv/bin/activate && cd "$MINITRON"
```

**7. Open the robot in Isaac Sim** (*not run here*)

```bash
python scripts/preview_robot.py --nominal --backend isaacsim --viz kit
```

Or start `isaacsim` and open `usd/MiniTRON6.usd`.

**8. List the environments**

```bash
python scripts/list_envs.py --validate
```

**9. Run a simulation without training**

```bash
python scripts/check_env.py --balance 20 --device cpu
python scripts/preview_robot.py --nominal --viz newton_gl       # with a window, not run here
```

**10. Validate the environments**

```bash
python scripts/check_env.py --task MiniTRON-Jump-v0 --device cpu
python scripts/verify_lab.py --device cpu                       # everything, writes a report
```

**11. Start training later** (*not run, needs the flag on purpose*)

```bash
python scripts/train.py --stage 1 --num_envs 4096 --device cuda:0 --start_training
```

**12. Evaluate a policy**

```bash
python scripts/play.py --stage 1 --checkpoint <model.pt> --num_envs 256 --steps 3000
```

**13. Export to ONNX**

```bash
python scripts/export_policy.py --stage 1 --checkpoint <model.pt> --output exported/balance
```

Use the CAD environment (`.venv`) for steps 1 to 5 and the Isaac Lab environment for steps 6 to 13. They need different package versions.

## Folders

| Folder | Content |
|---|---|
| `design.json` | the one file with all dimensions, limits and motor data |
| `CAD/` | parametric source, STEP, STL, 3MF, DXF, drawings, assembly, print settings |
| `BOM/` | workbook, parts, suppliers, alternatives, cost summary |
| `engineering/` | calculations, jump simulation, FEA, spreadsheet, figures |
| `electronics/` | wiring, power board, CAN protocol, firmware, guide |
| `robot_description/` | URDF, Xacro, MJCF, meshes, ROS 2 launch file |
| `usd/` | USD files for Isaac Sim and Isaac Lab |
| `isaaclab/` | training environments, tests, randomization |
| `scripts/` | generators, checks, training entry points |
| `renders/`, `interactive_viewer/` | pictures and 3D viewer |
| `validation/`, `tests/` | results and tests |
| `archive/` | the first belt-drive design (A0), kept for reference |

To change the robot, edit `design.json` or `CAD/parametric_source/mechanism.py` and run step 2 from top to bottom.

## Licence

MIT, see `LICENSE`. TRON 1 is a product of LimX Dynamics and Beni of Mondo Robotics. This project is not connected with either company.
