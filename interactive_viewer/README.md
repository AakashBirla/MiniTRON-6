# MiniTRON-6 interactive viewer

Open `index.html` in a browser. It is one file and needs no network or server. It shows the revision B1 CAD; no hardware has been built.

Rebuild it after any CAD change (about 20 seconds, no network needed):

    .venv/bin/python interactive_viewer/build_viewer.py

The builder reads `design.json`, `CAD/assembly/parts.json`, `CAD/assembly/part_list.csv` and `CAD/components/*.stl`. If Node is installed it also compares the page's kinematics with `scripts/common.py` in seven poses and stops if they differ.

| Path | Purpose |
| --- | --- |
| `src/kinematics.js` | Port of `common.fk(aux=True)`, centre of mass, overall size |
| `src/viewer.js`, `src/template.html`, `src/style.css` | The page |
| `vendor/three.bundle.min.js` | three.js r188 with OrbitControls (MIT, see `vendor/THREE_LICENSE.txt`), bundled by esbuild from `vendor/three_entry.js` |

Notes

- Motion is kinematic only. There is no contact, gravity or motor model.
- Gears, shells, wheels and structure keep every CAD triangle. Bearings, screws, inserts and motors are simplified to within 0.05 mm, and the knee spring to within 0.1 mm.
- The hip and knee sliders also stop at the shin angle limit in `design.json`. The wheel has no limit; its slider covers one turn.
- Exploded offsets come from `generate_cad.explode()` in the standing pose.
- Masses are the CAD estimates in `parts.json`, not measurements.
- The page needs WebGL 2 and a browser from 2023 or later.
