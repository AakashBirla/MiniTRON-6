"""Collect the deliverables in dist/. Run after docs/build_docs.py.  python scripts/package.py"""
import hashlib, shutil, sys, zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; DIST = ROOT/'dist'; NAME = 'MiniTRON6-'
SKIP = {'.venv', 'dist', '__pycache__', '.pytest_cache', '.ruff_cache', '.pio', 'logs', 'exported', 'outputs', '.git'}
ZIPS = {
 'Complete-Project.zip': ['.'],
 'Mechanical-CAD.zip': ['CAD', 'design.json', 'scripts/common.py', 'scripts/generate_cad.py', 'scripts/generate_drawings.py', 'requirements.txt', 'LICENSE'],
 'Printable-Parts.zip': ['CAD/stl', 'CAD/3mf', 'CAD/print_settings.csv', 'docs/pdf/assembly_manual.pdf'],
 'URDF-USD.zip': ['robot_description', 'usd', 'design.json', 'LICENSE'],
 'IsaacLab.zip': ['isaaclab', 'usd', 'design.json', 'engineering/mass_properties', 'robot_description/mjcf', 'robot_description/meshes', 'LICENSE', 'docs/pdf/rl_training_guide.pdf']+['scripts/'+s for s in ('common.py', 'generate_mjcf.py', 'geometry.py', 'check_env.py', 'deployment_preview.py', 'export_policy.py', 'list_envs.py', 'play.py', 'preview_robot.py', 'train.py', 'verify_lab.py')],
 'Mechanical-Renders.zip': ['renders']}
COPY = {'Indian-BOM.xlsx': 'BOM/MiniTRON_BOM.xlsx', 'Engineering-Report.pdf': 'docs/pdf/engineering_report.pdf', 'Assembly-Manual.pdf': 'docs/pdf/assembly_manual.pdf', 'Electronics-Guide.pdf': 'docs/pdf/electronics_guide.pdf', 'RL-Training-Guide.pdf': 'docs/pdf/rl_training_guide.pdf', 'Interactive-Viewer.html': 'interactive_viewer/index.html', 'Validation-Report.pdf': 'docs/pdf/validation_report.pdf'}


def files(p):
    p = ROOT/p
    if p.is_file(): yield p; return
    assert p.is_dir(), p
    for q in sorted(p.iterdir()):
        if q.name in SKIP or q.name.endswith(('.egg-info', '.pyc')) or q.is_symlink(): continue
        if q.is_dir(): yield from files(q.relative_to(ROOT))
        else: yield q


def make(item):
    name, src = item; out = DIST/(NAME+name); seen = sorted({f for s in src for f in files(s)})
    with zipfile.ZipFile(out, 'w', zipfile.ZIP_DEFLATED, compresslevel=6) as z:
        for f in seen: z.write(f, 'MiniTRON-6/'+str(f.relative_to(ROOT)), zipfile.ZIP_STORED if f.suffix in ('.png', '.3mf', '.pdf', '.xlsx') else None)
    with zipfile.ZipFile(out) as z: assert z.testzip() is None
    return out, len(seen)


if __name__ == '__main__':
    DIST.mkdir(exist_ok=True); lines = []
    for n, s in COPY.items(): shutil.copy2(ROOT/s, DIST/(NAME+n))
    with ProcessPoolExecutor(4) as x: count = {o.name: c for o, c in x.map(make, ZIPS.items())}
    for f in sorted(DIST.glob(NAME+'*')): lines.append(f'{hashlib.sha256(f.read_bytes()).hexdigest()}  {f.name}'); print(f'{f.name:42} {f.stat().st_size/1e6:7.1f} MB', f'{count[f.name]} files' if f.name in count else '')
    (DIST/'SHA256SUMS.txt').write_text('\n'.join(lines)+'\n')
