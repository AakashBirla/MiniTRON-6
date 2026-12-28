"""Run every offline check in parallel and write validation/offline_checks.json. No simulator training, no GPU.

  python scripts/run_checks.py
"""
import json, os, re, shutil, subprocess, sys, time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]; PY = sys.executable
CHECKS = [  # name, command, pattern that holds the result, what it covers
 ('Project tests', [PY, '-m', 'pytest', '-q', 'tests'], r'\d+ passed.*|\d+ failed.*', 'Kinematics, linkage, spring, gears, calculation sheet, STL files, URDF, MJCF, USD, bill of materials'),
 ('Interference, nine poses', [PY, 'scripts/check_geometry.py'], r'not watertight.*', 'Exact solid overlaps, watertight meshes, bed size'),
 ('Floating parts', [PY, 'scripts/support_graph.py'], r'instances.*', 'Every part touches the rest of its assembly'),
 ('Robot description', [PY, 'scripts/check_description.py'], r'\d+ of \d+ passed', 'URDF, Xacro, MJCF and USD against CAD'),
 ('Reduced against closed-loop linkage', [PY, 'engineering/linkage_equivalence.py'], r'sine.*', 'Error of the training model'),
 ('Firmware logic on the PC', ['bash', 'electronics/firmware/test_host/run_tests.sh'], r'.*checks.*', 'Protocol, limits, state machines, controller, policy code')]
if shutil.which('check_urdf'): CHECKS.append(('ROS check_urdf', ['check_urdf', 'robot_description/urdf/MiniTRON6.urdf'], r'Successfully Parsed XML|.*error.*', 'Second URDF parser'))


def run(c):
    name, cmd, pat, what = c; t = time.time(); env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}; env['OMP_NUM_THREADS'] = '2'
    r = subprocess.run(cmd, cwd=ROOT, env=env, text=True, capture_output=True, errors='replace', timeout=600); out = r.stdout+r.stderr; m = re.findall(pat, out)
    bad = r.returncode != 0 or (name.startswith('Interference') and re.search(r'overlaps [1-9]', out)) or (name == 'Floating parts' and not re.search(r'islands \[\d+\]', out))
    return dict(name=name, covers=what, command=' '.join(str(x).replace(str(ROOT)+'/', '').replace(PY, 'python') for x in cmd), passed=not bad, result=(m[-1] if m else '').strip(), seconds=round(time.time()-t, 1), tail=out[-1500:] if bad else '')


if __name__ == '__main__':
    with ThreadPoolExecutor(4) as x: res = list(x.map(run, CHECKS))
    (ROOT/'validation/offline_checks.json').write_text(json.dumps(dict(time=datetime.now(timezone.utc).isoformat(timespec='seconds'), checks=res), indent=1)+'\n')
    for r in res: print('PASS' if r['passed'] else 'FAIL', f"{r['name']:38} {r['seconds']:6.1f} s  {r['result'][:110]}"); r['tail'] and print(r['tail'])
    sys.exit(not all(r['passed'] for r in res))
