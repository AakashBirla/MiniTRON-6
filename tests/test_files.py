"""CAD exports, robot description, USD and electronics files agree with design.json."""
import csv, json, re
import numpy as np, pytest, trimesh, yourdfpy, mujoco
from pxr import Usd, UsdPhysics
from common import ROOT, cfg, sides, axes, splitmat, model, fk, joints, REAL
STL = sorted((ROOT/'CAD/stl').glob('*.stl')); NAMES = {f'{s}_{a}_joint' for s in sides for a in axes}


@pytest.mark.parametrize('f', STL, ids=lambda f: f.stem)
def test_printable_part(f):
    a = trimesh.load_mesh(f); assert a.is_watertight and a.is_winding_consistent and a.volume > 0
    assert np.all(np.sort(a.extents[:2]) <= np.sort(cfg['geometry']['bed_mm'][:2])) and a.extents[2] <= cfg['geometry']['bed_mm'][2] and a.bounds[0][2] == pytest.approx(0, abs=.02)


def test_every_printed_part_has_step_stl_3mf():
    n = {f.stem for f in STL if not f.stem.startswith('TEST')}; assert n and n == {f.stem for f in (ROOT/'CAD/3mf').glob('*.3mf')}
    codes = {f.stem for f in (ROOT/'CAD/step').glob('*.step')}; assert n <= codes, n-codes


def test_part_list_counts_match_assembly():
    M = model(); count = {}
    for i in M['instances']: count[i['part']] = count.get(i['part'], 0)+1
    for r in csv.DictReader(open(ROOT/'CAD/assembly/part_list.csv')): assert count.get(r['code']) == int(r['qty']), r['code']


def test_urdf():
    r = yourdfpy.URDF.load(str(ROOT/'robot_description/urdf/MiniTRON6.urdf'), load_meshes=False); J = {j.name: j for j in r.robot.joints if j.type != 'fixed'}; assert set(J) == NAMES
    M = splitmat(); assert sum(l.inertial.mass for l in r.robot.links if l.inertial) == pytest.approx(sum(x['mass'] for x in M.values()), abs=1e-6)
    for n, j in J.items():
        a = n.split('_')[1]; d = cfg['drive'][a]; assert j.type == ('continuous' if a == 'wheel' else 'revolute'); assert j.limit.effort == pytest.approx(d['effort']*(2 if a == 'hip' else 1), rel=1e-4); assert j.limit.velocity == pytest.approx(d['speed']*(2 if a == 'knee' else 1))
        if a != 'wheel': assert [j.limit.lower, j.limit.upper] == pytest.approx(cfg['limits'][a])


def test_mjcf_kinematics():
    m = mujoco.MjModel.from_xml_path(str(ROOT/'robot_description/mjcf/MiniTRON6_reduced.xml')); d = mujoco.MjData(m); P = fk('crouch'); q = dict(zip((j[2] for j in joints()), list(cfg['poses']['crouch'])*2))
    for n, v in q.items(): d.qpos[m.joint(n).qposadr[0]] = v
    mujoco.mj_kinematics(m, d); b = d.body('base_link'); R = b.xmat.reshape(3, 3)
    for l in REAL: assert np.allclose(R.T@(d.body(l).xpos-b.xpos), P[l][1], atol=1e-9)


@pytest.mark.parametrize('f', ['MiniTRON6.usd', 'MiniTRON6.usda', 'MiniTRON6_crouch.usd', 'MiniTRON6_closed_loop.usd'])
def test_usd(f):
    s = Usd.Stage.Open(str(ROOT/'usd'/f)); M = splitmat(); prims = list(s.Traverse()); assert s.GetDefaultPrim()
    assert sum(p.HasAPI(UsdPhysics.ArticulationRootAPI) for p in prims) == 1; assert NAMES <= {p.GetName() for p in prims}
    m = sum(UsdPhysics.MassAPI(p).GetMassAttr().Get() or 0 for p in prims if p.HasAPI(UsdPhysics.MassAPI)); assert m == pytest.approx(sum(x['mass'] for x in M.values()), abs=1e-3)
    k = next(p for p in prims if p.GetName() == 'left_knee_joint'); assert k.GetAttribute('physxJoint:maxJointVelocity').Get() == pytest.approx(np.degrees(2*cfg['drive']['knee']['speed']), rel=1e-4)


def test_thirty_renders():
    n = sorted(int(f.name[:2]) for f in (ROOT/'renders').glob('[0-9][0-9]_*.png')); assert n == list(range(1, 31))


def test_viewer_is_self_contained():
    t = (ROOT/'interactive_viewer/index.html').read_text(); assert not re.findall(r'(?:src|href)\s*=\s*["\']https?://', t)


def test_left_and_right_parts_print_the_same_way_up():
    """Mirrored parts must sit on the same face, otherwise one of the pair needs supports everywhere."""
    for l in (ROOT/'CAD/stl').glob('*L.stl'):
        a, b = trimesh.load_mesh(l), trimesh.load_mesh(l.with_name(l.name.replace('L.stl', 'R.stl'))); f = lambda t: t.area_faces[(t.face_normals[:, 2] < -.999) & (t.triangles_center[:, 2] < .02)].sum()
        assert f(a) == pytest.approx(f(b), rel=.02), l.stem
