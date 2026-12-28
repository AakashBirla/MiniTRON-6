"""Validate URDF, Xacro, MJCF and USD against the shared parameters and CAD mass properties."""
import subprocess, sys
from geometry import *
import mujoco, xacro, yourdfpy
from pxr import Usd, UsdGeom, UsdPhysics as P

R = []
def ok(name, cond, note=''): R.append((name, bool(cond), str(note))); print('PASS' if cond else 'FAIL', name, note)


def main():
    u = DESC/'urdf/MiniTRON6.urdf'; r = yourdfpy.URDF.load(str(u), build_collision_scene_graph=True, load_collision_meshes=False)
    M = splitmat(); total = sum(d['mass'] for d in M.values())
    act = [j for j in r.robot.joints if j.type != 'fixed']
    ok('URDF parses, meshes load', len(r.scene.geometry) > 0, f'{len(r.scene.geometry)} meshes')
    ok('six actuated joints, expected names', sorted(j.name for j in act) == sorted(f'{s}_{a}_joint' for s in sides for a in axes))
    ok('wheels continuous, legs limited', all((j.type == 'continuous') == ('wheel' in j.name) for j in act))
    ok('axes are +Y', all(np.allclose(j.axis, [0, 1, 0]) for j in act))
    um = {l.name: l.inertial for l in r.robot.links if l.inertial}
    ok('URDF mass equals CAD', abs(sum(i.mass for i in um.values())-total) < 1e-6, f'{total:.4f} kg')
    good = True
    for n, i in um.items():
        w = np.linalg.eigvalsh(i.inertia); good &= w[0] > 0 and w[2] <= w[0]+w[1]+1e-12
    ok('inertia tensors physical', good)
    for pose in cfg['poses']:
        q = {j: np.float64(v) for (_, _, j, _, _), v in zip(joints(), list(cfg['poses'][pose])*2)}; r.update_cfg(q); F = fk(pose)
        e = max(np.abs(r.get_transform(l, 'base_link')[:3, 3]-F[l][1]).max() for l in REAL)
        ok(f'URDF kinematics match analytic FK, {pose}', e < 1e-9, f'{e:.1e} m')
    x = xacro.process_file(str(DESC/'xacro/MiniTRON6.urdf.xacro')).toxml(); ok('Xacro expands', x.count('<joint name=') >= 7)
    for f in sorted((DESC/'mjcf').glob('*.xml')):
        m = mujoco.MjModel.from_xml_path(str(f)); ok(f'MuJoCo loads {f.name}', abs(m.body_mass.sum()-total) < 1e-5, f'{m.nv} dof')
    for f in sorted((ROOT/'usd').glob('*.usd*')):
        s = Usd.Stage.Open(str(f)); prims = list(s.Traverse()); rb = [p for p in prims if p.HasAPI(P.RigidBodyAPI)]
        mm = sum(P.MassAPI(p).GetMassAttr().Get() for p in rb); arts = [p for p in prims if p.HasAPI(P.ArticulationRootAPI)]
        js = [p for p in prims if p.IsA(P.RevoluteJoint)]; bad = []
        for p in js:
            j = P.RevoluteJoint(p); X = UsdGeom.XformCache(); a, b = (s.GetPrimAtPath(t.GetTargets()[0]) for t in (j.GetBody0Rel(), j.GetBody1Rel()))
            pa = X.GetLocalToWorldTransform(a).Transform(j.GetLocalPos0Attr().Get()); pb = X.GetLocalToWorldTransform(b).Transform(j.GetLocalPos1Attr().Get())
            g = np.array(pa)-np.array(pb)
            if 'closed' in f.name: g = g*[1, 0, 1]
            if np.abs(g).max() > 2e-6: bad.append((p.GetName(), np.abs(g).max()))
        ok(f'USD {f.name}', abs(mm-total) < 1e-4 and len(arts) == 1 and not bad and len(rb) == (15 if 'closed' in f.name else 7), f'{len(rb)} bodies, {len(js)} joints, anchor errors {bad}')
        ok(f'USD {f.name} units', UsdGeom.GetStageMetersPerUnit(s) == 1 and UsdGeom.GetStageUpAxis(s) == 'Z')
    dump(ROOT/'validation/description_checks.json', [dict(check=a, passed=b, note=c) for a, b, c in R])
    print(sum(b for _, b, _ in R), 'of', len(R), 'passed'); return all(b for _, b, _ in R)


if __name__ == '__main__': sys.exit(not main())
