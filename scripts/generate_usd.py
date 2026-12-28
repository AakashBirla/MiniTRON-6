"""Native OpenUSD authoring with UsdPhysics and PhysX schemas.

MiniTRON6.usd/.usda            reduced-coordinate articulation, standing pose
MiniTRON6_crouch.usd           same asset, crouched pose
MiniTRON6_closed_loop.usd      cranks and pushrods as bodies, loops closed by joints excluded from the articulation
"""
import re
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics as P, UsdShade as S, Vt
from scipy.spatial.transform import Rotation
from geometry import *

METAL = {'9AA5AD': (.9, .32), 'C6CBD0': (.9, .38), 'C79A4B': (.85, .35)}       # steel, aluminium, brass
FINISH = {'1B1C1E': (.0, .92)}                                                 # rubber
OUT = ROOT/'usd'


def qf(R):
    x, y, z, w = Rotation.from_matrix(R).as_quat(); return Gf.Quatf(float(w), float(x), float(y), float(z))
def v3(x): return Gf.Vec3f(*(float(f) for f in x))


def api(prim, name, **attrs):
    a = prim.GetMetadata('apiSchemas'); ids = list(a.GetAppliedItems()) if a else []
    if name not in ids: ids.append(name)
    prim.SetMetadata('apiSchemas', Sdf.TokenListOp.CreateExplicit(ids))
    for label, value in attrs.items():
        t = Sdf.ValueTypeNames; typ = t.Bool if type(value) == bool else t.Int if type(value) == int else t.Float
        prim.CreateAttribute(label, typ, custom=False).Set(value)


def make(pose='stand', loop=False):
    stage = Usd.Stage.CreateInMemory(); UsdGeom.SetStageUpAxis(stage, 'Z'); UsdGeom.SetStageMetersPerUnit(stage, 1.); P.SetStageKilogramsPerUnit(stage, 1.)
    root = UsdGeom.Xform.Define(stage, '/Robot'); stage.SetDefaultPrim(root.GetPrim()); stage.SetTimeCodesPerSecond(1/cfg['simulation']['dt'])
    mass = json.loads(MASS.with_name('links_closed_loop.json').read_text()) if loop else splitmat()
    vis = json.loads((DESC/('config/visuals_closed_loop.json' if loop else 'config/visuals.json')).read_text())
    state = fk(pose, aux=True); mats = {}; con = cfg['contact']

    def paint(geom, code):
        if code not in mats:
            m = S.Material.Define(stage, '/Robot/Looks/c'+code); col = [(int(code[i:i+2], 16)/255)**2.2 for i in (0, 2, 4)]
            sh = S.Shader.Define(stage, m.GetPath().AppendChild('Preview')); sh.CreateIdAttr('UsdPreviewSurface')
            metal, rough = METAL.get(code, FINISH.get(code, (.0, .58)))
            sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col))
            sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metal); sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
            m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface'); mats[code] = (m, col)
        m, col = mats[code]; geom.CreateDisplayColorAttr([v3(col)]); S.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(m)
    tyre = S.Material.Define(stage, '/Robot/Looks/TyrePhysics'); pm = P.MaterialAPI.Apply(tyre.GetPrim())
    pm.CreateStaticFrictionAttr(con['mu']); pm.CreateDynamicFrictionAttr(.91*con['mu']); pm.CreateRestitutionAttr(con['restitution'])
    for n, d in mass.items():
        pre = '/Robot/'+n; xf = UsdGeom.Xform.Define(stage, pre); R, t = state[n]
        xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, t))); xf.AddOrientOp().Set(qf(R)); prim = xf.GetPrim()
        P.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr(True); M = P.MassAPI.Apply(prim)
        M.CreateMassAttr(d['mass']); M.CreateCenterOfMassAttr(v3(d['com'])); vals, A = np.linalg.eigh(d['inertia'])
        if np.linalg.det(A) < 0: A[:, 0] *= -1
        M.CreateDiagonalInertiaAttr(v3(vals)); M.CreatePrincipalAxesAttr(qf(A))
        if n == 'base_link':
            P.ArticulationRootAPI.Apply(prim)
            api(prim, 'PhysxArticulationAPI', **{'physxArticulation:enabledSelfCollisions': False, 'physxArticulation:solverPositionIterationCount': 12, 'physxArticulation:solverVelocityIterationCount': 4})
            UsdGeom.Xform.Define(stage, pre+'/imu_link').AddTranslateOp().Set(Gf.Vec3d(*G['imu']))
        if n in REAL: api(prim, 'PhysxContactReportAPI', **{'physxContactReport:threshold': 0.})
        for name in vis[n]:
            t_ = trimesh.load_mesh(DESC/'meshes/visual'/(name+'.stl')); mesh = UsdGeom.Mesh.Define(stage, f'{pre}/visual/m_{name}')
            mesh.CreateSubdivisionSchemeAttr('none'); mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(t_.vertices.astype('f')))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(t_.faces.astype('i').flatten())); mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(t_.faces), 3, dtype='i')))
            mesh.CreateExtentAttr([v3(x) for x in t_.bounds]); paint(mesh, name[-6:])
        if n not in REAL: continue
        for k, (kind, at, dim) in enumerate(collision(n)):
            path = pre+'/collision'+(str(k) if k else '')
            if kind == 'box':
                g = UsdGeom.Cube.Define(stage, path); g.CreateSizeAttr(1.); g.AddTranslateOp().Set(Gf.Vec3d(*map(float, at))); g.AddScaleOp().Set(v3(dim))
            else:
                g = UsdGeom.Cylinder.Define(stage, path); g.CreateRadiusAttr(dim[0]); g.CreateHeightAttr(dim[1]); g.CreateAxisAttr('Y'); g.AddTranslateOp().Set(Gf.Vec3d(*map(float, at)))
                g.CreateExtentAttr([Gf.Vec3f(-dim[0], -dim[1]/2, -dim[0]), Gf.Vec3f(dim[0], dim[1]/2, dim[0])])
            g.CreatePurposeAttr('guide'); c = g.GetPrim(); P.CollisionAPI.Apply(c).CreateCollisionEnabledAttr(True)
            api(c, 'PhysxCollisionAPI', **{'physxCollision:contactOffset': con['offset'], 'physxCollision:restOffset': con['rest']})
            if n.endswith('wheel'): S.MaterialBindingAPI.Apply(c).Bind(tyre, materialPurpose='physics')

    def hinge(name, a, b, p0, p1=(0, 0, 0), exclude=False):
        j = P.RevoluteJoint.Define(stage, '/Robot/Joints/'+name); j.CreateBody0Rel().SetTargets(['/Robot/'+a]); j.CreateBody1Rel().SetTargets(['/Robot/'+b])
        j.CreateLocalPos0Attr(v3(p0)); j.CreateLocalPos1Attr(v3(p1)); j.CreateLocalRot0Attr(Gf.Quatf(1)); j.CreateLocalRot1Attr(Gf.Quatf(1)); j.CreateAxisAttr('Y'); j.CreateCollisionEnabledAttr(False)
        if exclude: j.CreateExcludeFromArticulationAttr(True)
        return j

    def drive(j, d, effort, armature, angle, speed=None):
        dv = P.DriveAPI.Apply(j.GetPrim(), 'angular'); dv.CreateTypeAttr('force'); dv.CreateMaxForceAttr(effort); dv.CreateStiffnessAttr(0.); dv.CreateDampingAttr(0.)
        dv.CreateTargetVelocityAttr(0.); dv.CreateTargetPositionAttr(angle)
        api(j.GetPrim(), 'PhysxJointAPI', **{'physxJoint:armature': float(armature), 'physxJoint:maxJointVelocity': float(np.degrees(speed or d['speed']))})
        api(j.GetPrim(), 'PhysicsJointStateAPI:angular', **{'state:angular:physics:position': angle, 'state:angular:physics:velocity': 0.})
    JR = {a: cfg['motor']['inertia']*cfg['drive'][a]['ratio']**2 for a in axes}
    for ix, (a, b, name, axis, o) in enumerate(joints()):
        d = cfg['drive'][axis]; lim = cfg['limits'][axis]; q = float(np.degrees(cfg['poses'][pose][ix % 3])); j = hinge(name, a, b, o)
        if lim: j.CreateLowerLimitAttr(float(np.degrees(lim[0]))); j.CreateUpperLimitAttr(float(np.degrees(lim[1])))
        # reduced model: motor B acts on the shin's absolute angle, so its inertia appears on both joints (see engineering/linkage_equivalence.py)
        if loop: drive(j, d, d['effort'] if axis != 'knee' else 0., JR[axis] if axis != 'knee' else 0., q, d['speed']*(2 if axis == 'knee' else 1))
        else: drive(j, d, d['effort']*(2 if axis == 'hip' else 1), JR[axis]*(2 if axis == 'hip' else 1), q, d['speed']*(2 if axis == 'knee' else 1))
    if loop:
        lever, dpin = pins(); xk = [G['knee_motor_x'], 0, 0]; h, k, _ = cfg['poses'][pose]
        for s in sides:
            j = hinge(s+'_crank_joint', 'base_link', s+'_crank', xk); drive(j, cfg['drive']['knee'], cfg['drive']['knee']['effort'], JR['knee'], float(np.degrees(h+k)))
            hinge(s+'_bell_joint', 'base_link', s+'_bell', (0, 0, 0)); hinge(s+'_rod1_joint', s+'_bell', s+'_rod1', dpin); hinge(s+'_rod2_joint', s+'_bell', s+'_rod2', lever)
            hinge(s+'_loop1', s+'_rod1', s+'_crank', xk, dpin, True)
            hinge(s+'_loop2', s+'_rod2', s+'_shank', (0, sides[s]*G['knee_y'], -G['thigh']), lever, True)
    OUT.mkdir(exist_ok=True); name = 'MiniTRON6'+('_closed_loop' if loop else '' if pose == 'stand' else '_'+pose)
    stage.GetRootLayer().Export(str(OUT/(name+'.usd')), args={'format': 'usdc'})
    if pose == 'stand' and not loop: stage.GetRootLayer().Export(str(OUT/'MiniTRON6.usda'))
    print('wrote', name, round((OUT/(name+'.usd')).stat().st_size/1e6, 2), 'MB')


if __name__ == '__main__':
    for f in OUT.glob('MiniTRON6*'): f.unlink()
    make(); make('crouch'); make(loop=True)
