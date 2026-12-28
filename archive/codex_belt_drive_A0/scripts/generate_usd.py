"""Native USD authoring. Physics prim paths are stable across posture variants."""
from geometry import *
from pxr import Gf,Sdf,Usd,UsdGeom,UsdPhysics as P,UsdShade as S,Vt
from scipy.spatial.transform import Rotation
import sys
def qf(R):
    x,y,z,w=Rotation.from_matrix(R).as_quat()
    return Gf.Quatf(float(w),float(x),float(y),float(z))
def v(x):return Gf.Vec3f(*(float(f) for f in x))
def api(prim,name,**attrs):
    a=prim.GetMetadata('apiSchemas')
    ids=list(a.GetAppliedItems()) if a else []
    if name not in ids:ids.append(name)
    prim.SetMetadata('apiSchemas',Sdf.TokenListOp.CreateExplicit(ids))
    for label,value in attrs.items():
        t=Sdf.ValueTypeNames
        typ=t.Bool if type(value)==bool else t.Int if type(value)==int else t.Float
        prim.CreateAttribute(label,typ,custom=False).Set(value)
def make(pose='stand',source=None):
    out=ROOT/'usd'
    stage=Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage,'Z');UsdGeom.SetStageMetersPerUnit(stage,1.)
    P.SetStageKilogramsPerUnit(stage,1.)
    root=UsdGeom.Xform.Define(stage,'/Robot')
    stage.SetDefaultPrim(root.GetPrim())
    stage.SetTimeCodesPerSecond(1/cfg['simulation']['dt'])
    origin='/Robot/'
    mass=splitmat(); state=fk(pose)
    mats={}
    def paint(geom,code):
        if code not in mats:
            mat=S.Material.Define(stage,origin+'Looks/s'+code)
            col=[(int(code[i:i+2],16)/255)**2.2 for i in (0,2,4)]
            sh=S.Shader.Define(stage,mat.GetPath().AppendChild('Preview'))
            sh.CreateIdAttr('UsdPreviewSurface')
            sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col))
            sh.CreateInput('metallic',Sdf.ValueTypeNames.Float).Set(.7 if code=='97A5B0' else .06)
            sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.55)
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface')
            mats[code]=(mat,col)
        mat,col=mats[code]
        geom.CreateDisplayColorAttr([v(col)])
        S.MaterialBindingAPI.Apply(geom.GetPrim()).Bind(mat)
    surf=S.Material.Define(stage,origin+'Looks/Tyre')
    mat=P.MaterialAPI.Apply(surf.GetPrim()); contact=cfg['contact']
    mat.CreateStaticFrictionAttr(contact['mu']);mat.CreateDynamicFrictionAttr(.91*contact['mu']);mat.CreateRestitutionAttr(contact['restitution'])
    vis=json.loads((DESC/'config/visuals.json').read_text())
    for n,d in mass.items():
        prefix=origin+n
        xf=UsdGeom.Xform.Define(stage,prefix)
        R,t=state[n];xf.AddTranslateOp().Set(Gf.Vec3d(*t));xf.AddOrientOp().Set(qf(R))
        prim=xf.GetPrim()
        P.RigidBodyAPI.Apply(prim).CreateRigidBodyEnabledAttr(True)
        M=P.MassAPI.Apply(prim)
        M.CreateMassAttr(d['mass']);M.CreateCenterOfMassAttr(v(d['com']))
        vals,A=np.linalg.eigh(d['inertia'])
        if np.linalg.det(A)<0:A[:,0]*=-1
        M.CreateDiagonalInertiaAttr(v(vals));M.CreatePrincipalAxesAttr(qf(A))
        if n=='base_link':
            P.ArticulationRootAPI.Apply(prim)
            api(prim,'PhysxArticulationAPI',**{'physxArticulation:enabledSelfCollisions':False,'physxArticulation:solverPositionIterationCount':8,'physxArticulation:solverVelocityIterationCount':2})
            UsdGeom.Xform.Define(stage,prefix+'/imu_link').AddTranslateOp().Set(Gf.Vec3d(*G['imu']))
        if n.endswith('wheel'):api(prim,'PhysxContactReportAPI',**{'physxContactReport:threshold':0.})
        for name in vis[n]:
            tr=trimesh.load_mesh(DESC/'meshes/visual'/(name+'.obj'),process=False)
            mesh=UsdGeom.Mesh.Define(stage,prefix+'/visual/'+name)
            mesh.CreateSubdivisionSchemeAttr('none')
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(tr.vertices.astype('f')))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tr.faces.astype('i').flatten()))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tr.faces),3,dtype='i')))
            mesh.CreateExtentAttr([v(x) for x in tr.bounds])
            paint(mesh,name[-6:])
        for k,(kind,at,dim) in enumerate(collision(n)):
            path=prefix+'/collision'+(str(k) if k else '')
            if kind=='box':
                g=UsdGeom.Cube.Define(stage,path);g.CreateSizeAttr(1.)
                g.AddTranslateOp().Set(Gf.Vec3d(*at));g.AddScaleOp().Set(v(dim))
            else:
                g=UsdGeom.Cylinder.Define(stage,path);g.CreateRadiusAttr(dim[0]);g.CreateHeightAttr(dim[1]);g.CreateAxisAttr('Y')
                g.AddTranslateOp().Set(Gf.Vec3d(*at))
            g.CreatePurposeAttr('guide');g.CreateVisibilityAttr('invisible')
            c=g.GetPrim()
            P.CollisionAPI.Apply(c).CreateCollisionEnabledAttr(True)
            api(c,'PhysxCollisionAPI',**{'physxCollision:contactOffset':contact['offset'],'physxCollision:restOffset':contact['rest']})
            if n.endswith('wheel'):S.MaterialBindingAPI.Apply(c).Bind(surf,materialPurpose='physics')
    for ix,(a,b,name,axis,origin0) in enumerate(joints()):
        j=P.RevoluteJoint.Define(stage,origin+'Joints/'+name)
        j.CreateBody0Rel().SetTargets([origin+a]);j.CreateBody1Rel().SetTargets([origin+b])
        j.CreateLocalPos0Attr(v(origin0));j.CreateLocalPos1Attr(v([0]*3))
        j.CreateLocalRot0Attr(Gf.Quatf(1));j.CreateLocalRot1Attr(Gf.Quatf(1));j.CreateAxisAttr('Y')
        j.CreateCollisionEnabledAttr(False)
        d=cfg['drive'][axis];lim=cfg['limits'][axis]
        if lim:j.CreateLowerLimitAttr(float(np.rad2deg(lim[0])));j.CreateUpperLimitAttr(float(np.rad2deg(lim[1])))
        angle=float(np.degrees(cfg['poses'][pose][ix%3]))
        drv=P.DriveAPI.Apply(j.GetPrim(),'angular')
        drv.CreateTypeAttr('force');drv.CreateMaxForceAttr(d['effort']);drv.CreateStiffnessAttr(0.)
        drv.CreateDampingAttr(d['damping']*np.pi/180);drv.CreateTargetVelocityAttr(0.);drv.CreateTargetPositionAttr(angle)
        api(j.GetPrim(),'PhysxJointAPI',**{'physxJoint:armature':float(cfg['motor']['inertia']*d['ratio']**2),'physxJoint:maxJointVelocity':float(np.degrees(d['speed']))})
        api(j.GetPrim(),'PhysicsJointStateAPI:angular',**{'state:angular:physics:position':angle,'state:angular:physics:velocity':0.})
    if pose=='stand':
        stage.GetRootLayer().Export(str(out/'MiniTRON6.usda'))
    fn='MiniTRON6'+('' if pose=='stand' else '_'+pose)+'.usd'
    stage.GetRootLayer().Export(str(out/fn),args={'format':'usdc'})
    print('Exported',fn)
if __name__=='__main__':
    make();make('crouch')
