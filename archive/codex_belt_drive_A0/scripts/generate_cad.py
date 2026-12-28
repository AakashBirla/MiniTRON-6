"""Regenerate manufacturing data, then simulation link meshes and rigid mass lumps."""
from common import *
import sys,os,argparse,trimesh,csv,hashlib
sys.path.insert(0,str(CAD/'parametric_source'))
import mechanism as m
import cadquery as cq
from scipy.spatial.transform import Rotation
colors=dict(ice='D2DAE0',orange='F47731',steel='97A5B0',alloy='C4CBD1',graphite='253342',rubber='18212D',slate='465D73',battery='CB5240',brass='D49B46',pcb='167D71')
def main(quick):
    for d in ['assembly','stl','step','3mf','dxf','components']:
        (CAD/d).mkdir(exist_ok=True,parents=True)
    a=cq.Assembly(name='MiniTRON6')
    e=cq.Assembly(name='MiniTRON6_exploded')
    parts=[]
    pose=fk(grounded=True)
    flag=[]
    for i,(pid,name,l,raw,color,mat,override,mirror,group,pr) in enumerate(m.build()):
        sol=raw.clean()
        assert sol.isValid() and len(sol.Solids())==1,(pid,sol.isValid(),len(sol.Solids()))
        V=sol.Volume()
        gram=override or V*m.rho[mat]
        I=np.array(cq.Shape.matrixOfInertia(sol))*gram/V*1e-9
        c=np.array(sol.Center().toTuple())
        stl=CAD/'components'/(pid+'.stl')
        sol.exportStl(str(stl),.065,.19,relative=False,parallel=False)
        tr=trimesh.load_mesh(stl)
        if not tr.is_volume:flag.append(pid)
        if not quick:
            sol.export(str(CAD/'step'/(pid+'.step')))
            if pr:
                item=tr.copy();item.apply_translation(-item.bounds[0])
                item.export(CAD/'stl'/(pid+'.stl'))
                item.export(CAD/'3mf'/(pid+'.3mf'))
            if pid in ('S01','T01','H01'):
                face=max((face for face in sol.Faces() if face.geomType()=='PLANE'),key=lambda face:face.Area())
                shape=face.rotate((0,0,0),(1,0,0),90)
                cq.exporters.exportDXF(cq.Workplane().newObject(shape.Wires()),str(CAD/'dxf'/(pid+'.dxf')))
        for s in ([1,-1] if mirror else [1]):
            M=np.diag([1,s,1])
            link=l if s==1 else l.replace('left','right')
            label=pid+('L' if s==1 else 'R') if mirror else pid
            off=np.array([0,m.Y[m.links.index(l[5:])] if l!='base_link' else 0,0])
            R,t=pose[link]
            p=R@(M@(c-off))+1000*t
            xp=[p[0]*(.8 if group in ('shell','electronics') else .16),p[1]*.85+(0 if not mirror else s*(c[1]-off[1])*.9),(.25*p[2]-50)+(70 if group=='shell' else 0)]
            if pid.startswith('B14'):xp[2]+=40
            parts.append(dict(id=label,part=pid,name=name,link=link,material=mat,color=colors[color],group=group,flip=s,offset=off[1],mass=gram/1000,com=M@(c-off)/1e3,inertia=M@I@M,volume_mm3=V,printed=pr,extent_mm=tr.extents,explode_mm=xp))
            if not quick:
                shape=sol.translate(tuple(-off))
                if s==-1:shape=shape.mirror('XZ')
                deg=float(np.degrees(Rotation.from_matrix(R).as_rotvec()[1]))
                shape=shape.rotate((0,0,0),(0,1,0),deg).translate(tuple(t*1000))
                rgb=cq.Color(*(int(colors[color][k:k+2],16)/255 for k in [0,2,4]))
                a.add(shape,name=label,color=rgb)
                e.add(shape.translate(tuple(xp)),name=label,color=rgb)
    print('Mesh diagnostics',flag)
    dump(CAD/'assembly/parts.json',parts)
    mass={}
    for link in pose:
        ps=[p for p in parts if p['link']==link]
        total=sum(p['mass'] for p in ps)
        center=sum(p['mass']*p['com'] for p in ps)/total
        tensor=np.zeros((3,3))
        for p in ps:
            v=p['com']-center
            tensor+=p['inertia']+p['mass']*(v@v*np.eye(3)-np.outer(v,v))
        mass[link]=dict(mass=total,com=center,inertia=tensor)
    dump(MASS,mass)
    with open(CAD/'assembly/manifest.csv','w') as f:
        keys='id part name link group material printed mass'.split()
        writer=csv.DictWriter(f,keys,extrasaction='ignore');writer.writeheader();writer.writerows(parts)
    print(len(parts),'occurrences. kg and COM m',whole(),flush=True)
    if not quick:
        a.export(str(CAD/'assembly/MiniTRON6.step'))
        e.export(str(CAD/'assembly/Exploded.step'))
    print('Generated',flush=True)
if __name__=='__main__':main('--quick' in sys.argv)
