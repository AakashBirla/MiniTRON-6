from common import *
import trimesh
from functools import lru_cache
@lru_cache(None)
def rawmesh(code):
    return trimesh.load_mesh(CAD/'components'/(code+'.stl'))
def local(p):
    a=rawmesh(p['part']).copy()
    a.apply_translation([0,-p['offset'],0])
    if p['flip']==-1:a.apply_transform(np.diag([1,-1,1,1]))
    return a
def scene(pose='stand',exploded=False):
    P=fk(pose,True)
    for p in parts():
        R,t=P[p['link']]
        a=local(p)
        a.vertices=a.vertices@R.T+t*1000+(np.array(p['explode_mm']) if exploded else 0)
        yield p,a
def collision(l):
    # box full sizes, cylinder radius/length in SI. Rotation axis of cylinders is Y.
    if l=='base_link':
        yield 'box',[0,0,0.060],[0.127,.16,.165]
    elif l.endswith('wheel'):
        yield 'cylinder',[0,0,0],[G['wheel_radius'],G['wheel_width']]
    else:
        s=1 if l.startswith('left') else -1
        thigh=l.endswith('thigh')
        h=G['thigh' if thigh else 'shank']
        y=.026*s*(1 if thigh else -1)
        yield 'box',[0,y,-h*.55],[.048,.056,h*.94]
        yield 'cylinder',[0,y,-h],[.021,.056]
        yield 'cylinder',[0,0,0],[.022,.006]

