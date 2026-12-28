"""Frames and SI geometry shared by all mechanical exporters."""
import numpy as np, json
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
cfg=json.loads((ROOT/'design.json').read_text())
G=cfg['geometry']
CAD=ROOT/'CAD'
MASS=ROOT/'engineering/mass_properties/links.json'
DESC=ROOT/'robot_description'
axes=['hip','knee','wheel']
links=['thigh','shank','wheel']
sides={'left':1,'right':-1}
def joints():
    for side,s in sides.items():
        last='base_link'
        for i,(axis,link) in enumerate(zip(axes,links)):
            a=side+'_'+link
            o=np.array([0,s*(G[axis+'_y']-(G[axes[i-1]+'_y'] if i else 0)),-G[links[i-1]] if i else 0])
            yield last,a,side+'_'+axis+'_joint',axis,o
            last=a
def Ry(q):
    c,s=np.cos(q),np.sin(q)
    return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def fk(pose='stand',grounded=False):
    if isinstance(pose,str):pose=cfg['poses'][pose]
    P={'base_link':(np.eye(3),np.zeros(3))}
    for i,(a,b,j,axis,o) in enumerate(joints()):
        R,t=P[a]
        P[b]=(R@Ry(pose[i%len(pose)]),t+R@o)
    if grounded:
        h=G['wheel_radius']-min(P[k][1][2] for k in P if k.endswith('wheel'))
        for R,v in P.values():v[2]+=h
    return P
def dump(p,d):
    p.parent.mkdir(exist_ok=True,parents=True)
    p.write_text(json.dumps(d,indent=2,default=lambda a:a.tolist())+'\n')
def parts():
    return json.loads((CAD/'assembly/parts.json').read_text())
def splitmat():
    return json.loads(MASS.read_text())
def whole(P=None):
    P=P or fk(grounded=True)
    M=splitmat()
    m=sum(l['mass'] for l in M.values())
    return m,sum((P[n][0]@np.array(l['com'])+P[n][1])*l['mass'] for n,l in M.items())/m
