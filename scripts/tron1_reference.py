"""Load LimX Dynamics' published WF_TRON1A description (Apache-2.0) for proportion studies.

The files are read from a local copy given by TRON1_REFERENCE and are never redistributed.
"""
import os, sys
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np, trimesh

REF = Path(os.environ.get('TRON1_REFERENCE', Path.home()/'Desktop/TRON1-CAD-and-Models/TRON1-Reference'))


def load():
    urdf = next(p for p in REF.rglob('*.urdf') if 'WF_TRON1A' in str(p))
    root = ET.parse(urdf).getroot()
    joints, children = {}, set()
    for j in root.findall('joint'):
        o = j.find('origin'); a = j.find('axis')
        joints[j.find('child').get('link')] = dict(
            name=j.get('name'), parent=j.find('parent').get('link'),
            xyz=np.array([float(v) for v in o.get('xyz').split()]),
            rpy=[float(v) for v in o.get('rpy', '0 0 0').split()],
            axis=np.array([float(v) for v in a.get('xyz').split()]) if a is not None else np.array([0, 0, 1.]))
        children.add(j.find('child').get('link'))
    base = next(l.get('name') for l in root.findall('link') if l.get('name') not in children)
    meshes = {}
    for l in root.findall('link'):
        for v in l.findall('visual'):
            m = v.find('geometry/mesh')
            if m is None: continue
            name = m.get('filename').split('/')[-1]
            f = next(p for p in urdf.parent.parent.rglob(name))
            t = trimesh.load_mesh(f)
            if m.get('scale'): t.apply_scale([float(s) for s in m.get('scale').split()])
            o = v.find('origin')
            if o is not None:
                t.apply_transform(trimesh.transformations.euler_matrix(*[float(x) for x in o.get('rpy', '0 0 0').split()]))
                t.apply_translation([float(x) for x in o.get('xyz', '0 0 0').split()])
            meshes[l.get('name')] = t
    return base, joints, meshes


def posed(q=None):
    """q maps joint name to angle. Returns {link: mesh} in the base frame, metres."""
    base, joints, meshes = load(); q = q or {}
    T = {base: np.eye(4)}
    def frame(l):
        if l not in T:
            j = joints[l]
            M = trimesh.transformations.euler_matrix(*j['rpy']); M[:3, 3] = j['xyz']
            T[l] = frame(j['parent']) @ M @ trimesh.transformations.rotation_matrix(q.get(j['name'], 0), j['axis'])
        return T[l]
    out = {}
    for l, m in meshes.items():
        m = m.copy(); m.apply_transform(frame(l)); out[l] = m
    return out, {l: frame(l)[:3, 3] for l in joints}


if __name__ == '__main__':
    m, o = posed()
    lo = np.min([x.bounds[0] for x in m.values()], 0); hi = np.max([x.bounds[1] for x in m.values()], 0)
    print('overall mm', (hi-lo)*1000, lo*1000, hi*1000)
    for k, v in m.items(): print(k, np.round(v.bounds*1000).tolist(), 'origin', np.round(o.get(k, np.zeros(3))*1000, 1).tolist())
