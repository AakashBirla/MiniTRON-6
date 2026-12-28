"""Posed triangle meshes of the assembly plus simulation collision primitives."""
from functools import lru_cache
import sys
import numpy as np, trimesh
from common import *


@lru_cache(None)
def rawmesh(name): return trimesh.load_mesh(CAD/'components'/(name+'.stl'))


@lru_cache(None)
def _model(): return model()


def spring_mesh(q):
    sys.path.insert(0, str(CAD/'parametric_source')); import mechanism as m
    v, f = m.spring_solid(q).tessellate(.1, .3)
    return trimesh.Trimesh([x.toTuple() for x in v], f)


def instance_mesh(i, pose=None):
    """Mesh in its frame, mm. Handed parts load their own mirrored export."""
    p = _model()['parts'][i['part']]; M = np.array(i['matrix'])
    if i['part'] == 'L11' and pose is not None: a = spring_mesh(round(float(pose[1]), 5)).copy()
    else: a = rawmesh(i['part']+(('L' if i['flip'] == 1 else 'R') if p['handed'] else '')).copy()
    if p['handed'] and i['flip'] == -1: M = M@np.diag([1., -1., 1., 1.])
    a.apply_transform(M)                       # trimesh reverses winding for reflections
    return a


def scene(pose='stand', exploded=False, grounded=True, only=None):
    q = cfg['poses'][pose] if isinstance(pose, str) else pose
    F = fk(q, grounded, True); D = _model()
    if exploded:
        import generate_cad as gc
    for k, i in enumerate(D['instances']):
        p = D['parts'][i['part']]
        if only and not only(i, p): continue
        R, t = F[i['frame']]; T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t*1e3
        a = instance_mesh(i, q); a.apply_transform(T)
        if exploded: a.apply_translation(gc.explode(i, D['parts'], T@np.array(i['matrix'])))
        yield i, p, a


def collision(l):
    """Primitives in SI. Boxes give full sizes, cylinders radius and length about Y."""
    if l == 'base_link':
        yield 'box', [0.031, 0, 0.084], [0.144, 0.125, 0.100]
        for s in (1, -1):
            yield 'cylinder', [0, 0.030*s, 0], [0.033, 0.058]
            yield 'cylinder', [G['knee_motor_x'], 0.039*s, 0], [0.0355, 0.078]
    else:
        s = 1 if l.startswith('left') else -1
        if l.endswith('wheel'): yield 'cylinder', [0, 0, 0], [G['wheel_radius'], G['wheel_width']]
        elif l.endswith('thigh'):
            y = lambda v: s*(v-G['hip_y'])
            yield 'box', [0, y(.083), -.078], [.034, .0122, .150]
            yield 'cylinder', [0, y(.0875), 0], [.028, .0214]
            yield 'cylinder', [0, y(.0715), -G['thigh']], [.0145, .035]
        else:
            y = lambda v: s*(v-G['knee_y'])
            yield 'box', [0, y(.065), -.078], [.024, .018, .085]
            yield 'cylinder', [0, y(.0665), -G['shank']], [.036, .055]
