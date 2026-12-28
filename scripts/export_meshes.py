"""Simulation visuals (one mesh per link and colour) and collision hulls, in metres and link frames.

Gears, inserts and sensor internals are left out of the visuals; they stay in the CAD assembly.
Cranks and pushrods are drawn on the link that carries their mass in the reduced model, at the
standing pose. The closed-loop model gets them as separate bodies.
"""
import shutil
from geometry import *
from geometry import _model

SKIP = {'gear', 'sensor'}


def link_groups(bodies, own, pose='stand'):
    F = fk(pose, aux=True); D = _model(); out = {b: {} for b in bodies}
    for i in D['instances']:
        p = D['parts'][i['part']]
        if p['group'] in SKIP and i['part'] not in ('A08', 'A10') or i['part'] in ('H10',): continue
        b = own(i['frame']); R0, t0 = F[b]; R1, t1 = F[i['frame']]
        a = instance_mesh(i, cfg['poses'][pose])
        T = np.eye(4); T[:3, :3] = R0.T@R1; T[:3, 3] = R0.T@(t1-t0)*1e3
        a.apply_transform(T); a.apply_scale(.001)
        if len(a.faces) > 1500: a = a.simplify_quadric_decimation(face_count=max(700, len(a.faces)//6), aggression=4)
        out[b].setdefault(p['color'], []).append(a)
    return out


def export():
    path = DESC/'meshes'; names = {}
    for a in ('visual', 'collision'): shutil.rmtree(path/a, ignore_errors=True); (path/a).mkdir(parents=True)
    for l, groups in link_groups(REAL, owner).items():
        names[l] = []
        for col, ms in groups.items():
            t = trimesh.util.concatenate(ms); n = f'{l}_{col}'
            for ext in ('stl', 'obj'): t.export(path/'visual'/f'{n}.{ext}')
            names[l].append(n)
        ts = []
        for shape, at, d in collision(l):
            if shape == 'box': t = trimesh.creation.box(d)
            else:
                t = trimesh.creation.cylinder(*d, sections=48); t.apply_transform(trimesh.transformations.rotation_matrix(-np.pi/2, [1, 0, 0]))
            ts.append(t.apply_translation(at))
        trimesh.util.concatenate(ts).export(path/'collision'/f'{l}.stl')
    dump(DESC/'config/visuals.json', names); dump(DESC/'config/poses.json', cfg['poses'])
    loop = [f'{s}_{b}' for s in sides for b in ('crank', 'bell', 'rod1', 'rod2')]
    own = lambda f: f if f in loop else f.split('_')[0]+'_crank' if 'knee_planet' in f else owner(f)
    lp = {}
    for l, groups in link_groups(REAL+loop, own).items():
        lp[l] = []
        for col, ms in groups.items():
            n = f'loop_{l}_{col}'
            if l in loop or l == 'base_link' or l.endswith('thigh'): trimesh.util.concatenate(ms).export(path/'visual'/f'{n}.stl')
            else: n = f'{l}_{col}'
            lp[l].append(n)
    dump(DESC/'config/visuals_closed_loop.json', lp)
    print('visual triangles', sum(len(trimesh.load_mesh(path/'visual'/f'{n}.stl').faces) for v in names.values() for n in v))


if __name__ == '__main__': export()
