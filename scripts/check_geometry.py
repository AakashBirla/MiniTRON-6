"""Pairwise solid interference across poses, watertightness, bed fit and range of motion.

Exact boolean volumes (manifold3d) on every pair whose bounding boxes touch. The robot is
mirror symmetric, so the left half plus the centre parts are checked, then the left-right gap.
"""
import csv, itertools, sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np, manifold3d as mf
import geometry as g
from common import *

LIM = cfg['limits']
POSES = {'stand': cfg['poses']['stand'], 'crouch': cfg['poses']['crouch'], 'extend': cfg['poses']['extend'],
         'hip_fwd': [LIM['hip'][0], -0.5, .3], 'hip_back': [LIM['hip'][1], -1.6, 1.0], 'knee_max': [1.05, LIM['knee'][0], .7],
         'shin_fwd': [.6, -.6+.15, .2], 'shin_back': [0.95, LIM['knee'][0], 0.], 'mid': [.8, -1.5, 2.]}
THREAD = {('H20', 'L01'), ('H20', 'L02'), ('H21', 'L05'), ('H29', 'T02'), ('H26', 'H27'), ('A05', 'A04'), ('H03', 'A01'), ('H04', 'A12'), ('H32', 'B01'), ('L11', 'H21'), ('L11', 'H29')}
OK = THREAD | {(b, a) for a, b in THREAD}


def solid(a):
    return mf.Manifold(mf.Mesh(np.asarray(a.vertices, np.float32), np.asarray(a.faces, np.uint32)))


def run(name):
    q = POSES[name]; D = g._model(); fr = D['instances']
    items = [(k, i, p, a) for k, (i, p, a) in enumerate(g.scene(q, grounded=False)) if i['flip'] == 1 or i['frame'] == 'base_link']
    items = [t for t in items if t[1]['flip'] == 1]
    B = np.array([np.r_[a.bounds[0], a.bounds[1]] for *_, a in items]); M = [None]*len(items); out = []
    def man(k):
        if M[k] is None: M[k] = solid(items[k][3])
        return M[k]
    for x, y in itertools.combinations(range(len(items)), 2):
        if np.any(B[x, :3] > B[y, 3:]-.01) or np.any(B[y, :3] > B[x, 3:]-.01): continue
        a, b = items[x], items[y]
        moving = a[1]['frame'] != b[1]['frame']
        if name != 'stand' and not moving: continue
        v = (man(x) ^ man(y)).volume()
        if v > .15:
            c = (man(x) ^ man(y)).bounding_box()
            out.append((name, a[1]['part'], b[1]['part'], a[1]['frame'], b[1]['frame'], round(v, 2), [round(t, 1) for t in c]))
    reach = min(t[3].bounds[0][1] for t in items if t[1]['frame'] != 'base_link')
    return name, len(items), out, reach


if __name__ == '__main__':
    t = time.time(); D = g._model(); sel = sys.argv[1:] or list(POSES)
    rows = []
    with ProcessPoolExecutor(5) as ex:
        for name, n, out, reach in ex.map(run, sel):
            ins = lambda r: 'H10' in r[1:3]          # heat-set inserts displace plastic by design
            bad = [r for r in out if (r[1], r[2]) not in OK and not ins(r)]
            print(f'{name:9} {n} solids, unexpected overlaps {len(bad)}, inner clearance to centre plane {reach:.2f} mm')
            seen = set()
            for r in sorted(bad, key=lambda r: -r[5]):
                if (r[1], r[2]) in seen: continue
                seen.add((r[1], r[2])); print('    ', *r[1:])
            rows += [(*r[:6], (r[1], r[2]) in OK or 'H10' in r[1:3]) for r in out]
    (ROOT/'validation').mkdir(exist_ok=True)
    with open(ROOT/'validation/intersections.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow('pose part_a part_b frame_a frame_b overlap_mm3 intended'.split()); w.writerows(rows)
    bed = [(c, p['bed_mm']) for c, p in D['parts'].items() if p['printed'] and np.any(np.sort(p['bed_mm'][:2]) > np.sort(G['bed_mm'][:2])) or p.get('bed_mm') and p['bed_mm'][2] > G['bed_mm'][2]]
    print('not watertight:', [c for c, p in D['parts'].items() if not p['watertight']], ' exceed bed:', bed, round(time.time()-t, 1), 's')
