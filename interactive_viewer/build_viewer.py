"""Build interactive_viewer/index.html, a single offline page, from the current CAD export.

  .venv/bin/python interactive_viewer/build_viewer.py

Reads design.json, CAD/assembly/parts.json, CAD/assembly/part_list.csv and CAD/components/*.stl.
Needs no network. If node is installed, the page's kinematics are compared with common.fk().
"""
import base64, csv, gzip, inspect, json, shutil, subprocess, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(HERE.parent/'scripts'))
from geometry import *                 # also brings in everything from common
import generate_cad as gc
import fast_simplification

TOL = 0.05                             # mm, largest allowed deviation of a simplified mesh
CREASE = np.cos(np.radians(35))        # edges sharper than this stay sharp
MATERIAL = dict(abs='ABS', steel='Steel', alloy='Aluminium alloy', rubber='Rubber', pcb='Circuit board', brass='Brass',
                other='Mixed materials (complete unit)')
SOURCE = {'print': '3D printed', 'buy': 'Bought', 'laser cut': 'Machined (laser cut plate)', 'machine': 'Machined'}
MIRROR = np.diag([1., -1., 1., 1.])


def may_simplify(p):
    """Bearings, screws, inserts and motors only. Gears, shells, wheels and structure keep every CAD triangle."""
    return p['group'] in ('fastener', 'motor') or (p['buy'] or '').endswith('zz')


def deviation(a, b):
    from trimesh.proximity import closest_point
    d = [closest_point(t, np.vstack([s.vertices, s.sample(1500, seed=1)]))[1].max() for s, t in ((a, b), (b, a))]
    return max(d)


def simplify(mesh, ratios, tol):
    for r in ratios:
        v, f = fast_simplification.simplify(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.int32), target_reduction=1-r)
        out = trimesh.Trimesh(v, f)
        if out.is_watertight and out.volume > 0 and deviation(mesh, out) <= tol: return out
    return mesh


def shade(mesh):
    """Split vertices at creases. Returns positions, unit normals and triangle indices."""
    V, F = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    e = V[F[:, [1, 2, 0]]]-V[F]; n = np.cross(e[:, 0], e[:, 1]); area = np.linalg.norm(n, axis=1)
    keep = area > 1e-9; F, e, n, area = F[keep], e[keep], n[keep], area[keep]; n /= area[:, None]
    u = e/np.linalg.norm(e, axis=2, keepdims=True)
    ang = np.arccos(np.clip(-(u*u[:, [2, 0, 1]]).sum(2), -1, 1))
    vid = F.ravel(); fid = np.repeat(np.arange(len(F)), 3); w = (ang*area[:, None]).ravel()
    order = np.argsort(vid, kind='stable'); start = np.searchsorted(vid[order], np.arange(len(V)+1)); k = np.diff(start)
    # all pairs of corners that share a vertex
    reps = k[vid[order]]; a = np.repeat(order, reps)
    b = order[np.repeat(start[vid[order]], reps)+np.arange(reps.sum())-np.repeat(np.cumsum(reps)-reps, reps)]
    near = (n[fid[a]]*n[fid[b]]).sum(1) > CREASE; a, b = a[near], b[near]
    N = np.stack([np.bincount(a, w[b]*n[fid[b], j], len(vid)) for j in range(3)], 1)
    N /= np.linalg.norm(N, axis=1, keepdims=True)
    key = np.column_stack([vid, np.round(N*4000).astype(int)])
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    return V[vid[first]], N[first], inv.reshape(-1, 3)


def octahedral(n):
    n = n/np.abs(n).sum(1, keepdims=True); xy = n[:, :2].copy(); s = np.where(xy >= 0, 1, -1)
    back = n[:, 2] < 0; xy[back] = ((1-np.abs(xy[:, ::-1]))*s)[back]
    return np.round(xy*32767).astype('<i2')


def spring_anchors(q):
    """End points of the coil as mechanism.spring_solid() places them, mm in the thigh frame."""
    m, coil = gc.m, gc.m.coil
    try:
        m.coil = lambda p0, p1, *a, **k: (np.array(p0, float), np.array(p1, float))
        return m.spring_solid(q)
    finally: m.coil = coil


def hull2(p):
    """Convex outline of 2D points (monotone chain)."""
    p = np.unique(np.round(p, 4), axis=0); half = []
    for seq in (p, p[::-1]):
        h = []
        for q in seq:
            while len(h) > 1 and (h[-1][0]-h[-2][0])*(q[1]-h[-2][1])-(h[-1][1]-h[-2][1])*(q[0]-h[-2][0]) <= 0: h.pop()
            h.append(q)
        half += h[:-1]
    return np.array(half)


def collect():
    D = model(); P, I = D['parts'], D['instances']
    source = {r['code']: SOURCE[r['make_or_buy']] for r in csv.DictReader(open(CAD/'assembly/part_list.csv'))}
    parts, blobs, geoms, gid = {}, [], [], {}
    offset = drawn = 0
    stand = cfg['poses']['stand'][1]
    for code, p in P.items():
        parts[code] = dict(name=p['name'], material=MATERIAL.get(p['material'], p['material']), mat=p['material'], color=p['color'], group=p['group'],
                           mass=p['mass'], qty=p['qty'], source=source[code], printed=p['printed'], handed=p['handed'], size=np.round(p['size_mm'], 1))
        for suffix in ('L', 'R') if p['handed'] else ('',):
            raw = rawmesh(code+suffix); mesh = raw
            if code == 'L11':
                mesh = simplify(raw, (.1, .15, .25, .5), .1).copy()
                # stored along local Z from the fixed anchor, so the page can stretch the coil between its hooks
                p0, p1 = spring_anchors(stand); d = p1-p0; a = np.arctan2(d[0], d[2])
                mesh.apply_translation(-p0); T = np.eye(4); T[:3, :3] = Ry(-a); mesh.apply_transform(T)
            elif may_simplify(p): mesh = simplify(raw, (.5, .6, .7, .8), TOL)
            assert mesh.is_watertight, code
            v, n, f = shade(mesh)
            lo, span = v.min(0), np.ptp(v, axis=0).max()/65535
            idx = f.astype('<u2' if len(v) < 65536 else '<u4')
            data = [np.round((v-lo)/span).astype('<u2'), octahedral(n), idx]
            gid[code+suffix] = len(geoms)
            geoms.append(dict(part=code, verts=len(v), tris=len(f), wide=int(idx.dtype.itemsize == 4), lo=lo, step=span, at=offset))
            for a in data:
                b = a.tobytes(); b += bytes(-len(b) % 4); blobs.append(b); offset += len(b)
            if len(f) != len(raw.faces): print(f'  {code+suffix:5} {len(raw.faces):6} -> {len(f):6} triangles')
    F = fk('stand', True, True)            # explode() sorts parts by their place in the standing robot
    frames = sorted({i['frame'] for i in I}); inst, cloud = [], {}
    for i in I:
        p = P[i['part']]; M = np.array(i['matrix']); com = (M@np.append(p['com'], 1))[:3]
        R, t = F[i['frame']]; T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t*1e3
        shift = gc.explode(i, P, T@M)
        if i['part'] == 'L11': assert np.allclose(M[[0, 1, 2], [0, 1, 2]], [1, i['flip'], 1])
        else: cloud.setdefault(i['frame'], []).append(np.asarray(instance_mesh(i).vertices))
        name = i['part']+(('L' if i['flip'] == 1 else 'R') if p['handed'] else '')
        Mm = M@MIRROR if p['handed'] and i['flip'] == -1 else M      # as geometry.instance_mesh()
        drawn += geoms[gid[name]]['tris']
        inst.append([gid[name], frames.index(i['frame']), np.round(Mm[:3], 7).ravel(), np.round(com, 5), np.round(shift, 3)])
    outline = {}
    for f, v in cloud.items():
        v = np.vstack(v); outline[f] = dict(xz=hull2(v[:, [0, 2]]), y=[v[:, 1].min(), v[:, 1].max()])
    keys = ('revision', 'name', 'geometry', 'gearbox', 'poses', 'limits')
    top = spring_anchors(stand)[0]
    data = dict(cfg={k: cfg[k] for k in keys}, parts=parts, geoms=geoms, frames=frames, instances=inst, outline=outline,
                spring=dict(top=top, hook=inspect.signature(gc.m.coil).parameters['hook'].default, length=np.linalg.norm(np.subtract(*spring_anchors(stand)))))
    print(f'{len(geoms)} geometries, {sum(g["tris"] for g in geoms)} unique triangles, {len(inst)} instances, {drawn} triangles drawn')
    return data, b''.join(blobs)


def text(d):
    def conv(a):
        if isinstance(a, np.ndarray): return a.tolist()
        if isinstance(a, np.generic): return a.item()
        raise TypeError(type(a))
    return json.dumps(d, default=conv, separators=(',', ':'))


POSES = [[.5, -1.15, 0], [.98, -2.1, 0], [.14, -.42, 0], [-.2, -.22, 1.3], [1.22, -2.2, -2.7], [.31, -.87, 9.4, .77, -1.52, -4.1], [.05, -1.3, .2, 1.1, -1.0, 2.5]]


def reference(data):
    """Python side of the check: frames, spring anchors, centre of mass and overall size for each pose."""
    D = model(); out = []
    for q in POSES:
        A = fk(q, False, True); B = fk(q, True, True); m = 0; c = 0
        for i in D['instances']:
            p = D['parts'][i['part']]; R, t = B[i['frame']]; M = np.array(i['matrix'])
            c = c+p['mass']*(R@(M[:3, :3]@p['com']+M[:3, 3])*1e-3+t); m += p['mass']
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for i, p, a in scene(q, only=lambda i, p: i['part'] != 'L11'):
            lo, hi = np.minimum(lo, a.bounds[0]), np.maximum(hi, a.bounds[1])
        out.append(dict(pose=q, free={k: [R.ravel(), t] for k, (R, t) in A.items()}, ground={k: [R.ravel(), t] for k, (R, t) in B.items()},
                        spring=[spring_anchors(q[1])[1], spring_anchors(q[-2])[1]], mass=m, com=c/m, lo=lo, hi=hi))
    return out


NODE = r"""
const fs=require('fs'),K=require(process.argv[1]),{data,ref}=JSON.parse(fs.readFileSync(0));const k=K.create(data.cfg);
const e={frames:0,spring:0,com:0,size:0},up=(n,a,b)=>a.forEach((v,i)=>e[n]=Math.max(e[n],Math.abs(v-b[i])));
const items=data.instances.map(i=>[data.parts[data.geoms[i[0]].part].mass,data.frames[i[1]],i[3]]);let n=0;
for(const r of ref){for(const [g,key] of [[false,'free'],[true,'ground']]){const P=k.fk(r.pose,g);
 if(Object.keys(P).sort().join()!==Object.keys(r[key]).sort().join())throw Error('frame names differ');
 for(const f in P){up('frames',P[f].R,r[key][f][0]);up('frames',P[f].t,r[key][f][1]);n++}}
 const P=k.fk(r.pose,true),c=k.centreOfMass(P,items),x=k.extents(P,data.outline),L=r.pose.length;
 up('com',[c.mass,...c.com],[r.mass,...r.com]);up('size',[...x.lo,...x.hi],[...r.lo,...r.hi]);
 up('spring',k.springEnds(r.pose[1],data.spring.top)[1],r.spring[0]);up('spring',k.springEnds(r.pose[L-2],data.spring.top)[1],r.spring[1])}
console.log(JSON.stringify({compared:n,...e}));
"""


def check(data):
    if not shutil.which('node'): print('node not found: kinematics check skipped'); return
    msg = text(dict(data=data, ref=reference(data)))
    r = subprocess.run(['node', '-e', NODE, str(HERE/'src/kinematics.js')], input=msg, capture_output=True, text=True)
    if r.returncode: raise SystemExit(r.stderr)
    e = json.loads(r.stdout)
    print(f"kinematics check, {len(POSES)} poses, {e['compared']} frames: max error {e['frames']:.1e} (m or matrix entry), "
          f"spring anchor {e['spring']:.1e} mm, centre of mass {e['com']:.1e} m, overall size {e['size']:.1e} mm")
    assert e['frames'] < 1e-9 and e['com'] < 1e-6 and e['size'] < 1e-2 and e['spring'] < 1e-6, e


def main():
    # generate_cad.py empties these folders first and writes the two tables last
    missing = [f for f in ('parts.json', 'part_list.csv') if not (CAD/'assembly'/f).exists()]
    if missing: raise SystemExit(f'CAD/assembly/{missing[0]} is missing: run scripts/generate_cad.py, or wait for it to finish')
    t0 = time.time(); data, blob = collect()
    check(data)
    src = lambda p: (HERE/p).read_text()
    code = dict(three=src('vendor/three.bundle.min.js'), kinematics=src('src/kinematics.js'), viewer=src('src/viewer.js'))
    for k, v in code.items(): assert '</script' not in v.lower() and '<!--' not in v, k
    page = src('src/template.html')
    fill = {'{{STYLE}}': src('src/style.css'), '{{REVISION}}': cfg['revision'], '{{LICENCE}}': src('vendor/THREE_LICENSE.txt').strip(),
            '{{THREE}}': code['three'], '{{KINEMATICS}}': code['kinematics'], '{{VIEWER}}': code['viewer'],
            '{{DATA}}': text(data).replace('<', '\\u003c'), '{{GEOMETRY}}': base64.b64encode(gzip.compress(blob, 9, mtime=0)).decode()}
    for k, v in fill.items():
        assert page.count(k) == 1, k
        page = page.replace(k, v)
    out = HERE/'index.html'; out.write_text(page)
    print(f'{out}  {out.stat().st_size/1e6:.2f} MB  {time.time()-t0:.0f} s')


if __name__ == '__main__': main()
