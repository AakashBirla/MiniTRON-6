"""Linear static FEA of the load-bearing parts from their exported STEP files (mm, N, MPa).

Quadratic tetrahedra, isotropic solid material. S01 and B01 are solved as bonded assemblies with the motor
plate, gear housing and deck that bolt to them, because those parts stiffen the open rings. Loads are applied as a linear traction field on the
real bolt or bearing surfaces with the exact force and moment. Printed parts are solved as solid ABS;
results are then corrected for walls + infill by shell_factor(). Layer bonding, creep, fatigue, bolt
preload and impact are not modelled.

    python engineering/finite_element.py            all parts
    python engineering/finite_element.py L05 A08    selected parts
"""
import hashlib, json, time
from model import *
import gmsh
from skfem import Basis, FacetBasis, MeshTet, ElementVector, ElementTetP2, LinearForm, asm
from skfem import BilinearForm
from skfem.helpers import ddot, sym_grad, trace
from skfem.models.elasticity import lame_parameters

STEP, OUT = ROOT/'CAD/step', ROOT/'engineering/structural_analysis'
MAT = {'abs': dict(E=1900., nu=.36, limit=33., weak=18., note='typical printed ABS, estimate: 33 MPa along beads, 18 MPa across layers'),
       'alloy': dict(E=69000., nu=.33, limit=276., weak=276., note='6061-T6 handbook yield')}


def loads():
    """Joint wrenches of a 100 mm drop from jump_sim.py, doubled so that ONE leg takes the landing, plus 15 percent side load."""
    d = json.loads((ROOT/'engineering/dynamics/jump_results.json').read_text()); w = d['reactions_100mm']; out = {}
    Fz = next(x['peak_contact_N'] for x in d['drops'] if abs(x['drop_mm']-100) < 1)
    drop_ = {'hip': [0, 0, -(A+B+RW)*.75], 'knee': [0, 0, -(B+RW)], 'axle': [0, 0, -RW]}
    for n in w:                                               # force and moment on the child, child frame, N and N mm
        F, M = 2*np.array(w[n]['F']), 2*np.array(w[n]['M']); side = np.array([0, -.15*np.linalg.norm(F), 0])
        out[n] = (F+side, (M+np.cross(drop_[n], side))*1e3)
    k = w['knee']['knee']; lever = pins()[0]*1e3; along = Ry(-k)@np.array([0, 0, 1.]); arm = float(np.cross(lever, along)[1])
    out.update(Fz=Fz, k=k, lever=lever, along=along, arm=arm, rod=float(out['knee'][1][1]/arm), spring=spring_force(-k)); return out


def cases():
    L = loads(); hip6 = [(-0., -8.7), (0, 8.7), (7.5, -4.3), (7.5, 4.3), (-6.2, -6.2), (-6.2, 6.2)]; yw = G['wheel_y']*1e3; yk = G['knee_y']*1e3; yh = G['hip_y']*1e3
    lug = [(x, z) for x in (-22.6, 22.6) for z in (-22.6, 22.6)]; Tm = torque('hip', DRV['hip']['peak_A'])/DRV['hip']['efficiency']*1e3
    (Fk, Mk), (Fh, Mh) = L['knee'], L['hip']; pin = L['rod']*L['along']            # rod + spring force on the lever pin, shin frame
    bear = Ry(L['k'])@(-(Fk-pin)); Mb = Ry(L['k'])@(-Mk*[1, 0, 1])                  # what the knee bearings push onto the thigh, thigh frame
    ccw = lambda pts, F: [(F*z/np.hypot(x, z), 0, -F*x/np.hypot(x, z)) for x, z in pts]
    rad = 16.5; tri = [(rad, 0), (-8.25, 14.29), (-8.25, -14.29)]
    Mw = -Mk-np.cross([0, 0, -B*1e3], -Fk)                                          # same knee wrench expressed at the axle
    rim = Ry(0)@np.array([0, .15*L['Fz'], L['Fz']])
    c = {
     'T01': dict(mat='abs', fix=[(1.65, x, z, 61, 77.2) for x, z in hip6[:4]]+[(1.7, x, z, 61, 67.2) for x, z in hip6[4:]]+[(12.48, 0, 0, 61, 68.5)],
                 load=[([(11.03, 0, -150, 76.7, 83.9)], (0, yk, -150), bear, Mb)], infill=.55, say='knee bearing reaction with lateral wheel offset, clamped at the hip output'),
     'S01': dict(mat='abs', parts=[('S01L', 'abs', (0, 0, 0)), ('A12', 'alloy', (0, 39, -150)), ('A10', 'abs', (0, 39, -150))], sizes=(12., 8.),
                 fix=[(2., 0, z, 67.2, 73.1) for z in (-24, -41, -58)]+[(4.03, 0, 0, 67, 76.5)],
                 load=[([(21.02, 0, -150, 90.8, 98.)], (0, yk, -150), -Fk, Mw)], infill=.4, say='wheel load at the output bearing, shin with motor plate and gear housing bonded, clamped at the shin lever'),
     'L05': dict(mat='alloy', fix=[(1.7, 0, z, 63.6, 67.4) for z in (-24, -41, -58)]+[(4.02, 0, 0, 62.2, 67.4)],
                 load=[([(1.68, L['lever'][0], L['lever'][2], 62.2, 67.4)], (L['lever'][0], 72.8, L['lever'][2]), pin, (0, 0, 0))], say='rod and spring force on the lever pin, rod plane 8 mm outboard'),
     'L01': dict(mat='alloy', fix=[(1.65, x, z, 60.9, 66.1) for x, z in hip6],
                 load=[([(1.68, 13.4, 19.9, 60.9, 66.1)], (13.4, 71.3, 19.9), np.array(ccw([(13.4, 19.9)], abs(L['rod']))[0]), (0, 0, 0))], say='same rod force, perpendicular to the crank'),
     'A08': dict(mat='abs', fix=[(2., x, z, 54.6, 60.4) for x, z in hip6],
                 load=[([(1.5, x, z, 47.9, 51.3)], (x, 46.0, z), np.array(f), (0, 0, 0)) for (x, z), f in zip(tri, ccw(tri, Tm/3/rad))], infill=1., say='planet pin forces at 15 A motor current, load taken at half the front carrier'),
     'W01': dict(mat='abs', fix=[(1.7, x, z, 99.2, 102.6) for x, z in hip6]+[(17., 0, 0, 99.2, 104)],
                 load=[('rim', (0, yw, -RW*1e3), rim, (0, 0, 0))], infill=1., say='radial contact load with side load, shared by a 50 degree arc under the 6 mm tread'),
     'B01': dict(mat='abs', parts=[('B01L', 'abs', (0, 0, 0)), ('B02', 'abs', (0, 0, 0)), ('simple housing', 'abs', (0, .7, 0)), ('simple can', 'abs', (0, .7, 0)), ('simple plate', 'alloy', (0, .7, 0))], sizes=(10., 7.), half=True,
                 fix='midplane', load=[([(21.02, 0, 0, 51.8, 55.7)], (0, yh, 0), -Fh, -Mh)], infill=1., say='hip bearing reaction with the full sideways couple; side plate and lower deck from CAD, gear housing, motor can with foot and motor plate as plain rings, all bonded; deck clamped on the robot centre plane, plate top held sideways at the two power shelf screws', hold_y=[(2., -23, 52.6, 73.5, 79.1), (2., 4, 52.6, 73.5, 79.1)]),
    }
    return c, L


def simple(occ, f):
    """Hip module parts without screws, slots and teeth, module axis on y, same envelope as A10, A11 and A12."""
    c = lambda y, h, rad: (3, occ.addCylinder(0, y, 0, 0, h, 0, rad))
    if f == 'simple housing': return occ.cut([c(35, 19.9, 32.)], [c(34, 17.9, 26.6), c(50, 6, 21.02)])[0]
    if f == 'simple plate': return [c(6, 5, 29.2)]
    return occ.fuse(occ.cut([c(11, 24, 29.2)], [c(10, 26, 26.6)])[0], occ.cut([(3, occ.addBox(-10, 20.4, 24, 20, 14.6, 12.5))], [c(10, 26, 27.2)])[0])[0]


def mesh_step(name, size, case):
    """Mesh one STEP part or a bonded assembly. Returns the mesh and the material index of every tetrahedron."""
    gmsh.initialize()
    try:
        o = gmsh.option.setNumber; occ = gmsh.model.occ; o('General.Terminal', 0); o('General.NumThreads', 2); o('Mesh.MeshSizeMax', size); o('Mesh.MeshSizeMin', .25*size); o('Mesh.MeshSizeFromCurvature', 9 if 'parts' not in case else 5); o('Mesh.Algorithm3D', 10 if 'parts' not in case else 1)
        parts = case.get('parts', [(name, case['mat'], (0, 0, 0))]); vols = []
        for f, mat, t in parts:
            v = simple(occ, f) if f.startswith('simple') else occ.importShapes(str(STEP/(f+'.step'))); occ.translate(v, *t)
            if f == 'A10':                                    # ring teeth smeared into a smooth bore, they only cost elements here
                o1 = (3, occ.addCylinder(0, 35.05, 0, 0, 12.9, 0, 30.)); o2 = (3, occ.addCylinder(0, 35.05, 0, 0, 12.9, 0, 25.9)); ring = occ.cut([o1], [o2])[0]
                occ.translate(ring, *t); v = occ.fuse(v, ring)[0]
            if case.get('half') and f == 'B02': v = occ.intersect(v, [(3, occ.addBox(-100, 0, 0, 300, 100, 100))])[0]
            vols.append((v, mat))
        if len(vols) > 1:
            flat = [x for v, _ in vols for x in v]; owner_ = [m for v, m in vols for _ in v]; _, mp = occ.fragment(flat[:1], flat[1:]); mats = {}
            for m_, out in zip(owner_, mp):
                for d, tag in out: mats.setdefault(tag, m_)
        else: mats = {tag: vols[0][1] for _, tag in vols[0][0]}
        occ.synchronize(); gmsh.model.mesh.generate(3)
        ids, xyz, _ = gmsh.model.mesh.getNodes(); a = ids.argsort(); T, C = [], []; keys = list(MAT)
        for tag, m_ in mats.items():
            cells = gmsh.model.mesh.getElementsByType(4, tag)[1].reshape(-1, 4); T.append(np.searchsorted(ids[a], cells)); C += [keys.index(m_)]*len(cells)
        T = np.vstack(T); used = np.unique(T); new = np.zeros(len(ids), int); new[used] = np.arange(len(used))
        return MeshTet(xyz.reshape(-1, 3)[a][used].T.copy(), new[T].T.copy()), np.array(C)
    finally: gmsh.finalize()


def faces(m, sel):
    x, y, z = m.p; hit = np.zeros(m.p.shape[1], bool)
    if sel == 'midplane': rows = [y < .01]
    elif sel == 'rim':
        r = np.hypot(x, z); hit = (abs(r-57.5) < .05) & (z < -57.5*cos(radians(25)))
        rows = [hit]
    else: rows = [(abs(np.hypot(x-cx, z-cz)-r) < .07) & (y > lo-.01) & (y < hi+.01) for r, cx, cz, lo, hi in sel]
    out = []
    bnd = m.boundary_facets(); tri = m.facets[:, bnd]
    for q in rows:
        f = bnd[q[tri].all(0)]
        if not len(f): raise RuntimeError(f'no faces for {sel}')
        out.append(f)
    return np.unique(np.concatenate(out))


@BilinearForm
def stiffness(u, v, w):
    e, d = sym_grad(u), sym_grad(v); return 2*w['mu']*ddot(e, d)+w['lam']*trace(e)*trace(d)


def solve(name, case, size):
    m, kind = mesh_step(name, size, case); el = ElementVector(ElementTetP2()); b = Basis(m, el, intorder=2); vals = [lame_parameters(q['E'], q['nu']) for q in MAT.values()]
    lam, mu = (np.array([v[i] for v in vals])[kind][:, None]*np.ones(b.dx.shape[1]) for i in (0, 1))
    fixed = b.get_dofs(facets=faces(m, case['fix'])).all()
    if 'hold_y' in case:
        q = np.zeros(m.p.shape[1], bool); x, y, z = m.p
        for r_, cx, cy, lo, hi in case['hold_y']: q |= (abs(np.hypot(x-cx, y-cy)-r_) < .07) & (z > lo) & (z < hi)
        assert q.sum() > 6; bf = m.boundary_facets(); d = b.get_dofs(facets=bf[q[m.facets[:, bf]].all(0)]).all(); fixed = np.union1d(fixed, d[np.isin(d, np.r_[b.nodal_dofs[1], b.edge_dofs[1]])])
    K = asm(stiffness, b, lam=lam, mu=mu).tocsc(); F = np.zeros(b.N); total = np.zeros(3)
    for sel, at, force, moment in case['load']:
        fb = FacetBasis(m, el, facets=faces(m, sel), intorder=4); X = fb.global_coordinates().value; c = np.asarray(at, float); ctr = (X*fb.dx).sum((1, 2))/fb.dx.sum()
        r = X-ctr[:, None, None]; modes = []
        for i in range(3): e = np.zeros_like(X); e[i] = 1; modes.append(e)
        for i in range(3): e = np.zeros(3); e[i] = 1; modes.append(np.cross(np.broadcast_to(e[:, None, None], X.shape), r, axis=0)/10)
        res = np.array([np.r_[(t*fb.dx).sum((1, 2)), (np.cross(r, t, axis=0)*fb.dx).sum((1, 2))] for t in modes]).T
        rhs = np.r_[force, np.asarray(moment)+np.cross(c-ctr, force)]; co = np.linalg.solve(res, rhs); T = sum(k*t for k, t in zip(co, modes))
        F += asm(LinearForm(lambda v, w: sum(w['t'][i]*v[i] for i in range(3))), fb, t=T); total += force
    free = np.setdiff1d(np.arange(b.N), fixed); H = K[free][:, free].tocoo(); t0 = time.time()
    from cvxopt import matrix, spmatrix, cholmod
    low = H.row >= H.col; A_ = spmatrix(H.data[low], H.row[low], H.col[low], H.shape); x = matrix(F[free]); cholmod.linsolve(A_, x)
    u = np.zeros(b.N); u[free] = np.array(x).ravel(); reac = (K@u-F)[fixed]
    got = np.array([reac[np.isin(fixed, b.nodal_dofs[i]) | np.isin(fixed, b.edge_dofs[i])].sum() for i in range(3)])
    gr = b.interpolate(u).grad; e = .5*(gr+gr.swapaxes(0, 1)); tr = np.trace(e); s = 2*mu*e+lam*np.eye(3)[:, :, None, None]*tr; own = kind == list(MAT).index(case['mat'])
    lay = np.sqrt(np.maximum(s[1, 1], 0)**2+3*(s[0, 1]**2+s[2, 1]**2)); lay = (lay*b.dx).sum(1)/b.dx.sum(1)       # pull and shear across layers (all parts print with Y up)
    dev = s-np.eye(3)[:, :, None, None]*np.trace(s)/3
    vm = np.sqrt(1.5*(dev**2).sum((0, 1))); cell = (vm*b.dx).sum(1)/b.dx.sum(1); vol = b.dx.sum(1)
    def p(q, f=cell): o = np.argsort(f[own]); return float(np.interp(q, np.cumsum(vol[own][o])/vol[own].sum(), f[own][o]))
    up = u[b.nodal_dofs]; i = int(np.where(own, cell, 0).argmax())
    r = dict(size_mm=size, tets=m.nelements, dofs=int(b.N), volume_mm3=float(vol.sum()), p99_MPa=p(.99), p999_MPa=p(.999), layer_p999_MPa=p(.999, lay), peak_MPa=float(cell[i]), peak_at_mm=m.p[:, m.t[:, i]].mean(1).round(1).tolist(),
             disp_mm=float(np.linalg.norm(up, axis=0).max()), reaction_error_N=float(np.linalg.norm(got+total)), solve_s=round(time.time()-t0, 1))
    return r, m, cell, up


def shell_factor(name, infill, wall=1.8):
    """Bending stiffness of solid section over printed section (walls solid, infill modulus ~ density^1.5), median along the long axis."""
    if not infill or infill >= 1: return 1.
    import trimesh
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    f = next(p for p in (ROOT/'CAD/components').glob('*.stl') if p.stem.split('_')[0].split('-')[0] in (name, name+'L')); t = trimesh.load_mesh(f); out = []
    def I(poly):
        g = np.zeros(3); polys = getattr(poly, 'geoms', [poly])
        for q in polys:
            for ring, sg in [(q.exterior, 1)]+[(r, -1) for r in q.interiors]:
                x, y = np.array(ring.coords).T; cr = x[:-1]*y[1:]-x[1:]*y[:-1]; s = np.sign(cr.sum())*sg
                g += s*np.array([cr.sum()/2, (cr*(x[:-1]+x[1:])).sum()/6, (cr*(x[:-1]**2+x[:-1]*x[1:]+x[1:]**2)).sum()/12])
        return g[2]-g[1]**2/g[0]
    for z in np.linspace(t.bounds[0][2]+.2*t.extents[2], t.bounds[1][2]-.25*t.extents[2], 9):
        sec = t.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1])
        if sec is None: continue
        rings = [Polygon(d[:, :2]) for d in sec.discrete if len(d) > 3]; rings = [r.buffer(0) for r in rings if r.area > 4]
        whole_ = Polygon()
        for r in sorted(rings, key=lambda r: -r.area): whole_ = whole_.symmetric_difference(r)
        core = whole_.buffer(-wall); a = I(whole_)
        out.append(a/(a-(1-infill**1.5)*I(core)) if core.area > 1 else 1.)
    return float(np.median(out))


def main(names=None):
    import sys
    cs, L = cases(); names = names or list(cs)
    for n in names:
        c = cs[n]; runs = []; sizes = c.get('sizes', (6., 4.) if c['mat'] == 'abs' and n not in ('A08',) else (3., 2.))
        for z in sizes:
            r, m, cell, up = solve(n, c, z); runs.append(r); print(n, r, flush=True)
        f = shell_factor(n, c.get('infill')) if c['mat'] == 'abs' else 1.; mt = MAT[c['mat']]; q = runs[-1]
        out = dict(part=n, load=c['say'], material=mt, contact_force_N=L['Fz'], knee_force_N=float(np.linalg.norm(L['knee'][0])), lever_force_N=float(L['rod']), runs=runs, print_factor=f, printed_p999_MPa=q['p999_MPa']*f, printed_disp_mm=q['disp_mm']*f,
                   sf_strong=mt['limit']/(q['p999_MPa']*f), sf_layers=mt['weak']/(q['layer_p999_MPa']*f), mesh_change_percent=100*(runs[-1]['p999_MPa']/runs[0]['p999_MPa']-1),
                   step_sha256=hashlib.sha256((STEP/(c['parts'][0][0]+'.step' if 'parts' in c else n+'.step')).read_bytes().split(b'DATA;', 1)[1]).hexdigest())
        (OUT/f'{n}.json').write_text(json.dumps(out, indent=1)+'\n'); np.savez_compressed(OUT/f'{n}_field.npz', p=m.p.astype('f4'), t=m.t.astype('i4'), vm=cell.astype('f4'), u=up.astype('f4'))
        print('==', n, 'print factor', round(f, 2), 'p99.9', round(out['printed_p999_MPa'], 2), 'MPa SF along/across', round(out['sf_strong'], 2), round(out['sf_layers'], 2), 'disp', round(out['printed_disp_mm'], 2), flush=True)


if __name__ == '__main__': main(sys.argv[1:])
