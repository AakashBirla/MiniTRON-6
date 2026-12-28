"""Regenerate every manufacturing file, the assembly manifest and rigid-body mass properties.

  python scripts/generate_cad.py            full export (STEP, STL, 3MF, DXF, assemblies)
  python scripts/generate_cad.py --quick    meshes and mass properties only
"""
import csv, sys, time
from concurrent.futures import ProcessPoolExecutor
import numpy as np, trimesh
from common import *
sys.path.insert(0, str(CAD/'parametric_source'))
import cadquery as cq
import mechanism as m

COLORS = dict(ice='C9CDD1', orange='E8762C', steel='9AA5AD', alloy='C6CBD0', graphite='33383F', slate='565C64',
              rubber='1B1C1E', battery='3E5C8A', brass='C79A4B', pcb='1D6B4F', red='C8352B', visor='14171B')
FLAT = {'L01', 'L02', 'L03', 'L04', 'L05', 'A12'}            # 5 mm 6061 sheet parts
PR = cfg['printing']


def printed_mass(solid, infill):
    """Shell plus infill estimate: walls and skins of wall_mm, remainder at the infill fraction."""
    v, a = solid.Volume(), solid.Area()
    skin = min(v, a*PR['wall_mm']*.92)
    return (skin+(v-skin)*(infill if infill is not None else PR['infill']))*PR['density']*1e-9


def cq_loc(M):
    from OCP.gp import gp_Trsf
    t = gp_Trsf(); t.SetValues(*[float(x) for x in M[:3].ravel()])
    return cq.Location(t)


def shape_at(solid, M):
    """Place a solid by a 4x4 that may contain a reflection."""
    if np.linalg.det(M[:3, :3]) < 0:
        F = np.diag([1., -1., 1., 1.]); solid = solid.mirror('XZ'); M = M@F
    return solid.located(cq_loc(M))


def export_part(args):
    code, step, flat, printed, handed = args
    s = cq.importers.importStep(str(step)).val()
    for suffix, sol in ((('L', s), ('R', s.mirror('XZ'))) if handed else (('', s),)):
        n = code+suffix
        sol.exportStl(str(CAD/'components'/(n+'.stl')), .06, .22, relative=False, parallel=False)
        t = trimesh.load_mesh(CAD/'components'/(n+'.stl'))
        if printed:
            t = orient(code, t, suffix == 'R'); t.export(CAD/'stl'/(n+'.stl')); t.export(CAD/'3mf'/(n+'.3mf'))
        if handed: sol.exportStep(str(CAD/'step'/(n+'.step')))
    if flat:
        y = s.BoundingBox().ymin
        w = cq.Workplane('XZ', origin=(0, y+2.5, 0)).add(s).section().val() if False else None
        face = max((f for f in s.Faces() if f.geomType() == 'PLANE' and abs(f.normalAt().y) > .99), key=lambda f: f.Area())
        fl = face.rotate(cq.Vector(0, 0, 0), cq.Vector(1, 0, 0), 90 if face.normalAt().y < 0 else -90)
        c = fl.BoundingBox(); fl = fl.translate(cq.Vector(-c.xmin, -c.ymin, -c.zmin))
        cq.exporters.exportDXF(cq.Workplane().newObject(fl.Wires()), str(CAD/'dxf'/(code+'_5mm_6061.dxf')))
    return code, bool(t.is_volume), t.extents.tolist()


# print orientation: axis that points up on the bed, in part coordinates
UP = {'A04': '+y', 'A07': '+y', 'A08': '-y', 'A10': '-y', 'A11': '-y', 'A15': '+y', 'T01': '-y', 'T02': '-y', 'T03': '-y', 'S01': '-y',
      'W01': '-y', 'B01': '-y', 'B02': '+z', 'B03': '-z', 'B04': '-z', 'B05': '-x', 'B06': '+x', 'B07': '-z', 'B08': '+z', 'B09': '+z',
      'B10': '-y', 'B11': '-x'}


def orient(code, t, mirrored=False):
    """Turn a part so its print direction points up. A mirrored part (reflected in y) needs the mirrored direction."""
    d = {'x': [1, 0, 0], 'y': [0, 1, 0], 'z': [0, 0, 1]}[UP.get(code, '+z')[1]]
    v = np.array(d, float)*(1 if UP.get(code, '+z')[0] == '+' else -1)*([1, -1, 1] if mirrored else 1)
    t = t.copy(); t.apply_transform(trimesh.geometry.align_vectors(v, [0, 0, 1])); t.apply_translation(-t.bounds[0]); return t


def coupon():
    """Fit test print: bearing seats, dowel, insert and clearance holes in steps, 8 mm thick."""
    b = cq.Workplane('XY').box(120, 62, 8).edges('|Z').fillet(4)
    for k, d in enumerate((42.0, 42.1)): b = b.cut(cq.Workplane('XY').center(-34+48*k, 6).circle(d/2).extrude(20, both=True))
    for k, d in enumerate((22.0, 22.1)): b = b.cut(cq.Workplane('XY').center(46, 17-29*k).circle(d/2).extrude(20, both=True))
    for k, d in enumerate((2.95, 3.0, 3.05, 3.1, 3.3, 3.9, 4.0, 4.1, 9.95, 10.05)): b = b.cut(cq.Workplane('XY').center(-54+8*k+(5 if k > 7 else 0)+(6 if k > 8 else 0), -24.5).circle(d/2).extrude(20, both=True))
    cq.exporters.export(b.translate((0, 0, 4)), str(CAD/'stl/TEST_fit_coupon.stl')); assert b.solids().size() == 1


def main(quick):
    t0 = time.time()
    for d in ['assembly', 'stl', 'step', '3mf', 'dxf', 'components']:
        (CAD/d).mkdir(exist_ok=True, parents=True)
        for f in (CAD/d).iterdir():
            if f.is_file(): f.unlink()
    P, I = m.build()
    print('modelled', len(P), 'parts,', len(I), 'instances', round(time.time()-t0, 1), 's', flush=True)
    parts, jobs = {}, []
    for code, p in P.items():
        s = p['solid']; assert s.isValid(), code
        V = s.Volume()
        kg = p['mass_g']/1e3 if p['mass_g'] else printed_mass(s, p['infill']) if p['printed'] else V*m.RHO[p['material']]*1e-6
        inertia = np.array(cq.Shape.matrixOfInertia(s))*kg/V*1e-6
        n = sum(i['part'] == code for i in I)
        bb = s.BoundingBox()
        parts[code] = dict(name=p['name'], material=p['material'], color=COLORS[p['color']], group=p['group'], printed=p['printed'], handed=p['handed'],
                           buy=p['buy'], infill=p['infill'], qty=n, mass=kg, volume_mm3=V, area_mm2=s.Area(), com=np.array(s.Center().toTuple()), inertia_mm=inertia,
                           size_mm=[bb.xlen, bb.ylen, bb.zlen], up=UP.get(code))
        step = CAD/'step'/(code+'.step'); s.exportStep(str(step))
        jobs.append((code, step, code in FLAT, p['printed'], p['handed']))
    with ProcessPoolExecutor(6) as ex:
        for code, ok, ext in ex.map(export_part, jobs):
            parts[code]['watertight'] = ok
            if parts[code]['printed']: parts[code]['bed_mm'] = ext
    print('meshes', round(time.time()-t0, 1), 's; not watertight:', [c for c, p in parts.items() if not p['watertight']], flush=True)
    coupon()
    dump(CAD/'assembly/parts.json', dict(parts=parts, instances=I))
    masses(parts, I)
    with open(CAD/'assembly/part_list.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow('code name qty material group make_or_buy mass_each_g size_x size_y size_z print_up infill'.split())
        for c, p in parts.items():
            kind = 'print' if p['printed'] else 'buy' if p['buy'] or p['group'] == 'fastener' else 'laser cut' if c in FLAT else 'machine'
            w.writerow([c, p['name'], p['qty'], p['material'], p['group'], kind, round(p['mass']*1e3, 2), *[round(v, 1) for v in p['size_mm']], p['up'] if p['printed'] else '', p['infill'] if p['printed'] else ''])
    if not quick:
        F = fk('stand', True, True)
        for name, ex in (('MiniTRON6', False), ('MiniTRON6_exploded', True)):
            a = cq.Assembly(name=name); cache = {}
            for k, i in enumerate(I):
                R, t = F[i['frame']]; T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t*1e3
                M = T@i['matrix']
                if ex: M[:3, 3] += explode(i, parts, M)
                refl = np.linalg.det(M[:3, :3]) < 0
                key = (i['part'], refl)
                if key not in cache: cache[key] = P[i['part']]['solid'].mirror('XZ') if refl else P[i['part']]['solid']
                if refl: M = M@np.diag([1., -1., 1., 1.])
                c = parts[i['part']]['color']
                a.add(cache[key], name=f"{i['part']}_{k}", loc=cq_loc(M), color=cq.Color(*(int(c[j:j+2], 16)/255 for j in (0, 2, 4))))
            a.export(str(CAD/'assembly'/(name+'.step')))
            print(name, 'STEP', round(time.time()-t0, 1), 's', flush=True)


HIP_Z = float(fk('stand', True)['base_link'][1][2]*1e3)


def explode(i, parts, M):
    """Offset in mm for the exploded assembly, by functional group."""
    p = parts[i['part']]; c = (M@np.append(np.array(p['com']), 1))[:3]; s = 1 if c[1] > 1 else -1 if c[1] < -1 else 0
    fr, g, code = i['frame'], p['group'], i['part']
    w = 'wheel' in fr and not fr.endswith('_wheel') or fr.endswith('_wheel') or (g in ('motor', 'gear', 'actuator', 'sensor') and 'shank' in fr)
    e = np.zeros(3)
    if g == 'shell': e += {'B07': [0, 0, 190], 'B08': [0, 0, 250], 'B05': [190, 0, 60], 'B11': [250, 0, 80], 'B06': [-170, 0, 60], 'B09': [0, s*150, 120], 'B10': [60, s*330, 0]}[code]
    elif g == 'electronics': e += [0, 0, 100] if code != 'E10' else [-230, 0, 100]
    elif g == 'chassis': e += {'B01': [0, s*70, 0], 'B02': [0, 0, 40], 'B03': [0, 0, 165], 'B04': [0, 0, 125], 'B12': [0, 0, 95], 'B13': [0, 0, 95]}[code]
    elif fr.endswith(('thigh', 'shank', 'wheel')) and g not in ('gear',): e += [0, s*{'thigh': 190, 'shank': 230, 'wheel': 330}[fr.split('_')[1]], -20]
    elif g == 'linkage': e += [0, s*140, 0]
    if g == 'fastener' and ('_sun' in fr or '_planet' in fr): g = 'gear'
    elif g == 'fastener' and fr.endswith(('crank', 'bell', 'rod1', 'rod2')): e += [0, s*140, 0]
    if g == 'fastener' and fr == 'base_link':                # screws follow the part they hold
        zr = c[2]-HIP_Z
        if abs(c[1]) > 44: e += [0, s*70, 0]
        elif zr < 34: g = 'actuator'
        elif zr < 45: e += [0, 0, 40]
        else: e += [0, 0, 165]
    if g in ('gear', 'motor', 'actuator', 'sensor'):
        # spread each module along its own axis
        y0 = {'hip': m.Y0['hip'], 'knee': m.Y0['knee'], 'wheel': m.Y0['wheel']}[next((k for k in ('hip', 'knee', 'wheel') if k in fr), 'wheel' if 'shank' in fr or 'wheel' in fr else 'hip')]
        u = abs(c[1])-y0
        base = 230 if w else 0
        e = np.array([0, s*(base+(u-20)*(1.6 if w else 1.5)), -20 if w else -90.]) 
    return e


def masses(parts, I):
    F = fk('stand', aux=True)
    out = lump(parts, I, F, REAL, owner); dump(MASS, out)
    # second set for the closed-loop model: cranks and rods stay separate bodies
    loop = [f'{s}_{b}' for s in sides for b in ('crank', 'bell', 'rod1', 'rod2')]
    own = lambda f: f if f in loop else f.split('_')[0]+'_crank' if 'knee_planet' in f else owner(f)
    dump(MASS.with_name('links_closed_loop.json'), lump(parts, I, F, REAL+loop, own))
    for l, d in out.items(): print(f"  {l:12} {d['mass']*1e3:7.1f} g  com {np.round(d['com']*1e3, 1)}")
    M, c = whole(); print('total kg', round(M, 3), 'COM mm', np.round(c*1e3, 1), flush=True)
    return out


def lump(parts, I, F, bodies, owner):
    acc = {k: [] for k in bodies}
    for i in I:
        p = parts[i['part']]; own = owner(i['frame'])
        R0, t0 = F[own]; R1, t1 = F[i['frame']]
        M = i['matrix']; Rr = R0.T@R1@M[:3, :3]
        c = R0.T@(R1@((M[:3, :3]@p['com']+M[:3, 3])*1e-3)+t1-t0)
        acc[own].append((p['mass'], c, Rr@p['inertia_mm']@Rr.T*1e-6))
    out = {}
    for l, ps in acc.items():
        M = sum(a[0] for a in ps); c = sum(a[0]*a[1] for a in ps)/M; J = np.zeros((3, 3))
        for a, x, K in ps:
            d = x-c; J += K+a*(d@d*np.eye(3)-np.outer(d, d))
        out[l] = dict(mass=M, com=c, inertia=J)
    return out


if __name__ == '__main__': main('--quick' in sys.argv)
