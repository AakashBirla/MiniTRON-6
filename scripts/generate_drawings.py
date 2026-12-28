"""Workshop drawings (PDF, A4 landscape) for every part that is not printed or bought, plus assembly and fits sheets.

Outlines and hole tables come from the exported STEP files, so they follow the CAD after regeneration.
"""
import csv
import cadquery as cq
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.image import imread
from geometry import *
OUTD = CAD/'drawings'; INK, SOFT, ACC = '#1C2226', '#6B747B', '#B8481A'
MM = 1/25.4; W, H = 297, 210
plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 8, 'svg.fonttype': 'none', 'pdf.fonttype': 42})
FLAT = {'A12': ('Motor plate', 6), 'L01': ('Knee motor crank', 2), 'L02': ('Hip bell crank', 2), 'L03': ('Drive rod', 2), 'L04': ('Thigh rod', 2), 'L05': ('Shin lever', 2)}
NOTE = {1.27: 'drill 2.5, tap M3', 1.65: 'dia 3.3 through (M3 clearance)', 1.68: 'drill 3.3, tap M4', 1.7: 'dia 3.4 through, 90 deg countersink to dia 6.2', 4.02: 'ream dia 8 F8 (axle sleeve)', 5.0: 'dia 10 +0.1/0', 5.4: 'dia 10.8 +0.2/0 (rotor clearance)',
        6.52: 'bore dia 13 J7, seat for 624ZZ', 18.52: 'bore dia 37 J7, seat for 6805ZZ'}


def page(pdf, title, code, note='', scale='', mat='', qty=''):
    f = plt.figure(figsize=(W*MM, H*MM)); a = f.add_axes([0, 0, 1, 1]); a.set(xlim=(0, W), ylim=(0, H)); a.axis('off'); a.add_patch(plt.Rectangle((7, 7), W-14, H-14, fill=False, lw=.8, ec=INK))
    a.plot([7, W-7], [25, 25], color=INK, lw=.8)
    for x in (112, 160, 205, 238): a.plot([x, x], [7, 25], color=INK, lw=.5)
    a.text(11, 17.5, title, size=12, weight='bold', color=INK, va='center'); a.text(11, 11.5, 'MiniTRON-6 revision '+cfg['revision'], size=7.5, color=SOFT, va='center')
    for x, k, v in ((114, 'Part number', code), (162, 'Material', mat), (207, 'Quantity', qty), (240, 'Scale, units', scale)): a.text(x, 21.5, k, size=6, color=SOFT); a.text(x, 13.5, v, size=8.5, color=INK, va='center')
    if note: a.text(11, 29, note, size=7.2, color=INK, va='bottom', linespacing=1.45)
    return f, a


def dim(a, p, q, txt, off, vert=False):
    """Dimension with extension lines; p, q in sheet mm."""
    if vert: a.plot([p[0], off], [p[1]]*2, color=SOFT, lw=.35); a.plot([q[0], off], [q[1]]*2, color=SOFT, lw=.35); s, e = (off, p[1]), (off, q[1])
    else: a.plot([p[0]]*2, [p[1], off], color=SOFT, lw=.35); a.plot([q[0]]*2, [q[1], off], color=SOFT, lw=.35); s, e = (p[0], off), (q[0], off)
    a.annotate('', s, e, arrowprops=dict(arrowstyle='<|-|>', lw=.6, color=INK, shrinkA=0, shrinkB=0, mutation_scale=6)); a.text((s[0]+e[0])/2, (s[1]+e[1])/2, txt, size=8, ha='center', va='center', rotation=90 if vert else 0, color=INK, bbox=dict(fc='white', ec='none', pad=1.2))


def flat(pdf, code):
    s = cq.importers.importStep(str(CAD/'step'/(code+'.step'))); bb = s.val().BoundingBox(); sc = min(2., 150/bb.zlen, 118/bb.xlen) if bb.zlen < 1.3*bb.xlen else min(2., 118/bb.zlen, 118/bb.xlen)
    rot = bb.zlen > 1.3*bb.xlen; sc = min(2., 150/(bb.zlen if rot else bb.xlen), 118/(bb.xlen if rot else bb.zlen)); sc = next(k for k in (2., 1.5, 1., .5) if k <= sc+1e-6)
    T = (lambda x, z: (-z, x)) if rot else (lambda x, z: (x, z)); f3, a = page(pdf, FLAT[code][0], code, scale=f'{sc:g}:1 on A4, mm', mat='6061-T6 sheet, 5.0 mm', qty=str(FLAT[code][1]))
    top = max((f for f in s.faces('%PLANE').vals() if abs(f.normalAt().y) > .99), key=lambda f: f.Area()); pts = np.array([T(p.x, p.z) for w in [top.outerWire()] for p in w.positions(np.linspace(0, 1, 400))]); lo, hi = pts.min(0), pts.max(0); o = np.array([max(90, 28+(hi[0]-lo[0])/2*sc)-(lo[0]+hi[0])/2*sc, 118-(lo[1]+hi[1])/2*sc]); P = lambda x, z: np.array(T(x, z))*sc+o
    q = pts*sc+o; a.fill(*q.T, fc='#EDEFF0', ec=INK, lw=1.)
    holes = {}
    for f in s.faces('%CYLINDER').vals():
        c = f._geomAdaptor().Cylinder(); d = c.Axis().Direction()
        if abs(d.Y()) > .99: l = c.Axis().Location(); key = (round(l.X(), 2)+0., round(l.Z(), 2)+0.); holes[key] = min(holes.get(key, 99), round(c.Radius(), 2))
    for w in top.innerWires():
        r = np.array([T(p.x, p.z) for p in w.positions(np.linspace(0, 1, 120))])*sc+o; a.fill(*r.T, fc='white', ec=INK, lw=.9)
    rings = [b for b in (w.BoundingBox() for w in top.innerWires()) if abs(b.xlen-b.zlen) < .15]      # round openings only, not slots
    rows = []; H_ = sorted(((x, z, r) for (x, z), r in holes.items() if any(np.hypot((b.xmin+b.xmax)/2-x, (b.zmin+b.zmax)/2-z) < .06 for b in rings)), key=lambda h: (h[2], h[0], h[1]))
    for n, (x, z, r) in enumerate(H_, 1):
        c = P(x, z); a.plot([c[0]-r*sc-2, c[0]+r*sc+2], [c[1]]*2, color=ACC, lw=.35, ls='-.'); a.plot([c[0]]*2, [c[1]-r*sc-2, c[1]+r*sc+2], color=ACC, lw=.35, ls='-.'); a.text(c[0]+r*sc*.75+1.2, c[1]+r*sc*.75+1.2, str(n), size=7.5, color=ACC, weight='bold'); rows.append([str(n), f'{x:.2f}', f'{z:.2f}', NOTE.get(r, f'dia {2*r:.2f}')])
    a.text(183, 193, 'Hole table, origin at the main axis', size=8.5, weight='bold', color=INK)
    for k, h in zip((183, 191, 206, 221), ('No.', 'X', 'Z', 'Machining')): a.text(k, 187, h, size=7, color=SOFT)
    for j, r in enumerate(rows):
        for k, v in zip((183, 191, 206, 221), r): a.text(k, 181.5-5.2*j, v, size=7.2, color=INK)
    L = P(0, 0); a.plot(*L, 'o', ms=3, color=ACC); e1, e2 = (T(1, 0), T(0, 1)); 
    for v, n in ((e1, '+X'), (e2, '+Z')): a.annotate('', (32+12*v[0], 45+12*v[1]), (32, 45), arrowprops=dict(arrowstyle='-|>', lw=.8, color=ACC)); a.text(32+15.5*v[0], 45+15.5*v[1], n, size=7, color=ACC, ha='center', va='center')
    dim(a, (q[:, 0].min(), q[:, 1].min()), (q[:, 0].max(), q[:, 1].min()), f'{hi[0]-lo[0]:.1f}', q[:, 1].min()-9); dim(a, (q[:, 0].min(), q[:, 1].min()), (q[:, 0].min(), q[:, 1].max()), f'{hi[1]-lo[1]:.1f}', q[:, 0].min()-9, True)
    extra = {'A12': 'Slots are cable and air openings, laser size is fine.', 'L03': 'Eyes must be parallel within 0.05 mm. Eye pitch 66.00 +/-0.05.', 'L04': 'Eyes must be parallel within 0.05 mm. Eye pitch 150.00 +/-0.05.', 'L05': 'Pin to axle distance 24.00 +/-0.05.', 'L01': 'Pin to centre distance 24.00 +/-0.05.', 'L02': 'Both pins 24.00 +/-0.05 from the bearing seat centre.'}[code]
    a.text(11, 29, 'Laser cut from '+f'CAD/dxf/{code}_5mm_6061.dxf, then finish the numbered holes. Laser the bearing seats 0.4 mm undersize and bore them. General tolerance +/-0.1. Deburr, break edges 0.3.\n'+extra, size=7.2, va='bottom', linespacing=1.45); pdf.savefig(f3); plt.close(f3)


def pinion(pdf):
    f, a = page(pdf, 'Rotor pinion', 'A02', scale='5:1, mm', mat='EN8 (080M40) steel', qty='6'); sc = 5.; s = cq.importers.importStep(str(CAD/'step/A02.step')); half = s.intersect(cq.Workplane('XY').box(60, 200, .02)); y0, y1 = s.val().BoundingBox().ymin, s.val().BoundingBox().ymax; o = np.array([50-y0*sc, 125])
    for fc in half.faces('>Z').vals():
        for w, c in [(fc.outerWire(), '#DCE0E3')]+[(w, 'white') for w in fc.innerWires()]: p = np.array([(v.y, v.x) for v in w.positions(np.linspace(0, 1, 500))])*sc+o; a.fill(*p.T, fc=c, ec=INK, lw=.9)
    a.plot([44, 60+(y1-y0)*sc], [125]*2, color=ACC, lw=.4, ls='-.'); r = 10*sc; dim(a, (o[0]+y0*sc, 125-r), (o[0]+y1*sc, 125-r), f'{y1-y0:.1f}', 62); dim(a, (o[0]+y0*sc, 125-r), (o[0]+y0*sc, 125+r), 'dia 20', 38, True)
    d = GB; m_ = d['module_mm']; z = d['sun']; a.text(170, 192, 'Gear data', size=9, weight='bold')
    rows = [('Teeth', str(z)), ('Module', f'{m_:g}'), ('Pressure angle', '20 deg'), ('Pitch diameter', f'{z*m_:.2f}'), ('Tip diameter', f'{(z+2)*m_:.2f} 0/-0.05'), ('Root diameter', f'{(z-2.5)*m_:.2f}'), ('Face width', f'{d["face_mm"]+.2:.1f}'), ('Tooth thickness reduction', f'{d["backlash_mm"]/2:.2f}'), ('Mates with', f'{d["planet"]} tooth planets, centre distance {CENTRE*1e3:.2f}')]
    for j, (k, v) in enumerate(rows): a.text(170, 184-6*j, k, size=7.6, color=SOFT); a.text(212, 184-6*j, v, size=7.6)
    b = MOT_HOLES(); a.text(170, 122, 'Machining notes', size=9, weight='bold'); a.text(170, 117, '1. Turn flange, pilot and gear blank in one clamping.\n2. Hob or shape the teeth. Runout of the pitch circle to\n    the pilot bore 0.03 max.\n3. Pilot bore dia 4 H7 on the 4 mm motor shaft stub.\n4. Four dia 3.4 holes on a 12 mm circle, 90 deg countersinks\n    from the gear side, match the vendor drawing.\n5. Magnet end stays free of burrs. Black oxide or light oil.\n6. Fallback: bought 12 tooth module 1 steel gear pressed and\n    pinned on a turned flange.', size=7.6, va='top', linespacing=1.55); pdf.savefig(f); plt.close(f)


def MOT_HOLES(): return cfg['motor']


def turned(pdf):
    f, a = page(pdf, 'Small turned parts', 'L07, L10, L12, S02, A06', scale='4:1 and 2:1, mm', mat='see drawing', qty='see drawing')
    items = [('L10  knee axle sleeve, 6061, 2 pcs', 'L10', 2.5, (62, 150), 'OD 8 h7 for the 608ZZ bores, bore 5.2, ends square 0.02'), ('L07  pin spacer, steel, 6 pcs', 'L07', 5, (40, 88), 'OD 7, bore 4.1, length 1.5 +/-0.05'), ('L12  pin spacer, steel, 2 pcs', 'L12', 5, (100, 88), 'OD 7, bore 4.1, length 2.8 +/-0.05'), ('S02  knee hub shim, steel, 2 pcs', 'S02', 4, (185, 88), 'OD 12.4, bore 8.1, thickness 0.7 +/-0.03, or a stack of shim washers'), ('A06  planet dowel, hardened steel, 18 pcs', 'A06', 4, (195, 150), 'DIN 6325 or ISO 8734, 3 m6 x 18, bought')]
    for t, c, sc, (x, y), n in items:
        b = cq.importers.importStep(str(CAD/f'step/{c}.step')).val().BoundingBox(); L, D_ = b.ylen, b.xlen; ri = {'L10': 2.6, 'L07': 2.05, 'L12': 2.05, 'S02': 4.05}.get(c, 0); x0 = x-L*sc/2
        a.add_patch(plt.Rectangle((x0, y-D_*sc/2), L*sc, D_*sc, fc='#DCE0E3', ec=INK, lw=.9)); 
        if ri: a.add_patch(plt.Rectangle((x0, y-ri*sc), L*sc, 2*ri*sc, fc='white', ec=INK, lw=.6))
        a.plot([x0-4, x0+L*sc+4], [y]*2, color=ACC, lw=.4, ls='-.'); dim(a, (x0, y-D_*sc/2), (x0+L*sc, y-D_*sc/2), f'{L:.1f}', y-D_*sc/2-6) if L*sc > 12 else a.text(x, y-D_*sc/2-6, f'{L:.1f} long', ha='center', size=8); a.text(x, y+D_*sc/2+11, t, ha='center', size=8.5, weight='bold'); a.text(x, y+D_*sc/2+5.5, n, ha='center', size=7.2, color=SOFT)
    pdf.savefig(f); plt.close(f)


def tables(pdf):
    f, a = page(pdf, 'Fits, bearings and printed interfaces', 'GA-02', mat='', qty='', scale='mm')
    head = ('Place', 'Bearing or part', 'Shaft side', 'Housing side as modelled', 'How to finish'); xs = (12, 47, 85, 130, 186)
    rows = [('Module output', '6806ZZ 30x42x7', 'A08 printed, dia 29.94', 'A10 printed, dia 42.04', 'Print a test ring first. Light press, bond if loose'), ('Planets', '2 x 623ZZ 3x10x4', 'A06 dowel 3 m6', 'A04 printed, dia 10', 'Press square with a vice and a flat pin'), ('Planet dowels', 'dowel 3 x 18', '', 'A07 and A08, dia 3.0', 'Ream 2.95 to 3.0, press into A08, slip in A07'),
            ('Bell crank on hip', '6805ZZ 25x37x7', 'T01 printed hub, dia 24.96', 'L02 aluminium, dia 37', 'Retaining compound on the outer ring'), ('Rod eyes', '624ZZ 4x13x5', 'M4 screw shank', 'L03, L04 aluminium, dia 13', 'Retaining compound on the outer ring'), ('Knee pivot', '2 x 608ZZ 8x22x7', 'L10 sleeve, dia 8 h7', 'T01, T02 printed, dia 22.06', 'The M5 bolt clamps the inner rings only'),
            ('Heat-set inserts', 'M3 x 5 x 4.5', '', 'printed hole dia 4.0', '230 C tip for ABS, push flush, let it cool under a flat plate'), ('M3 clearance', '', '', 'printed hole dia 3.3', 'Drill 3.2 to clean up'), ('ABS shrinkage', '', '', 'scale 1.006 in the slicer', 'Print CAD/stl/TEST_fit_coupon.stl first and correct the scale')]
    a.text(12, 196, 'Bearing seats and fits', size=10, weight='bold')
    for x, h in zip(xs, head): a.text(x, 189, h, size=7, color=SOFT)
    for j, r in enumerate(rows):
        y = 183-6.6*j; a.plot([11, W-11], [y-2.4]*2, color='#DADDE0', lw=.4)
        for x, v in zip(xs, r): a.text(x, y, v, size=7)
    P = {r['code']: r for r in csv.DictReader(open(CAD/'assembly/part_list.csv'))}; fs = [(c, P[c]['name'], P[c]['qty']) for c in P if c.startswith('H')]; a.text(12, 116, 'Fastener list', size=10, weight='bold'); n = int(np.ceil(len(fs)/3))
    for j, (c, nm, q) in enumerate(fs): x = 12+92*(j//n); y = 109-6*(j % n); a.text(x, y, c, size=7.4, color=SOFT); a.text(x+11, y, nm, size=7.4); a.text(x+76, y, 'x '+q, size=7.4, ha='right')
    a.text(12, 62, 'Knee spring L11, 2 pcs', size=10, weight='bold'); k = cfg['knee_spring']; a.text(12, 57, f"Extension spring, music wire dia 1.2, outside dia 9.2, about 40 active coils.\nFree length inside hooks about 69, longest working length about 110. Preload {k['preload_N']:g} N, rate {k['rate_N_m']/1e3:g} N/mm.\nFull loop hooks for M4 screws.", size=7.4, va='top', linespacing=1.5)
    a.text(150, 62, 'Tread W02, 2 pcs', size=10, weight='bold'); a.text(150, 57, f"Rubber strip 6 thick, 22.8 wide, Shore 55 to 65 A, bonded length {2*np.pi*(G['wheel_radius']*1e3-3):.0f} at the strip centre line.\nCut the ends at 45 deg, bond with contact cement, turn or sand the crown after curing.", size=7.4, va='top', linespacing=1.5); pdf.savefig(f); plt.close(f)


def assembly(pdf):
    f, a = page(pdf, 'General arrangement', 'GA-01', mat='assembly', qty='1', scale='not to scale, mm'); im = imread(ROOT/'renders/25_dimensioned.png')[170:1500]; ax = f.add_axes([.03, .13, .66, .82]); ax.imshow(im, interpolation='lanczos'); ax.axis('off'); M, c = whole(fk('stand', True))
    rows = [('Overall, standing', '206 x 208 x 453'), ('Height range', '350 to 495'), ('Mass, calculated', f'{M:.2f} kg'), ('Link lengths', '150 + 150'), ('Wheel diameter, track', '127, 176'), ('Hip limits', '-11 to 70 deg'), ('Knee limits', '-126 to -13 deg'), ('Module ratio', f'{RATIO:g}:1 planetary'), ('Printed ABS', f"{sum(float(r['mass_each_g'])*int(r['qty']) for r in csv.DictReader(open(CAD/'assembly/part_list.csv')) if r['make_or_buy'] == 'print')/1e3:.2f} kg"), ('Print bed needed', '220 x 220 x 250')]
    for j, (k, v) in enumerate(rows): a.text(208, 180-9*j, k, size=8, color=SOFT); a.text(247, 180-9*j, v, size=8)
    a.text(208, 80, 'Files', size=9, weight='bold'); a.text(208, 75, 'CAD/assembly/MiniTRON6.step\nCAD/assembly/MiniTRON6_exploded.step\nCAD/stl and CAD/3mf, print orientation\nCAD/dxf, laser cutting', size=7.6, va='top', linespacing=1.6); pdf.savefig(f, dpi=220); plt.close(f)


def main():
    OUTD.mkdir(exist_ok=True)
    with PdfPages(OUTD/'MiniTRON6_drawings.pdf') as pdf:
        assembly(pdf); tables(pdf); [flat(pdf, c) for c in FLAT]; pinion(pdf); turned(pdf); pdf.infodict()['Title'] = 'MiniTRON-6 workshop drawings'
    print('wrote', OUTD/'MiniTRON6_drawings.pdf')


if __name__ == '__main__': main()
