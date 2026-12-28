"""MiniTRON-6 revision B: body-mounted planetary actuators, double-parallelogram knee, geared hub wheels.

Every solid is modelled for the LEFT side in absolute transverse stations y (mm); x and z are
relative to the frame named in use(). Right-side instances are reflections across y = 0.
Parts marked handed get their own mirrored export; all others are symmetric about their mid
plane, so the reflected instance is the same physical part turned over.
"""
import sys
from pathlib import Path
sys.path[:0] = [str(Path(__file__).resolve().parents[2]/'scripts'), str(Path(__file__).resolve().parent)]
from common import cfg, G, GB, RATIO, CENTRE, pins, Ry
from shapes import *
from shapely import affinity

A, B = G['thigh']*1e3, G['shank']*1e3
RW, WW = G['wheel_radius']*1e3, G['wheel_width']*1e3
XK, RC = G['knee_motor_x']*1e3, G['crank_radius']*1e3
S, P, R, MOD, FACE = (GB[k] for k in ('sun', 'planet', 'ring', 'module_mm', 'face_mm'))
CD = CENTRE*1e3
(LX, _, LZ), (DX, _, DZ) = (p*1e3 for p in pins())           # lever and drive pin, shin-parallel frame
AX, AZ = 1e3*cfg['knee_spring']['anchor_x'], -1e3*cfg['knee_spring']['anchor_z']      # spring anchor in the thigh frame
HIP_Y, KNEE_Y, WHEEL_Y = (G[a+'_y']*1e3 for a in ('hip', 'knee', 'wheel'))
RHO = {'abs': 1.04, 'steel': 7.85, 'alloy': 2.70, 'rubber': 1.15, 'pcb': 1.9, 'brass': 8.5, 'other': 1.0}   # g/cm3

# ---- axial stations of one actuator module, u = 0 at the encoder cap -------------------
U = dict(plate=6.0, motor=11.0, bell0=18.4, bell1=28.3, front=32.3, rear_c=33.2, can=35.0, g0=37.0,
         flange=48.4, seat=51.9, lip=58.9, end=59.9, out=60.3)
R_CAN, R_CANI, R_LUG, R_RING = 29.2, 26.6, 32.0, 32.0
FOOT_U, FOOT_X = 27.7, (-5, 5)                                # deck foot of the hip and knee motor cans
LUGS = ring_pts(R_LUG, 4, pi/4)
BOLT = [(8.7*cos(radians(a)), 8.7*sin(radians(a))) for a in (30, 90, 135, 225, 270, 330)]
MOTOR_HOLES = [(8, 0), (-8, 0), (0, 9.5), (0, -9.5)]          # vendor drawing: M3 on 16 and 19 mm
Y0 = {'hip': HIP_Y-U['out'], 'knee': HIP_Y-U['out'], 'wheel': 39.0}
AT = {'hip': ('base_link', 0., 0.), 'knee': ('base_link', XK, 0.), 'wheel': ('shank', 0., -B)}

PARTS, INST = {}, []
OFF = {'thigh': HIP_Y, 'shank': KNEE_Y, 'wheel': WHEEL_Y}


def part(code, name, solid, color, mat='abs', g=None, printed=None, group='structure', handed=False, buy=None, infill=None):
    s = solid.val() if hasattr(solid, 'val') else solid
    s = s.clean()
    if len(s.Solids()) != 1:
        ss = sorted(s.Solids(), key=lambda a: -a.Volume())
        assert sum(a.Volume() for a in ss[1:]) < 2., (code, name, [(round(a.Volume(), 1), [round(v, 1) for v in a.Center().toTuple()], [round(getattr(a.BoundingBox(), k), 1) for k in ('xlen', 'ylen', 'zlen')]) for a in ss])
        s = ss[0]
    else: s = s.Solids()[0]
    assert code not in PARTS, code
    PARTS[code] = dict(name=name, solid=s, color=color, material=mat, mass_g=g, group=group, handed=handed,
                       printed=(mat == 'abs') if printed is None else printed, buy=buy, infill=infill)
    return s


def use(code, frame, at=(0, 0, 0), rot=0., both=True, side=1, group=None):
    """Instance on the left (and reflected right). rot turns the local solid about +Y, degrees, before at."""
    link = frame if frame == 'base_link' else 'left_'+frame
    oy = OFF.get(frame, 0.)
    M = np.eye(4); M[:3, :3] = Ry(radians(rot)); M[:3, 3] = [at[0], at[1]-oy, at[2]]
    for s in ((1, -1) if both else (side,)):
        F = np.diag([1., s, 1., 1.])
        INST.append(dict(part=code, frame=link if s == 1 or link == 'base_link' else link.replace('left', 'right'),
                         matrix=F@M, flip=s, group=group or PARTS[code]['group']))


def screws(code, d, l, head, pts, frame, y, face, z0=0., x0=0., group='fastener', both=True, y0=0.):
    if code not in PARTS:
        nm = {'socket': 'socket head', 'csk': 'countersunk', 'button': 'button head', 'hex': 'hex head'}[head]
        part(code, f'M{d:g} x {l:g} {nm} screw', screw(0, 0, 0, d, l, 1, head), 'steel', 'steel', group='fastener')
    for x, z in pts: use(code, frame, (x0+x, y+y0, z0+z), 0 if face == 1 else 180, both, group=group) if face == 1 else useflip(code, frame, (x0+x, y+y0, z0+z), both, group)


def useflip(code, frame, at, both=True, group=None):
    """Instance turned over so its +Y shank runs along -Y."""
    link = frame if frame == 'base_link' else 'left_'+frame; oy = OFF.get(frame, 0.)
    M = np.diag([-1., -1., 1., 1.]); M[:3, 3] = [at[0], at[1]-oy, at[2]]
    for s in ((1, -1) if both else (1,)):
        INST.append(dict(part=code, frame=link if s == 1 or link == 'base_link' else link.replace('left', 'right'),
                         matrix=np.diag([1., s, 1., 1.])@M, flip=s, group=group or PARTS[code]['group']))


def insert(pts, frame, y, face, y0=0., x0=0., z0=0., both=True, group='fastener'):
    if 'H10' not in PARTS:
        part('H10', 'M3 x 5 heat-set insert', tube(0, 0, 0, 2.25, 1.45, 5.0), 'brass', 'brass', group='fastener')
    for x, z in pts: use('H10', frame, (x0+x, y+y0 if face == 1 else y+y0-5, z0+z), 0, both, group=group)


# =========================================================================================
def actuator_parts():
    u = U
    # 5010 motor, dimensions from the vendor drawing
    m = cyl(0, u['motor'], 0, 12.5, 2.7).fuse(cyl(0, u['motor'], 0, 8.6, 8), cyl(0, u['motor']-1.7, 0, 2.6, 2))
    bell = cyl(0, u['bell0'], 0, 25, u['bell1']-u['bell0']).fuse(cone(0, u['bell1'], 0, 25, 12, u['front']-u['bell1']))
    bell = bell.cut(cyl(0, u['bell0']-1, 0, 23.3, 9.6)).fuse(cyl(0, u['bell0']+.4, 0, 21.6, 9), cyl(0, u['bell0']-2, 0, 9, 4))
    for x, z in ring_pts(17.5, 5, pi/2): bell = slotted(bell, x, z, 7.5, 10, u['bell1']-.6, 6, 90-np.degrees(atan2(z, x)))
    m = m.fuse(bell, cyl(0, u['front']-1, 0, 2, 5.7), cyl(0, u['bell1']-1, 0, 11, 3))
    m = drill(m, MOTOR_HOLES, 1.25, u['motor']-1, 4); m = drill(m, ring_pts(6, 4), 1.25, u['front']-5.5, 9)
    part('A01', '5010 360KV brushless motor', m, 'graphite', 'other', cfg['motor']['mass']*1e3, False, 'motor', buy='motor')
    # one-piece rotor pinion: turned flange, then hobbed or wire-cut teeth
    a = cyl(0, u['front'], 0, 10, 3.2).fuse(cyl(0, u['front'], 0, 4.6, 5.2))
    a = a.fuse(plate(gear_profile(S, MOD, backlash=GB['backlash_mm']/2), u['g0'], FACE+.2), cyl(0, u['front']+5, 0, 4.4, u['g0']-u['front']-4.9))
    a = a.cut(cyl(0, u['front']-1, 0, 2.02, 6.0), cyl(0, u['front']+9, 0, 1.6, 20))
    for x, z in ring_pts(6, 4): a = csk(a, [(x, z)], u['front']+3.2, -1, 3, 5)
    a = a.cut(*(cyl(x, u['front']+3.2, z, 2.95, 6) for x, z in ring_pts(6, 4))).fuse(cyl(0, u['front']+3, 0, 3.0, 4)).cut(cyl(0, u['front']-1, 0, 2.02, 6.0))
    part('A02', f'Rotor pinion {S}T module {MOD:g}, EN8 steel', a, 'steel', 'steel', group='gear')
    pl = plate(gear_profile(P, MOD, backlash=GB['backlash_mm']/2, addendum=GB['planet_addendum']), u['g0']+.1, FACE)
    pl = pl.cut(cyl(0, u['g0'], 0, 3.6, 20), cyl(0, u['g0'], 0, 5.03, 4.1), cyl(0, u['g0']+FACE-3.9, 0, 5.03, 5))
    part('A04', f'Planet gear {P}T module {MOD:g}', pl, 'ice', 'abs', group='gear', infill=1.)
    part('A05', '623ZZ bearing 3x10x4', tube(0, 0, 0, 5, 1.5, 4).cut(tube(0, -.2, 0, 4.2, 2.6, .5), tube(0, 3.7, 0, 4.2, 2.6, .5)), 'steel', 'steel', 1.6, group='gear', buy='623zz')
    part('A06', 'Planet dowel 3 x 18', cyl(0, 0, 0, 1.5, 18), 'steel', 'steel', group='gear', buy='dowel')
    pc = ring_pts(CD, 3); cc = ring_pts(21.2, 3, pi/3)
    c = tube(0, u['rear_c'], 0, 25.5, 11.2, 3)
    for x, z in pc: c = c.fuse(cyl(x, u['rear_c'], z, 2.6, 3.4))
    c = drill(c, pc, 1.5, u['rear_c']-1, 6); c = csk(c, cc, u['rear_c'], 1)
    part('A07', 'Rear planet carrier', c, 'slate', 'abs', group='gear', infill=1.)
    f = cyl(0, u['flange'], 0, 25.5, 3.2).fuse(cyl(0, u['flange']+3, 0, 17.2, .5), cyl(0, u['flange']+3, 0, 14.97, u['out']-u['flange']-3))
    for x, z in pc: f = f.fuse(cyl(x, u['flange']-.35, z, 2.6, 1))
    for x, z in cc: f = f.fuse(cyl(x, u['rear_c']+3.05, z, 4.1, u['flange']-u['rear_c']-3))
    f = f.cut(cyl(0, u['flange']-1, 0, 6, 8.5)); f = drill(f, pc, 1.5, u['flange']-1, 3.85); f = drill(f, cc, 2.0, u['rear_c']+3, 6)
    f = drill(f, BOLT, 2.0, u['out']-5.6, 7); f = drill(f, BOLT, 1.65, u['out']-8.6, 7)
    part('A08', 'Output carrier', f, 'slate', 'abs', group='gear', infill=1.)
    b = tube(0, u['seat'], 0, 21, 15, 7).cut(tube(0, u['seat']-.2, 0, 19.4, 16.8, .7), tube(0, u['seat']+6.5, 0, 19.4, 16.8, .7))
    part('A09', '6806ZZ bearing 30x42x7', b, 'steel', 'steel', 26, group='gear', buy='6806zz')
    # gear housing: ring gear, bearing seat, four lugs in line with the tie screws
    h = cyl(0, u['can'], 0, R_RING, 19.9).fuse(cyl(0, 54.8, 0, 24, u['end']-54.8))
    for x, z in LUGS: h = h.fuse(cyl(x, u['can'], z, 3.9, 19.9))
    h = h.cut(cyl(0, u['can']-1, 0, 27.1, u['g0']-u['can']+.6), cyl(0, u['g0']+FACE+.3, 0, 27.1, u['seat']-.1-u['g0']-FACE-.3))
    ringcut = gear_profile(R, MOD, backlash=-GB['backlash_mm']/2, addendum=1.25, dedendum=1., phase=mesh_phase(S, P, R, 0.)[1])
    h = h.cut(plate(ringcut, u['can']-1, u['g0']+FACE+.4-u['can']+1), cyl(0, u['seat']-1, 0, 21.02, 8), cyl(0, 40, 0, 19, 30))
    h = drill(h, LUGS, 2.0, u['can']-.1, 5.8); h = drill(h, LUGS, 2.0, 49.2, 6); h = drill(h, LUGS, 1.65, u['can']-.1, 7.6); h = drill(h, LUGS, 1.65, 47.6, 6)
    part('A10', f'Gear housing with {R}T ring', h, 'slate', 'abs', group='gear', infill=.6)
    can = cyl(0, u['motor'], 0, R_CAN, u['can']-u['motor'])
    for x, z in LUGS: can = can.fuse(cyl(x, u['motor'], z, 3.9, u['can']-u['motor']))
    can = can.cut(cyl(0, 0, 0, R_CANI, 60)); can = drill(can, LUGS, 1.65, 0, 60)
    for a in range(0, 360, 15):
        if min(abs((a-l+180) % 360-180) for l in (45, 135, 225, 315)) > 14:
            can = can.cut(box(0, 25.5, 29, 3.2, 13, 12, 1.4, '|Z').rotate(V(0, 0, 0), V(0, 1, 0), a))
    can = can.cut(box(0, 15.2, 28, 15, 8.4, 12))
    # foot bolted up into the lower deck: ties the inboard end of the module, stops sideways rocking of the side plate
    foot = box(0, FOOT_U, 30.4, 20, 14.6, 12, 1.5, '|Y').cut(cyl(0, 0, 0, R_CANI+.6, 60))
    for x in FOOT_X: foot = foot.cut(cyl(x, FOOT_U, 31.2, 2., 7, (0, 0, 1)), cyl(x, FOOT_U, 29.4, 1.65, 3, (0, 0, 1)))
    can = can.fuse(foot)
    part('A11', 'Motor can', can, 'graphite', 'abs', group='actuator', infill=1.)
    pd = unary_union([disc(0, 0, R_CAN)]+[hull(disc(x, z, 3.9), disc(x*.6, z*.6, 6)) for x, z in LUGS])
    mp = solid(smooth(pd, 2), u['plate'], 5); mp = mp.cut(cyl(0, 0, 0, 5.4, 20)); mp = csk(mp, MOTOR_HOLES, u['plate'], 1); mp = drill(mp, [(-24.6, 0), (24.6, 0)], 1.27, 0, 20); mp = drill(mp, LUGS, 1.65, 0, 20)
    for a in (45, 135, 225, 315): mp = slotted(mp, 19.5*cos(radians(a)), 19.5*sin(radians(a)), 7, 11, 0, 20, 45 if a in (45, 225) else -45)
    mp = mp.cut(*(tube(0, 0, 0, 27, 21.5, 30).intersect(box(0, 10, 0, 80, 30, 80).cut(*(box(0, 10, 0, 90, 32, 21).rotate(V(0, 0, 0), V(0, 1, 0), b) for b in (0, 45, -45)))).Solids()))
    part('A12', 'Motor plate, 5 mm 6061', mp, 'alloy', 'alloy', group='actuator')
    part('A13', 'Diametric magnet 6 x 2.5', cyl(0, u['motor']-1.7-2.5, 0, 3, 2.5), 'brass', 'steel', .55, group='sensor', buy='magnet')
    pcb = box(0, 3.3, 0, 22, 1.6, 22, 1).fuse(box(0, 4.8, 0, 5, 1.6, 4), box(0, 1.9, -8.6, 15, 1.6, 2.5))
    pcb = drill(pcb, [(-8.5, 8.5), (8.5, 8.5), (-8.5, -5), (8.5, -5)], 1.1, 0, 8)
    part('A14', 'MT6816 encoder module', pcb, 'pcb', 'pcb', 2.0, False, 'sensor', buy='encoder')
    cap = solid(smooth(unary_union([disc(0, 0, 22), hull(disc(-24.6, 0, 3.6), disc(24.6, 0, 3.6))]), 2), .3, u['plate']-.3)
    cap = cap.cut(box(0, 4.2, 0, 27, 4.8, 28, 2), box(0, 2.2, -8.6, 17, 2.4, 4)).cut(box(0, 4.6, 20, 12, 2.9, 14))
    for x, z in [(-8.5, 8.5), (8.5, 8.5), (-8.5, -5), (8.5, -5)]: cap = cap.fuse(cyl(x, 1.5, z, 2.0, 1.0))
    cap = drill(cap, [(-24.6, 0), (24.6, 0)], 1.65, 0, 10); cap = cap.cut(*(cyl(x, 0, 0, 3.1, 3.2) for x in (-24.6, 24.6)))
    part('A15', 'Encoder cap', cap, 'graphite', 'abs', group='sensor', infill=1.)


def actuator(axis, both=True):
    fr, x0, z0 = AT[axis]; y0 = Y0[axis]
    car = {'hip': 'thigh', 'knee': 'crank', 'wheel': 'wheel'}[axis]; sun = axis+'_sun'
    o = (x0, y0, z0)
    zero = (0, y0, 0)
    for c in ('A01', 'A09', 'A10', 'A12', 'A14', 'A15'): use(c, fr, o, both=both)
    if axis != 'wheel': use('A11', fr, o)
    for c in ('A02', 'A13'): use(c, sun, zero)
    for c in ('A07', 'A08'): use(c, car, zero)
    for n in range(3):
        a = 2*pi*n/3; psi = mesh_phase(S, P, R, a)[0]
        use('A04', f'{axis}_planet{n}', zero, -np.degrees(psi))
        for y in (U['g0']+.05, U['g0']+FACE-3.85): use('A05', f'{axis}_planet{n}', (0, y0+y, 0))
        use('A06', f'{axis}_planet{n}', (0, y0+U['rear_c'], 0))
    cc = ring_pts(21.2, 3, pi/3)
    screws('H03', 3, 8, 'csk', MOTOR_HOLES, fr, U['plate'], 1, z0, x0, y0=y0)
    screws('H02', 3, 35, 'socket', LUGS, fr, U['plate'], 1, z0, x0, y0=y0)
    screws('H03', 3, 8, 'csk', ring_pts(6, 4), sun, U['front']+3.2, -1, y0=y0)
    screws('H03', 3, 8, 'csk', cc, car, U['rear_c'], 1, y0=y0)
    screws('H04', 3, 10, 'socket', [(-24.6, 0), (24.6, 0)], fr, 3.2, 1, z0, x0, y0=y0)
    insert(LUGS, fr, U['can'], 1, y0, x0, z0); insert(cc, car, U['rear_c']+3.05, 1, y0); insert(BOLT, car, U['out'], -1, y0)
    if axis != 'wheel': insert(LUGS, fr, 54.9, -1, y0, x0, z0)


# ================================ leg =====================================================
YP, YR = 62.3, 68.8            # inboard faces of the 5 mm crank plane and rod plane
YT, YTO = 76.8, 89.0           # thigh beam faces


def eye_rod(L, w=9., n=0):
    g = unary_union([disc(0, 0, 9), disc(0, -L, 9), hull(disc(0, -4, w/2), disc(0, -L+4, w/2))])
    s = solid(smooth(g, 5), YR, 5)
    s = drill(s, [(0, 0), (0, -L)], 6.52, YR-1, 7)
    k = max(1, int((L-44)//22))
    if L > 100: s = s.cut(*(solid(hull(disc(0, -L/2+(i-(k-1)/2)*22-6, 1.9), disc(0, -L/2+(i-(k-1)/2)*22+6, 1.9)), YR-1, 7) for i in range(k)))
    return s


def leg():
    pinpts = [(LX, LZ), (DX, DZ)]
    # knee-motor crank and the hip-coaxial bell crank are parallel at all times
    g = smooth(unary_union([disc(0, 0, 13.5), hull(disc(0, 0, 9), disc(DX, DZ, 6.5))]), 6)
    c = solid(g, HIP_Y, 5); c = drill(c, BOLT, 1.65, 0, 90); c = c.cut(cyl(0, 0, 0, 5, 90), cyl(DX, 0, DZ, 1.68, 90))
    part('L01', 'Knee motor crank, 5 mm 6061', c, 'orange', 'alloy', group='linkage'); use('L01', 'crank')
    g = smooth(unary_union([disc(0, 0, 23)]+[hull(disc(0, 0, 13), disc(x, z, 6.5)) for x, z in pinpts]), 6)
    c = solid(g, YP, 5); c = c.cut(cyl(0, 0, 0, 18.52, 90)); c = drill(c, pinpts, 1.68, 0, 90)
    part('L02', 'Hip bell crank, 5 mm 6061', c, 'orange', 'alloy', group='linkage'); use('L02', 'bell')
    b = tube(0, HIP_Y+.3, 0, 18.5, 12.5, 7).cut(tube(0, HIP_Y+.1, 0, 16.9, 14.3, .7), tube(0, HIP_Y+6.8, 0, 16.9, 14.3, .7))
    part('L08', '6805ZZ bearing 25x37x7', b, 'steel', 'steel', 21, group='linkage', buy='6805zz'); use('L08', 'bell')
    part('L03', 'Drive rod, 5 mm 6061', eye_rod(XK), 'alloy', 'alloy', group='linkage'); use('L03', 'rod1', rot=-90)
    part('L04', 'Thigh rod, 5 mm 6061', eye_rod(A, 9.), 'alloy', 'alloy', group='linkage'); use('L04', 'rod2')
    part('L06', '624ZZ bearing 4x13x5', tube(0, 0, 0, 6.5, 2, 5).cut(tube(0, -.2, 0, 5.4, 3.3, .5), tube(0, 4.7, 0, 5.4, 3.3, .5)), 'steel', 'steel', 3.0, group='linkage', buy='624zz')
    for f, z, x in (('rod1', 0, 0), ('rod1', 0, XK), ('rod2', 0, 0), ('rod2', -A, 0)): use('L06', f, (x, YR, z))
    part('L07', 'Pin spacer 4 x 7 x 1.5', tube(0, 0, 0, 3.5, 2.05, YR-YP-5), 'steel', 'steel', group='linkage')
    part('L12', 'Pin spacer 4 x 7 x 2.8', tube(0, 0, 0, 3.5, 2.05, YR-HIP_Y-5), 'steel', 'steel', group='linkage')
    use('L12', 'crank', (DX, HIP_Y+5, DZ))
    for f, x, z in (('bell', DX, DZ), ('bell', LX, LZ), ('shank', LX, LZ)): use('L07', f, (x, YP+5, z))
    yh = YR+5
    screws('H20', 4, 12, 'button', [(DX, DZ)], 'crank', yh, -1, group='linkage')
    screws('H20', 4, 12, 'button', pinpts, 'bell', yh, -1, group='linkage')
    screws('H21', 4, 22, 'button', [(LX, LZ)], 'shank', yh, -1, group='linkage')
    # lever plate, thread M4 at the lever pin
    g = smooth(unary_union([disc(0, 0, 12.5), hull(disc(0, 0, 9), disc(LX, LZ, 6.5)), hull(disc(0, 0, 9.5), disc(0, -60, 8.5))]), 5)
    c = solid(g, YP, 5); c = csk(c, [(0, -24), (0, -41), (0, -58)], YP, 1); c = c.cut(cyl(0, 0, 0, 4.02, 90), cyl(LX, 0, LZ, 1.68, 90))
    part('L05', 'Shin lever, 5 mm 6061', c, 'orange', 'alloy', group='linkage'); use('L05', 'shank')
    thigh(); shin(); wheel()
    screws('H22', 3, 12, 'socket', BOLT, 'crank', HIP_Y+5, -1)


def thigh():
    y0, t = YT, YTO-YT
    # tapered beam, trailing edge fuller near the hip
    beam = unary_union([hull(disc(0, 0, 29), disc(1.5, -62, 17.5)), hull(disc(1.5, -62, 17.5), disc(0, -A, 15))])
    s = solid(smooth(beam, 30), y0, t)
    try: s = cq.Workplane(obj=s).faces('>Y').edges().chamfer(2.2).val()
    except Exception: pass
    hub = cyl(0, HIP_Y+.2, 0, 12.48, 8).fuse(cyl(0, HIP_Y+7.3, 0, 13.6, y0-HIP_Y-6.3))
    hub = hub.cut(box(-20, 73.6, 0, 27, 10.4, 40))                         # rod plane is open on the trailing side
    web = solid(smooth(Polygon([(8.5, -45), (15.5, -45), (14.5, -108), (8.5, -108)]), 0), 61.5, y0-61+1)
    s = s.fuse(hub, web)
    fr, bk = [BOLT[i] for i in (0, 1, 4, 5)], [BOLT[i] for i in (2, 3)]
    s = drill(s, fr, 1.65, 50, 60); s = s.cut(*(cyl(x, YT+.2, z, 3.15, 30) for x, z in fr))
    s = csk(s, bk, HIP_Y+7.4, -1, 3, 12); s = s.cut(*(cyl(x, HIP_Y+7.4, z, 3.1, 40) for x, z in bk))
    s = s.cut(cyl(0, 40, 0, 3, 60))
    s = s.cut(cyl(0, y0-.1, -A, 11.03, 7.1), cyl(0, y0, -A, 7.5, 30))       # outer 608 seat, screw recess
    s = drill(s, [(11.8, -52), (11.8, -76), (11.8, -100)], 2.0, 61.4, 6)
    cap3 = ring_pts(22, 3, pi/2); s = drill(s, cap3, 2.0, YTO-5.8, 7)
    s = s.cut(solid(hull(disc(-3, -44, 4), disc(0, -112, 3.2)), y0-1, 4.2))  # harness channel on the hidden face
    part('T01', 'Thigh beam', s, 'graphite', handed=True, group='thigh', infill=.55); use('T01', 'thigh')
    screws('H23', 3, 20, 'socket', fr, 'thigh', YT+.2, -1); screws('H24', 3, 12, 'csk', bk, 'thigh', HIP_Y+7.4, -1)
    insert(cap3, 'thigh', YTO, -1); insert([(11.8, -52), (11.8, -76), (11.8, -100)], 'thigh', 61.5, 1)
    c = Polygon([(-26, -40.5), (15.5, -40.5), (15.5, -106), (9, -118), (6, -134), (-3, -134), (-1, -118), (4.5, -104), (4.5, -52), (-26, -50.5)])
    g = smooth(unary_union([c, disc(0, -A, 14.3)]), 3, 1.)
    k = solid(g, 54, 7.5)
    k = k.cut(box(-20, 54, -45.5, 40, 6.6, 16))                             # room for the spring hook
    k = k.cut(cyl(0, 53.9, -A, 11.03, 7.1), cyl(0, 50, -A, 7.5, 20))
    k = csk(k, [(11.8, -52), (11.8, -76), (11.8, -100)], 54, 1); k = drill(k, [(AX, AZ)], 1.68, 40, 40)
    part('T02', 'Inner knee cheek', k, 'graphite', handed=True, group='thigh', infill=1.); use('T02', 'thigh')
    screws('H25', 3, 12, 'csk', [(11.8, -52), (11.8, -76), (11.8, -100)], 'thigh', 54, 1)
    part('L09', '608ZZ bearing 8x22x7', tube(0, 0, 0, 11, 4, 7).cut(tube(0, -.2, 0, 9.4, 6, .6), tube(0, 6.6, 0, 9.4, 6, .6)), 'steel', 'steel', 12, group='linkage', buy='608zz')
    use('L09', 'thigh', (0, 54, -A)); use('L09', 'thigh', (0, YT, -A))
    part('L10', 'Knee axle sleeve 8 x 5.2 x 29.6', tube(0, 54.1, 0, 3.99, 2.6, 29.6), 'alloy', 'alloy', group='linkage'); use('L10', 'shank')
    screws('H26', 5, 40, 'button', [(0, 0)], 'shank', 84.8, -1, group='linkage')
    part('H27', 'M5 nyloc nut', plate(ring_pts(4.4, 6), 47.97, 5).cut(cyl(0, 40, 0, 2.5, 20)), 'steel', 'steel', group='fastener'); use('H27', 'shank')
    part('H28', 'M5 washer 10 x 1', tube(0, 0, 0, 5, 2.6, 1), 'steel', 'steel', group='fastener'); use('H28', 'shank', (0, 52.98, 0)); use('H28', 'shank', (0, 83.8, 0))
    # drum cap echoes the reference robot's outboard hip actuator
    d = cyl(0, YTO, 0, 27, 9.2); d = cq.Workplane(obj=d).faces('>Y').edges().chamfer(1.8).val()
    d = d.cut(cyl(0, YTO-.1, 0, 20, 6)).fuse(*(cyl(x, YTO, z, 4.2, 7) for x, z in cap3)).intersect(cyl(0, YTO, 0, 27, 9.2))
    for i in range(-5, 6):
        if abs(i) > 0: d = d.cut(box(i*4, YTO+9.4, 0, 1.6, 2.4, 2*sqrt(max(1, 23**2-(i*4)**2)), .7))
    d = d.cut(*(cyl(x, YTO-1, z, 1.65, 20) for x, z in cap3), *(cyl(x, YTO+4.4, z, 3.1, 20) for x, z in cap3))
    part('T03', 'Hip drum cap', d, 'graphite', group='thigh', infill=1.); use('T03', 'thigh')
    screws('H04', 3, 10, 'socket', cap3, 'thigh', YTO+4.4, -1)
    # knee spring: anchor screw and coil
    screws('H29', 4, 16, 'button', [(AX, AZ)], 'thigh', 51.6, 1, group='linkage')


def spring_solid(q):
    """Coil drawn at one pose; it stretches with the knee, so scripts rebuild it per pose."""
    e = Ry(q)@np.array([LX, 0, LZ])+[0, 0, -A]
    return coil((AX, 55.3, AZ), (e[0], 55.3, e[2]), 8., 1.2)


def rod_in_shin(k):
    """Outline of the thigh rod seen from the shin frame at knee angle k (it is parallel to the thigh)."""
    R_ = Ry(-k); up = R_@np.array([0, 0, 1.])
    a = (LX, LZ); b = (LX+up[0]*60, LZ+up[2]*60)
    return unary_union([disc(*a, 9), hull(disc(*a, 4.5), disc(*b, 4.5))])


def shin():
    y1, y2 = 56., 74.
    m0 = Y0['wheel']
    hub = solid(smooth(unary_union([disc(0, 0, 13), hull(disc(0, 0, 11.5), disc(0, -40, 13.2))]), 4), 61.8, 14.6)
    beam = solid(hull(disc(0, -46, 12.2), disc(0, -112, 10.2)), y1, y2-y1)
    s = hub.fuse(beam, solid(hull(disc(0, -40, 13.2), disc(0, -56, 12)), 61.8, y2-61.8))
    can = cyl(0, m0+U['motor'], -B, R_CAN+1.6, y2-m0-U['motor'])
    for x, z in LUGS: can = can.fuse(cyl(x, m0+U['motor'], z-B, 4.3, y2-m0-U['motor']))
    flare = unary_union([hull(disc(0, -96, 10.6), disc(x*.93, z-B, 4.3)) for x, z in LUGS if z > 0]+[hull(disc(0, -112, 10.2), disc(0, -B, 16))])
    s = s.fuse(can, solid(smooth(flare, 9), 53., y2-53.))
    s = s.cut(cyl(0, 30, -B, R_CANI, 60)); s = drill(s, [(x, z-B) for x, z in LUGS], 1.65, 30, 60)
    # slot for the metal lever, axle bore, fork clearance for the thigh rod
    g = unary_union([disc(0, 0, 12.8), hull(disc(0, 0, 9.8), disc(0, -60, 8.8)), hull(disc(0, 0, 9.4), disc(LX, LZ, 7))])
    s = s.cut(solid(g, y1-1, YP+5.05-y1+1)); s = s.cut(cyl(0, 40, 0, 4.03, 60))
    s = s.cut(solid(unary_union([rod_in_shin(K) for K in np.linspace(cfg['limits']['knee'][0]-.03, cfg['limits']['knee'][1]+.05, 60)]).buffer(.55).simplify(.05), YR-.35, 5.7))
    s = drill(s, [(0, -24), (0, -41), (0, -58)], 2.0, YP+4.9, 5.8)
    for a in range(0, 360, 20):
        if min(abs((a-l+180) % 360-180) for l in (45, 135, 225, 315)) > 13 and 26 < a < 334:
            s = s.cut(box(0, m0+25, 29.6, 3.4, 12, 9, 1.5, '|Z').rotate(V(0, 0, 0), V(0, 1, 0), a).translate(V(0, 0, -B)))
    s = s.cut(solid(hull(disc(0, -70, 3), disc(0, -124, 3)), y1-1, 6))     # harness channel
    for z in (-82, -104): s = s.fuse(box(0, y1+.8, z, 7, 1.6, 4))
    part('S01', 'Shin with wheel motor can', s, 'orange', handed=True, group='shin', infill=.4); use('S01', 'shank')
    sp = tube(0, 61.55, 0, 6.2, 4.05, YP-61.55-.02)
    part('S02', 'Knee hub shim', sp, 'steel', 'steel', group='linkage'); use('S02', 'shank')
    screws('H30', 3, 10, 'csk', [(0, -24), (0, -41), (0, -58)], 'shank', YP, 1)
    insert([(0, -24), (0, -41), (0, -58)], 'shank', YP+5, 1)


def wheel():
    y0 = Y0['wheel']+U['out']; ro = RW-6.0
    y1, y2, yo = WHEEL_Y-WW/2, WHEEL_Y+WW/2, y0+4.6
    sec = cq.Workplane('XY').moveTo(ro, y1+.6).lineTo(ro-3.2, y1-.6).threePointArc((ro-7.5, y1+1.2), (ro-10.2, y1+5.5)).lineTo(ro-10.2, y2-6)
    sec = sec.lineTo(ro-13, y0).lineTo(ro-13, yo).lineTo(ro-9.6, yo).threePointArc((ro-5.5, y2+.4), (ro-3.2, y2+.6)).lineTo(ro, y2-.6)
    sec = sec.lineTo(ro, y2-1.8).lineTo(ro-6.6, y2-5).lineTo(ro-6.6, y1+5).lineTo(ro, y1+1.8).close()
    barrel = tube(0, y1+.6, 0, ro, ro-1.8, WW-1.2)
    rim = sec.revolve(360, (0, 0, 0), (0, 1, 0)).val().fuse(barrel)
    for i in range(24): rim = rim.fuse(box(ro-4.2, WHEEL_Y, 0, 6.2, WW-7, 1.4).rotate(V(0, 0, 0), V(0, 1, 0), 15*i))
    hub = cyl(0, y0, 0, 17, 4.6)
    for a in (90, 210, 330):
        for da in (-9.5, 9.5):
            hub = hub.fuse(box(29, y0+2.3, 0, 34, 4.6, 5.2).rotate(V(0, 0, 0), V(0, 1, 0), a+da))
        hub = hub.fuse(box(21, y0+2.3, 0, 12, 4.6, 13).rotate(V(0, 0, 0), V(0, 1, 0), a))
    rim = rim.fuse(hub); rim = csk(rim, BOLT, y0+4.6, -1); rim = rim.cut(cyl(0, y0-1, 0, 4, 9))
    part('W01', 'Wheel rim, split spoke', rim, 'graphite', group='wheel', infill=1.); use('W01', 'wheel')
    prof = cq.Workplane('XY').moveTo(ro+.08, y1+.6).lineTo(RW-3.4, y1+.6).threePointArc((RW-.9, y1+4.6), (RW, WHEEL_Y)).threePointArc((RW-.9, y2-4.6), (RW-3.4, y2-.6)).lineTo(ro+.08, y2-.6).close()
    part('W02', 'Bonded rubber tread, 6 mm', prof.revolve(360, (0, 0, 0), (0, 1, 0)).val(), 'rubber', 'rubber', group='wheel', buy='tread'); use('W02', 'wheel')
    screws('H24', 3, 12, 'csk', BOLT, 'wheel', y0+4.6, -1)


# ================================ torso ==================================================
SIDE = [(-40, 34), (-40, 121), (-27, 134.5), (47, 134.5), (61, 130.5), (105, 97), (97, 55), (104.5, 38), (104.5, -8), (95, -27), (84, -35), (52, -35), (44, 34)]
SR = [4, 9, 12, 14, 14, 6, 10, 8, 12, 8, 6, 3, 3]
FRONT = [(-62.5, -40), (-62.5, 80), (-56, 100), (-55, 116), (-45, 131), (-37, 134.5), (37, 134.5), (45, 131), (55, 116), (56, 100), (62.5, 80), (62.5, -40)]
FR = [0, 10, 14, 12, 8, 6, 6, 8, 12, 14, 10, 0]
TOP = [(-40, -62.5), (82, -62.5), (100, -57.5), (107, -42), (107, 42), (100, 57.5), (82, 62.5), (-40, 62.5)]
TR = [6, 14, 14, 10, 10, 14, 14, 6]


def envelope(d=0.):
    f = (lambda p: inset(p, d)) if d else (lambda p: p)
    r = lambda q: [max(0, v-d) for v in q]
    def ordered(p, q):                       # keep corner radii matched after shapely reorders the ring
        o = f(p)
        return o, [min(((hypot(a[0]-b[0], a[1]-b[1]), rr) for b, rr in zip(p, r(q))))[1] for a in o]
    a, ra = ordered(SIDE, SR); b, rb = ordered(FRONT, FR); c, rc = ordered(TOP, TR)
    s = prism(a, ra, 'XZ', -80, 80)
    return s.intersect(prism(b, rb, 'YZ', -60, 130)).intersect(prism(c, rc, 'XY', -60, 160))


HAND, HOODP, NOSEP, SHELF = [(-13, 72), (39, 72)], [(-28.6, 58), (54.5, 58)], (77.2, 56), (-23, 4)


CARDS = (29, 47, 65)
POSTS = ((17.8, 40), (17.8, -40), (76, 40), (76, -40))


def torso():
    # ---- side plates carry both leg actuators
    g = unary_union([disc(0, 0, 36.5), disc(XK, 0, 33.2), Polygon([(-34.4, 30), (-34.4, 79), (83, 79), (83, 30)]), Polygon([(-20, -28), (XK+4, -28), (XK+4, 40), (-30, 40)])]
                    + [disc(XK+x, z, 5.2) for x, z in LUGS])
    ear_f, ear_r = [(50*cos(radians(a)), 50*sin(radians(a))) for a in (-49, 158)]
    g = unary_union([g, hull(disc(0, 0, 20), disc(*ear_f, 3.6)), hull(disc(0, 0, 20), disc(*ear_r, 3.6))])
    g = smooth(g, 5, 1.5); global PLATE; PLATE = g
    s = solid(g, 55.6, 4)
    s = s.fuse(box(24.3, 53.4, 77.75, 117.4, 4.8, 2.5), box(-33.1, 53.4, 59, 2.6, 4.8, 40), box(81.7, 53.4, 59, 2.6, 4.8, 40))
    boss = HAND+HOODP+[NOSEP]
    s = s.fuse(*(cyl(x, 51.4, z, 4.2, 5) for x, z in boss), *(box(x, 53, 74, 9, 6, 9.9) for x in SHELF))
    s = drill(s, boss, 2.0, 51, 12); s = s.cut(*(cyl(x, 52.6, 73, 2.0, 7, (0, 0, 1)) for x in SHELF))
    s = s.cut(cyl(0, 40, 0, 24.12, 60), cyl(XK, 40, 0, 24.12, 60))
    for x0 in (0, XK): s = csk(s, [(x0+x, z) for x, z in LUGS], 59.6, -1)
    s = drill(s, [(XK+29.6*cos(radians(a)), 29.6*sin(radians(a))) for a in (-8, -90, -172)], 1.3, 50, 20)
    decks = [(-27, 45.5), (8, 45.5), (43, 45.5), (73, 45.5)]
    s = csk(s, decks, 59.6, -1)
    for x, w in ((-13, 16), (17.5, 16), (41, 14), (65.5, 10)): s = slotted(s, x, 58.5, w, 13, 50, 20)
    part('B01', 'Torso side plate', s, 'slate', handed=True, group='chassis', infill=1.); use('B01', 'base_link')
    for x0 in (0, XK): screws('H31', 3, 10, 'csk', LUGS, 'base_link', 59.6, -1, x0=x0)
    screws('H31', 3, 10, 'csk', decks, 'base_link', 59.6, -1); insert([(x, z) for x, z in decks], 'base_link', 55.4, -1)
    insert(HAND+HOODP+[NOSEP], 'base_link', 59.6, -1)
    # ---- decks
    d = box(22.8, 0, 38.2, 114.6, 110.8, 3.4, 3, '|Z').cut(*(box(-33.1, sy*54, 38, 3.6, 7.4, 20) for sy in (1, -1)))
    for x, z in decks:
        for sy in (1, -1): d = d.fuse(box(x, sy*51.4, 44.8, 9.5, 8, 10)).cut(cyl(x, sy*(49.6 if sy > 0 else 49.6), z, 2., sy*8))
    for x in (-24, 26, 40): d = d.cut(box(x, 0, 38, 7, 44, 8, 3, '|Z'))
    for x in (-14.25, 14.25, 51.75, 78.2): d = d.fuse(box(x, 0, 33.7, 3.5, 98, 5.8))      # cross ribs beside the motor can feet
    for sy in (1, -1): d = d.cut(box(35, sy*43, 38, 40, 9, 8, 4, '|Z'))
    for sx in (-38.4,):
        d = d.fuse(box(-33.4, 0, 47, 2, 60, 16), box(9.3, 0, 47, 2.4, 60, 16))
    for x, y in POSTS: d = d.fuse(box(x, y, 44, 9, 9, 10)).cut(cyl(x, y, 43, 2., 7, (0, 0, 1)))
    for x in CARDS:
        for y in (30, -30): d = d.cut(cyl(x-7.5, y, 30, 1.65, 20, (0, 0, 1)), cyl(x-7.5, y, 30, 3.1, 7.4, (0, 0, 1)))
    fy = Y0['hip']+FOOT_U
    for x0 in (0, XK):
        for x in FOOT_X:
            for sy in (1, -1): d = d.cut(cyl(x0+x, sy*fy, 30, 1.7, 20, (0, 0, 1)), cq.Solid.makeCone(3.1, 1.5, 1.65, V(x0+x, sy*fy, 39.95), V(0, 0, -1)))
    part('B02', 'Lower deck and battery cradle', d, 'slate', group='chassis', infill=1.); use('B02', 'base_link', both=False)
    for x0 in (0, XK):
        for x in FOOT_X:
            for code, z, sg in (('H31', 39.9, -1), ('H10', 36.4, -1)):
                for sy in (1, -1):
                    M = np.array([[1., 0, 0, x0+x], [0, 0, -sg, sy*fy], [0, sg, 0, z], [0, 0, 0, 1]]); INST.append(dict(part=code, frame='base_link', matrix=M, flip=1, group='fastener'))
    # ---- electronics card frame: two printed end posts with a top tray
    rack = box(47, 0, 108, 68, 88, 2.6, 3, '|Z')
    for x, y in POSTS: rack = rack.fuse(box(x, y, 78, 8.5, 8.5, 58)).cut(cyl(x, y, 47, 1.65, 3.6, (0, 0, 1)), box(x, y, 53.6, 6.4, 12, 6.5))
    rack = rack.fuse(box(17.8, 0, 101, 2.4, 80, 12), box(76, 0, 101, 2.4, 80, 12))
    for x in (34, 48.5, 70): rack = rack.cut(box(x, 0, 108, 5, 56, 8, 2, '|Z'))
    rack = rack.fuse(box(79.6, 0, 78.4, 2.6, 46, 59, 3, '|X')).cut(cyl(70, 0, 71, 18.6, 20, (1, 0, 0)), *(cyl(70, y, 71+z, 1.3, 20, (1, 0, 0)) for y, z in ring_pts(22.6, 4, pi/4)))
    ix, iy, iz = (1e3*v for v in G['imu'])
    pads = [(42+sx*21, 26+sy*11.3, 111.4) for sx in (1, -1) for sy in (1, -1)]+[(ix+sx*7, iy+sy*5, iz-.8) for sx in (1, -1) for sy in (1, -1)]
    for x, y, z in pads: rack = rack.fuse(cyl(x, y, 109, 2.4, z-109, (0, 0, 1))).cut(cyl(x, y, 107.4, .9, 9, (0, 0, 1)))
    part('B03', 'Electronics frame', rack, 'slate', group='chassis', infill=.8); use('B03', 'base_link', both=False)
    # card plates hold the driver boards on 3 mm bosses, slotted because the hole pattern needs checking
    c = box(0, 0, 77.6, 2.2, 101.5, 56, 3, '|X').cut(box(0, 26.2, 77.6, 5, 34, 30, 4, '|X'), box(0, -26.2, 77.6, 5, 34, 30, 4, '|X'))
    for y in (-48, -4.5, 4.5, 48):
        for z in (53.4, 102.2): c = c.fuse(box(2.5, y*.985, z, 3.2, 5.4, 5.4))
    c = c.cut(*(cyl(-5, sy*(26.2+dy), 78+dz, 1.3, 12, (1, 0, 0)) for sy in (1, -1) for dy in (-22, 22) for dz in (-24.5, 24.5)))
    c = c.fuse(box(-2.6, 30, 45.9, 7.4, 11, 12.4), box(-2.6, -30, 45.9, 7.4, 11, 12.4)).cut(cyl(-2.6, 30, 39, 2., 7, (0, 0, 1)), cyl(-2.6, -30, 39, 2., 7, (0, 0, 1)))
    part('B12', 'Driver card plate, single boards', c, 'slate', group='chassis', infill=1.)
    for x in CARDS[:2]: use('B12', 'base_link', (x-4.9, 0, .2), both=False)
    c = box(0, 0, 77.6, 2.2, 70, 56, 3, '|X').cut(box(0, 0, 77.6, 5, 32, 34, 4, '|X'))
    c = c.fuse(*(box(2.5, sy*22, 78+sz*22, 3.2, 5.4, 5.4) for sy in (1, -1) for sz in (1, -1))).cut(*(cyl(-5, sy*22, 78+sz*22, 1.3, 12, (1, 0, 0)) for sy in (1, -1) for sz in (1, -1)))
    c = c.fuse(box(-2.6, 30, 45.9, 7.4, 10, 12.4), box(-2.6, -30, 45.9, 7.4, 10, 12.4)).cut(cyl(-2.6, 30, 39, 2., 7, (0, 0, 1)), cyl(-2.6, -30, 39, 2., 7, (0, 0, 1)))
    part('B13', 'Driver card plate, dual board', c, 'slate', group='chassis', infill=1.); use('B13', 'base_link', (CARDS[2]-4.9, 0, .2), both=False)
    electronics(); shell()


def pcb(l, w, h, comps, holes=()):
    """Board lying in the YZ plane, thickness along X, components toward +X."""
    b = box(0, 0, 0, 1.6, l, w)
    for y, z, a, c, t in comps: b = b.fuse(box(.7+t/2, y, z, t+.2, a, c))
    for y, z in holes: b = b.cut(cyl(-5, y, z, 1.6, 20, (1, 0, 0)))
    return b


def electronics():
    e = lambda *a, **k: part(*a, printed=False, group='electronics', **k)
    mh = [(-22, 24.5), (22, 24.5), (-22, -24.5), (22, -24.5)]
    mega = pcb(50, 55, 0, [(0, 12, 18, 25, 3.2), (-12, -20, 22, 9, 10), (13, -20, 14, 9, 10), (-15, -4, 12, 10, 5), (12, -5, 9, 9, 8)], mh)
    e('E01', 'MKS ESP32 FOC Mega, 1 mOhm shunts', mega, 'pcb', 'pcb', 32, buy='mega')
    for x in CARDS[:2]:
        for sy in (1, -1): use('E01', 'base_link', (x, sy*25.4, 78), both=False)
    dual = pcb(52, 52, 0, [(0, 12, 18, 25, 3.2), (-14, -19, 18, 9, 10), (14, -19, 18, 9, 10), (-15, -4, 10, 10, 5), (14, -4, 10, 10, 5)], [(-22, 22), (22, 22), (-22, -22), (22, -22)])
    e('E02', 'MKS ESP32 FOC V2.0 dual, 5 mOhm shunts', dual, 'pcb', 'pcb', 30, buy='dual'); use('E02', 'base_link', (CARDS[2], 0, 78), both=False)
    lay = lambda l, w, t, c: cq.Workplane(obj=box(0, 0, 0, l, w, 1.6).fuse(*(box(x, y, .7+h/2, a, b, h+.2) for x, y, a, b, h in c))).val()
    e('E03', 'ESP32 master controller', lay(51.5, 28.3, 0, [(14, 0, 25.5, 18, 3.2), (-22.8, 0, 6, 8, 2.8)]), 'pcb', 'pcb', 10, buy='esp32'); use('E03', 'base_link', (42, 26, 112.2), both=False)
    e('E04', 'BMI270/MPU-6050 IMU module', lay(21, 16, 0, [(0, 0, 4, 4, 1)]), 'pcb', 'pcb', 2, buy='imu'); use('E04', 'base_link', tuple(1e3*v for v in G['imu']), both=False)
    e('E05', 'SN65HVD230 CAN transceiver', lay(22, 11.5, 0, [(0, 0, 5, 4, 1.5), (-9.5, 0, 2.6, 10, 5)]), 'pcb', 'pcb', 2.2, buy='can')
    for i in range(6): use('E05', 'base_link', (28+24*(i//3), -15.2-12.4*(i % 3), 110.4), both=False)
    bl, bw, bh = cfg['battery']['size_mm']
    b = box(0, 0, 0, bh, bl, bw, 3, '|X')
    e('E06', '4S 1500 mAh LiPo pack', b, 'battery', 'other', cfg['battery']['mass']*1e3, buy='battery'); use('E06', 'base_link', (-12.1, 0, 40.1+bw/2), both=False)
    # 42 x 88 board: mini ISO relay 28 x 28 x 25, two rows of mini blade fuses, two capacitors, two 10 W brake resistors (48 mm long) with the
    # precharge resistor above one of them, and a flat 22 x 17 mm buck module under the stop button body. F1 sits in the battery lead.
    pdb = box(0, 0, 0, 42, 88, 2, 2, '|Z').fuse(box(-6.5, -29, 13.4, 28, 28, 25), box(-10, -.8, 7.9, 21.6, 25, 14), box(-10, 27, 2.9, 17, 22, 4), box(16.1, 19.6, 10.9, 9.5, 48, 20), box(5.9, 19.6, 5.4, 9.5, 48, 9), cyl(14.6, -36, .9, 5, 20, (0, 0, 1)), cyl(14.6, -24, .9, 5, 20, (0, 0, 1)))
    e('E07', 'Power board: relay, branch fuses, precharge, buck, brake', pdb, 'graphite', 'other', 118, buy='power'); use('E07', 'base_link', (-13, 0, 88.75), both=False)
    tr = box(-13, 0, 86.5, 42, 88, 2.4, 2, '|Z')
    for sy in (1, -1):
        for x in SHELF: tr = tr.fuse(box(x, sy*49.3, 83.4, 8.4, 12, 8.6)).cut(cyl(x, sy*52.6, 70, 1.65, 30, (0, 0, 1)))
    part('B04', 'Power shelf', tr, 'slate', group='chassis', infill=1.); use('B04', 'base_link', both=False)
    loom = box(0, 0, 0, 9, 34, 10, 3, '|X')
    e('E08', 'Torso loom and connectors', loom, 'graphite', 'other', 70, buy='loom'); use('E08', 'base_link', (15.4, 0, 45.2), both=False)
    fan = box(0, 0, 0, 10.4, 40, 40, 4, '|X').cut(cyl(-6, 0, 0, 18.6, 12, (1, 0, 0))).fuse(cyl(-4.5, 0, 0, 8, 9, (1, 0, 0)), box(-4, 0, 0, 1.6, 38, 3), box(-4, 0, 0, 1.6, 3, 38))
    for i in range(7): fan = fan.fuse(box(0, 0, 12.6, 1.2, 9, 11).rotate(V(0, 0, 0), V(0, 0, 1), 28).rotate(V(0, 0, 0), V(1, 0, 0), i*360/7))
    for y, z in ring_pts(22.6, 4, pi/4): fan = fan.cut(cyl(-8, y, z, 1.7, 16, (1, 0, 0)))
    e('E09', '40 mm 5 V fan', fan, 'graphite', 'other', 12, buy='fan'); use('E09', 'base_link', (86.2, 0, 71), both=False)
    es = cyl(0, 0, 0, 11, 26, (1, 0, 0)).fuse(cyl(-3, 0, 0, 14.5, 3, (1, 0, 0)), cyl(-15, 0, 0, 13, 12.2, (1, 0, 0)))
    e('E10', 'Latching stop button', es, 'red', 'other', 28, buy='estop'); use('E10', 'base_link', (-40.2, 27, 107), both=False)


def shell():
    out, inn = envelope(), envelope(2.4)
    sh = out.cut(inn)
    # chin opens downward around the knee actuators
    sh = sh.cut(box(20, 0, -20, 120, 200, 106.4))                           # nothing behind x = 80 below the deck
    sh = sh.cut(box(70, 0, -60, 100, 200, 60))
    sh = sh.cut(box(90, 0, 10, 60, 200, 1).translate(V(0, 0, -300)))
    sh = sh.cut(box(15, 0, 36, 105.2, 120.2, 8))                             # open floor above the actuators
    front = box(130, 0, 50, 120, 200, 200)                                  # x > 70 is the nose
    lip = lambda a: a
    nose = sh.intersect(front); hood = sh.cut(front)
    for sy in (1, -1):                                                      # side walls stop at the side plate
        nose = nose.cut(box(80, sy*80, -20, 80, 41, 106.4))
        nose = nose.cut(solid(PLATE.buffer(.6), 55 if sy > 0 else -60.2, 5.2), cyl(XK, sy*55, 0, 34.2, sy*5), cyl(XK, sy*52, 0, 35.6, sy*30)); hood = hood.cut(cyl(XK, sy*52, 0, 35.6, sy*30))
    # visor band and grille
    for z in range(60, 83, 5): nose = nose.cut(box(97, 0, z, 24, 34, 2.4, 1., '|X'))
    for i in range(-3, 4): nose = nose.cut(box(103, i*8.5, 12, 12, 3.4, 24, 1.6, '|X'))
    band = out.cut(envelope(1.2)).intersect(box(103, 0, 91.5, 40, 104, 9))
    nose = nose.cut(out.cut(envelope(1.25)).intersect(box(103, 0, 91.5, 40, 104.4, 9.4)))
    part('B11', 'Visor strip', band, 'visor', group='shell', infill=1.); use('B11', 'base_link', both=False)
    nose = nose.cut(*(cyl(NOSEP[0], sy*50, NOSEP[1], 1.65, sy*30, (0, 1, 0)) for sy in (1, -1)))
    nose = max(nose.Solids(), key=lambda a: a.Volume())
    roofp = [(64, sy*28) for sy in (1, -1)]
    for x, y in roofp: nose = nose.fuse(box(70, y, 118.5, 18, 12, 3).intersect(out)).cut(cyl(x, y, 110, 1.3, 30, (0, 0, 1)))
    part('B05', 'Nose shell with visor', nose, 'ice', group='shell', infill=1.); use('B05', 'base_link', both=False)
    # rear door
    door = [(-46, 40), (46, 40), (46, 88), (-46, 88)]
    cutter = prism(door, 4, 'YZ', -45, -34)
    dz = prism(inset(door, .35), 3.6, 'YZ', -40, -37.6)
    hood = hood.cut(cutter)
    rim = prism([(-50, 36), (50, 36), (50, 92), (-50, 92)], 4, 'YZ', -37.6, -35.6).cut(prism([(-40, 45), (40, 45), (40, 83), (-40, 83)], 4, 'YZ', -38, -35))
    ds = [(y, z) for y in (-43, 43) for z in (44, 84)]
    hood = hood.fuse(rim.intersect(inn)).cut(*(cyl(-45, y, z, 1.3, 12, (1, 0, 0)) for y, z in ds))
    dz = prism([(-45.65, 40.35), (45.65, 40.35), (45.65, 87.65), (-45.65, 87.65)], 3.6, 'YZ', -40, -37.6)
    dz = dz.cut(*(cyl(-45, y, z, 1.65, 12, (1, 0, 0)) for y, z in ds))
    for y in (-26, 0, 26):
        for z in (54, 60, 66, 72): dz = dz.cut(box(-39, y, z, 8, 18, 2.6, 1.2, '|X'))
    part('B06', 'Rear battery door', dz, 'slate', group='shell', infill=1.); use('B06', 'base_link', both=False)
    hood = hood.cut(cyl(-50, 27, 107, 11.2, 20, (1, 0, 0)))
    for sy in (1, -1):
        for i in range(8):                                                  # slanted side vents as on the reference
            v = box(0, 0, 0, 2.2, 30, 11, 1, '|Y').rotate(V(0, 0, 0), V(0, 1, 0), 38).translate(V(4+5.2*i, sy*58, 105)); hood = hood.cut(v)
        for x, z in HAND: hood = hood.cut(cyl(x, sy*50, z, 1.65, sy*30, (0, 1, 0)))
        for x, z in HOODP: hood = hood.cut(cyl(x, sy*50, z, 1.65, sy*30, (0, 1, 0)))
        for x in (-18, 40): hood = hood.cut(cyl(x, sy*31, 120, 1.65, 30, (0, 0, 1)))
    for x, y in roofp: hood = hood.fuse(cyl(x, y, 120.2, 4.5, 14, (0, 0, 1)).intersect(out)).cut(cyl(x, y, 110, 1.65, 40, (0, 0, 1)))
    part('B07', 'Torso hood', hood, 'ice', group='shell', infill=1.); use('B07', 'base_link', both=False)
    rail = box(10.5, 31, 136.6, 72, 6.5, 4.2, 2, '|Z').cut(box(10.5, 31, 138, 50, 2.6, 4, 1.2, '|Z'))
    rail = rail.cut(*(cyl(x, 31, 130, 1.65, 12, (0, 0, 1)) for x in (-18, 40)), *(cyl(x, 31, 136.8, 3, 12, (0, 0, 1)) for x in (-18, 40)))
    part('B08', 'Roof rail', rail, 'graphite', group='shell', infill=1.); use('B08', 'base_link')
    h = box(13, 83, 73, 62, 8, 9, 3.4, '|X').fuse(box(-13, 72.6, 72.5, 9, 21, 9.6, 2.5, '|Y'), box(39, 72.6, 72.5, 9, 21, 9.6, 2.5, '|Y'))
    h = h.cut(out).cut(*(cyl(x, 50, z, 1.65, 60) for x, z in HAND), *(cyl(x, 71, z, 3.1, 60) for x, z in HAND))
    part('B09', 'Side handle', h, 'ice', group='shell', infill=.6); use('B09', 'base_link')
    screws('H32', 3, 16, 'socket', HAND, 'base_link', 71, -1)
    screws('H33', 3, 8, 'button', HOODP+[NOSEP], 'base_link', 62.5, -1)
    # knee drive cover, in the place of the reference robot's front hip pods
    c = cyl(XK, 60, 0, 35, 18.6).cut(cyl(XK, 59, 0, 33, 17.6))
    c = c.cut(box(XK-34, 67.3, 20.5, 46, 16.6, 29))                         # drive rod passes here
    for i in range(4): c = c.cut(tube(XK, 77.8, 0, 28-5.2*i, 26.4-5.2*i, 2))
    ft = [(XK+29.6*cos(radians(a)), 29.6*sin(radians(a))) for a in (-8, -90, -172)]
    for x, z in ft: c = c.fuse(cyl(x, 59.7, z, 3.9, 17).intersect(cyl(XK, 59, 0, 35, 20)))
    c = c.cut(*(cyl(x, 50, z, 1.65, 40) for x, z in ft), *(cyl(x, 72, z, 3.1, 40) for x, z in ft))
    screws('H32', 3, 16, 'socket', ft, 'base_link', 72, -1)
    part('B10', 'Knee drive cover', c, 'ice', group='shell', infill=1.); use('B10', 'base_link')


def build():
    PARTS.clear(); INST.clear()
    actuator_parts()
    for a in ('hip', 'knee', 'wheel'): actuator(a)
    leg(); torso()
    sp = spring_solid(cfg['poses']['stand'][1])
    part('L11', 'Knee extension spring', sp, 'steel', 'steel', 9.0, group='linkage', buy='spring')
    use('L11', 'thigh')
    return PARTS, INST


if __name__ == '__main__':
    import time; t = time.time(); p, i = build(); print(len(p), 'parts', len(i), 'instances', round(time.time()-t, 1), 's')
