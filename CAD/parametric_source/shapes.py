"""Geometry helpers. Local units mm, X forward, Y left, Z up. Profiles live in the XZ plane."""
from math import cos, sin, tan, pi, sqrt, radians, acos, atan2, hypot
import cadquery as cq
import numpy as np
from shapely.geometry import Polygon, Point
from shapely.ops import unary_union

V = cq.Vector


def cyl(x, y, z, r, t, axis=(0, 1, 0)):
    return cq.Solid.makeCylinder(r, abs(t), V(x, y, z), V(*(axis if t > 0 else tuple(-c for c in axis))))


def cone(x, y, z, r1, r2, t):
    return cq.Solid.makeCone(r1, r2, abs(t), V(x, y, z), V(0, 1 if t > 0 else -1, 0))


def box(x, y, z, a, b, c, r=0, edges='|Y'):
    s = cq.Workplane().box(a, b, c)
    if r: s = s.edges(edges).fillet(r)
    return s.val().translate(V(x, y, z))


def tube(x, y, z, ro, ri, t):
    return cyl(x, y, z, ro, t).cut(cyl(x, y-1, z, ri, t+2))


def ring_pts(r, n, phase=0., x=0., z=0.):
    return [(x+r*cos(phase+2*pi*i/n), z+r*sin(phase+2*pi*i/n)) for i in range(n)]


def plate(ps, y, t):
    """Extrude a closed (x, z) polyline from y to y + t."""
    return cq.Workplane('XZ', origin=(0, y, 0)).polyline([tuple(map(float, p)) for p in ps]).close().extrude(-t).val()


def drill(s, pts, r, y, t):
    return s.cut(*(cyl(x, y, z, r, t) for x, z in pts))


def csk(s, pts, y, face, d=3.0, t=30, clear=.2):
    """Countersunk clearance hole. y is the flush face, face=+1 if the screw enters toward +Y."""
    for x, z in pts:
        s = s.cut(cyl(x, y-.01*face, z, d/2+clear, face*t))
        s = s.cut(cone(x, y-.01*face, z, d+.1, d/2, face*(d/2+.1)))
    return s


def slotted(s, x, z, w, h, y, t, ang=0.):
    b = box(0, 0, 0, w, t, h, min(w, h)*.49).translate(V(0, t/2, 0)).rotate(V(0, 0, 0), V(0, 1, 0), ang)
    return s.cut(b.translate(V(x, y, z)))


# ---- shapely outlines: hulls and smooth unions become exact line/arc free polylines ----
def disc(x, z, r, n=48): return Point(x, z).buffer(r, quad_segs=n//4)
def hull(*g): return unary_union(g).convex_hull
def smooth(g, r_in, r_out=0.):
    g = g.buffer(r_in, quad_segs=10).buffer(-r_in-r_out, quad_segs=10)
    return g.buffer(r_out, quad_segs=10) if r_out else g
def solid(g, y, t, tol=.03):
    g = g.simplify(tol)
    s = plate(list(g.exterior.coords)[:-1], y, t)
    for h in g.interiors: s = s.cut(plate(list(h.coords)[:-1], y-1, t+2))
    return s


def rounded(ps, r):
    """Closed wire (x, y tuples in the active plane) with tangent arcs at every corner."""
    n = len(ps); rs = r if isinstance(r, (list, tuple)) else [r]*n
    out = []
    for i in range(n):
        p0, p, p1 = (np.array(ps[(i+k) % n], float) for k in (-1, 0, 1))
        a, b = p0-p, p1-p; la, lb = np.linalg.norm(a), np.linalg.norm(b); a, b = a/la, b/lb
        th = acos(max(-1, min(1, float(a@b))))
        d = min(rs[i]/tan(th/2), .46*la, .46*lb); q = d*tan(th/2)
        if q < .15 or th > pi-.02: out.append((p, None, p)); continue
        m = (a+b)/np.linalg.norm(a+b)
        out.append((p+a*d, p+m*(q/sin(th/2)-q), p+b*d))
    return out


def prism(ps, r, plane, lo, hi):
    """Extrude rounded polygon along the normal axis of 'XZ' (y), 'YZ' (x) or 'XY' (z)."""
    pts = rounded(ps, r)
    w = {'XZ': cq.Workplane('XZ', origin=(0, lo, 0)), 'YZ': cq.Workplane('YZ', origin=(lo, 0, 0)),
         'XY': cq.Workplane('XY', origin=(0, 0, lo))}[plane]
    w = w.moveTo(*pts[0][2])
    for a, m, b in pts[1:]+pts[:1]:
        w = w.lineTo(*a)
        if m is not None: w = w.threePointArc(tuple(m), tuple(b))
    return w.close().extrude((hi-lo)*(-1 if plane == 'XZ' else 1)).val()


def inset(ps, d):
    g = Polygon(ps).buffer(-d, join_style=2, mitre_limit=8)
    return list(g.exterior.coords)[:-1]


# ---- involute gears --------------------------------------------------------------------
def inv(a): return tan(a)-a


def gear_profile(z, m, alpha=20., backlash=0., addendum=1., dedendum=1.25, phase=0., n=7):
    """External involute outline as (x, z) points, tooth centre at angle phase.

    The same outline with enlarged addendum/dedendum and negative backlash cuts an internal ring.
    backlash is the tangential gap taken from this gear at the pitch circle, mm.
    """
    al = radians(alpha); rp = z*m/2; rb = rp*cos(al); ra, rf = rp+addendum*m, rp-dedendum*m
    half = pi/(2*z)-backlash/(2*rp)
    def width(r):
        if r <= rb: return half+inv(al)
        return half+inv(al)-inv(acos(rb/r))
    lo = max(rf, rb)
    rs = np.linspace(lo, ra, n)
    flank = [(r, width(r)) for r in rs]
    if rf < lo-1e-6: flank = [(rf, min(width(lo), .92*pi/z))]+flank
    pts = []
    for i in range(z):
        c = phase+2*pi*i/z
        for r, w in flank: pts.append((r*cos(c-w), r*sin(c-w)))
        for r, w in reversed(flank): pts.append((r*cos(c+w), r*sin(c+w)))
    return pts


def mesh_phase(S, P, R, alpha):
    """Planet tooth phase for a sun tooth at angle 0 and a planet at direction alpha.
    Also returns the ring tooth-space phase that this planet requires."""
    fs = S*alpha/(2*pi)
    psi_p = alpha+pi-2*pi*(.5-fs)/P
    fp = P*(alpha-psi_p)/(2*pi)
    return psi_p, alpha-2*pi*fp/R


def screw(x, y, z, d, l, face=1, head='socket'):
    """Metric screw. y is the bearing plane of the head (flush face for 'csk'); shank runs along face*Y."""
    s = cyl(x, y, z, d*.48, face*l)
    if head == 'csk':
        s = s.fuse(cone(x, y, z, d*.95, d*.48, face*d*.48)); top, dep = y, d*.35
    else:
        k = {'socket': d, 'button': d*.55, 'hex': d*.7}[head]; r = {'socket': .915, 'button': .95, 'hex': 1.0}[head]*d
        h = cyl(x, y, z, r, -face*k) if head != 'hex' else plate(ring_pts(r, 6, 0, x, z), min(y, y-face*k), k)
        s = s.fuse(h); top, dep = y-face*k, min(k*.6, d*.5)
    if head != 'hex':
        a = top-face*.2
        s = s.cut(plate(ring_pts(d*.48, 6, 0, x, z), min(a, a+face*(dep+.2)), dep+.2))
    return s


def coil(p0, p1, D, d, hook=7., turns=22):
    """Extension spring envelope between two (x, y, z) points: body tube with coil grooves plus end loops."""
    p0, p1 = np.array(p0, float), np.array(p1, float); L = np.linalg.norm(p1-p0); u = (p1-p0)/L
    bl = L-2*hook
    s = cq.Workplane('XY').circle(D/2+d/2).circle(D/2-d/2).extrude(bl).val().translate(V(0, 0, hook))
    step = bl/turns
    for i in range(turns):
        g = cq.Workplane('XZ').center(D/2+d*.62, hook+step*(i+.5)).circle(min(step*.24, d*.42)).revolve(360, (-(D/2+d*.62), 0, 0), (-(D/2+d*.62), 1, 0)).val()
        s = s.cut(g)
    r = hook*.5
    for z in (r-1.2, L-r+1.2):
        t = cq.Solid.makeTorus(r-d/2, d/2, V(0, 0, z), V(0, 1, 0)); s = s.fuse(t)
    s = s.fuse(cq.Solid.makeCylinder(d/2, D/2+.4, V(0, 0, hook+.4), V(1, 0, 0)), cq.Solid.makeCylinder(d/2, D/2+.4, V(0, 0, L-hook-.4), V(1, 0, 0)))
    s = s.fuse(cq.Solid.makeCylinder(d/2, 2.2, V(0, 0, hook-1.6), V(0, 0, 1)), cq.Solid.makeCylinder(d/2, 2.2, V(0, 0, L-hook-.6), V(0, 0, 1)))
    # align local +Z with u; loops stay in the XZ plane because both ends share one y
    ang = np.degrees(atan2(u[0], u[2]))
    return s.clean().rotate(V(0, 0, 0), V(0, 1, 0), float(ang)).translate(V(*p0))
