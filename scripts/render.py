"""The 30 catalogue renders, straight from the CAD meshes. No image here is concept art.

    python scripts/render.py          all views (needs an OpenGL display or Xvfb)
    python scripts/render.py 1 14 22  selected views
"""
import sys
import pyvista as pv, vtk
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter
from geometry import *
DEST = ROOT/'renders'; W, H = 2000, 1500
INK, SOFT, ACC = '#20262B', '#69747C', '#B8481A'
NAMES = ['front', 'rear', 'left', 'right', 'top', 'bottom', 'front_left_isometric', 'front_right_isometric', 'rear_left_isometric', 'rear_right_isometric', 'fully_extended', 'balancing', 'crouched',
         'exploded_assembly', 'transparent_body', 'internal_layout', 'electronics', 'battery_placement', 'hip_actuator', 'knee_actuator', 'wheel_actuator', 'gearbox_cross_section', 'encoder_assembly', 'leg_mechanism',
         'dimensioned', 'centre_of_mass', 'joint_axes', 'actuator_assembly', 'chassis_without_shell', 'finished_robot']
MATS = {'abs': (0., .52), 'alloy': (.92, .34), 'steel': (.95, .26), 'brass': (.95, .3), 'rubber': (0., .93), 'pcb': (0., .38), 'other': (.05, .45)}
POSE = {11: 'extend', 13: 'crouch', 30: [.62, -1.34, 0]}
MODULE = ('motor', 'gear', 'actuator', 'sensor')


def font(s, b=False):
    for f in ('/usr/share/fonts/truetype/lato/Lato-%s.ttf' % ('Bold' if b else 'Regular'), '/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf' % ('-Bold' if b else '')):
        if Path(f).exists(): return ImageFont.truetype(f, s)
    return ImageFont.load_default(s)


@lru_cache(None)
def studio():
    """Procedural equirectangular light: soft ceiling, two softboxes, dim floor."""
    h, w = 256, 512; v = np.linspace(1, -1, h)[:, None]*np.ones(w); u = np.linspace(-180, 180, w)[None]*np.ones((h, 1))
    a = np.interp(v, [-1, -.15, .1, 1], [.30, .42, .55, .95])
    for c, hw, lo, hi, g in ((-55, 32, .12, .75, 1.0), (70, 22, .05, .6, .75), (170, 40, .3, .8, .6)): a = np.maximum(a, g*((abs((u-c+180) % 360-180) < hw) & (v > lo) & (v < hi)))
    a = gaussian_filter(a, 5); img = np.stack([a*1.0, a*.99, a*.97], -1); t = pv.Texture((255*np.clip(img, 0, 1)).astype(np.uint8)); t.SetMipmap(True); t.SetInterpolate(True); return t


@lru_cache(8)
def posed(key, exploded):
    q = key if isinstance(key, str) else list(key); return list(scene(q, exploded))


def grab(n, exploded=False, only=None):
    q = POSE.get(n, 'stand'); return [(i, p, a) for i, p, a in posed(q if isinstance(q, str) else tuple(q), exploded) if not only or only(i, p)]


def left(i): return i['flip'] == 1 or 'left' in i['frame']


class Shot:
    def __init__(s, n, items, direction, up=(0, 0, 1), persp=0., floor=True, zoom=1., alpha=None, clip=None, hide_caption=False, size=(W, H), focus=None):
        s.n, s.size, s.items, s.alpha = n, size, items, alpha; p = s.p = pv.Plotter(off_screen=True, window_size=size, lighting='none'); p.set_background('#EFF1F2', top='#FBFBFB')
        d = np.array(direction, float); d /= np.linalg.norm(d); up = np.array(up, float); side = np.cross(up, d); side /= np.linalg.norm(side); up = np.cross(d, side); s.d, s.side, s.up = d, side, up
        groups = {}
        for i, q, a in items:
            o = alpha(i, q) if alpha else 1.
            if o > 0: groups.setdefault((q['color'], q['material'], o), []).append(a)
        pts = []
        for (c, m, o), g in groups.items():
            t = trimesh.util.concatenate(g); mesh = pv.wrap(t)
            if clip and (c, m) is not None:
                mesh = mesh.clip_closed_surface(normal=clip[0], origin=clip[1]) if t.is_watertight else mesh.clip(normal=[-x for x in clip[0]], origin=clip[1])
                if not mesh.n_points: continue
            pts.append(np.array(mesh.points)); metal, rough = MATS.get(m, MATS['other'])
            p.add_mesh(mesh, color=[(int(c[j:j+2], 16)/255)**2.1 for j in (0, 2, 4)], opacity=o, pbr=True, metallic=metal, roughness=rough, smooth_shading=True, split_sharp_edges=True, feature_angle=32)
        v = s.v = np.vstack(pts); p.set_environment_texture(studio())
        s.flat = not persp
        for pos, k in (((.9, -.7, 1.2), 1.5), ((.7, 1.1, .35), .7), ((-1.1, .4, .9), .9)):
            x = d*pos[0]+side*pos[1]+up*pos[2]; p.add_light(pv.Light(position=tuple(x*3000), focal_point=(0, 0, 0), intensity=k, light_type='scene light'))
        z0 = v[:, 2].min()
        if floor and d[2] > -.05: s.shadow(v, z0)
        a = v@np.array([side, up, d]).T; lo, hi = a.min(0), a.max(0); c = ((lo+hi)/2)@np.array([side, up, d]) if focus is None else np.array(focus, float)
        half = max(hi[1]-lo[1], (hi[0]-lo[0])*size[1]/size[0])*.5*1.22/zoom; s.half, s.c = half, c
        if persp: r = half/np.tan(np.radians(persp/2)); p.camera_position = [c+d*r, c, up]; p.camera.view_angle = persp
        else: p.camera_position = [c+d*3000, c, up]; p.enable_parallel_projection(); p.camera.parallel_scale = half
        p.reset_camera_clipping_range(); s.caption = not hide_caption

    def shadow(s, v, z0, n=256):
        lo, hi = v.min(0)-90, v.max(0)+90; hgt = np.clip(1-(v[:, 2]-z0)/160, 0, 1)**2
        im, _, _ = np.histogram2d(v[:, 1], v[:, 0], bins=n, range=[[lo[1], hi[1]], [lo[0], hi[0]]], weights=hgt); im = gaussian_filter(np.minimum(im, 4), n*7/(hi[0]-lo[0])*1.2)+.6*gaussian_filter(np.minimum(im, 4), n*26/(hi[0]-lo[0])); im = np.clip(im/np.percentile(im, 99.5), 0, 1)
        e = np.ones((n, n)); r = np.linspace(0, 1, 24); e[:24] *= r[:, None]; e[-24:] *= r[::-1][:, None]; e[:, :24] *= r; e[:, -24:] *= r[::-1]
        tex = np.zeros((n, n, 4), np.uint8); tex[..., :3] = 30; tex[..., 3] = (105*im*e).astype(np.uint8)
        pl = pv.Plane(center=((lo[0]+hi[0])/2, (lo[1]+hi[1])/2, z0-.6), direction=(0, 0, 1), i_size=hi[0]-lo[0], j_size=hi[1]-lo[1]); s.p.add_mesh(pl, texture=pv.Texture(tex[::-1].copy()), lighting=False)

    def finish(s, title=None, labels=(), draw=None, ssao=True):
        p = s.p
        s.ids = s.idmap(labels); 
        if ssao and not s.flat: p.enable_ssao(radius=14, bias=.4, kernel_size=64, blur=True)
        p.enable_anti_aliasing('ssaa'); im = Image.fromarray(p.screenshot(return_img=True)).convert('RGB'); s.im = im; s.dr = ImageDraw.Draw(im)
        if draw: draw(s)
        s.labels(labels)
        if s.caption: s.dr.text((60, 48), title or NAMES[s.n-1].replace('_', ' ').capitalize(), font=font(44, True), fill=INK); s.dr.text((60, 104), 'MiniTRON-6 revision '+cfg['revision']+', rendered from CAD', font=font(25), fill=SOFT)
        DEST.mkdir(exist_ok=True); f = DEST/f'{s.n:02}_{NAMES[s.n-1]}.png'; im.save(f, optimize=False); p.close(); print(f.name, flush=True)

    def idmap(s, labels):
        """Second flat pass with one colour per labelled part: the anchor is the most interior visible pixel."""
        want = [x for _, x in labels if isinstance(x, tuple) and isinstance(x[0], str)]
        if not want: return {}
        from scipy.ndimage import distance_transform_edt
        p = pv.Plotter(off_screen=True, window_size=s.size, lighting='none'); p.set_background('black'); out = {}; col = {}
        for i, q, a in s.items:
            if s.alpha and s.alpha(i, q) < .5 and not any(i['part'] == w[0] for w in want): continue
            y = np.sign(a.bounds.mean(0)[1]); k = next((n for n, w in enumerate(want) if w[0] == i['part'] and (w[1] is None or w[1] == y)), None)
            if s.alpha and s.alpha(i, q) < .5 and k is not None: a = a.copy(); 
            c = (10, 10, 10) if k is None else (60+7*k, 255-9*k, 40+11*k); col[k] = c; p.add_mesh(pv.wrap(a), color=c, lighting=False, opacity=1.)
        p.camera = s.p.camera.copy(); p.reset_camera_clipping_range(); im = np.asarray(p.screenshot(return_img=True))[..., :3].astype(int); p.close()
        for k, w in enumerate(want):
            if k not in col: raise KeyError(w)
            m = (abs(im-np.array(col[k])).sum(-1) <= 3); 
            if not m.any(): print('label hidden:', w[0], flush=True); continue
            d = distance_transform_edt(m); y, x = np.unravel_index(d.argmax(), d.shape); out[w] = (float(x), float(y))
        return out

    def px(s, x):
        if isinstance(x, tuple) and isinstance(x[0], str): return s.ids[x]
        r = s.p.renderer; r.SetWorldPoint(*map(float, x), 1.); r.WorldToDisplay(); a = r.GetDisplayPoint(); k = s.im.size[0]/s.p.window_size[0]; return a[0]*k, s.im.size[1]-a[1]*k

    def labels(s, items, col=None):
        """Leader-line labels in two columns, ordered by height so lines do not cross."""
        q = [(t, *s.px(x)) for t, x in items if not (isinstance(x, tuple) and isinstance(x[0], str) and x not in s.ids)]; cx = s.im.size[0]/2; F = font(30, True)
        for sidel in (True, False):
            L = sorted([a for a in q if (a[1] < cx) == sidel], key=lambda a: a[2]); 
            if not L: continue
            gap = 74; ys = [a[2] for a in L]
            for k in range(1, len(ys)): ys[k] = max(ys[k], ys[k-1]+gap)
            over = max(0, ys[-1]-(s.im.size[1]-90)); ys = [y-over for y in ys]
            for k in range(len(ys)-2, -1, -1): ys[k] = min(ys[k], ys[k+1]-gap)
            if ys[0] < 190: ys = [y+190-ys[0] for y in ys]
            for (t, x, y), ly in zip(L, ys):
                w = s.dr.textlength(t, font=F); tx = 60 if sidel else s.im.size[0]-60-w; ex = tx+w+14 if sidel else tx-14
                s.dr.line([(ex, ly), (x, y)], fill='white', width=7); s.dr.line([(ex, ly), (x, y)], fill=ACC, width=3); s.dr.ellipse((x-8, y-8, x+8, y+8), fill=ACC, outline='white', width=2); s.dr.text((tx, ly), t, font=F, fill=INK, anchor='lm', stroke_width=5, stroke_fill='#F6F7F7')


def shell_screw(i, p):
    """Screws that only hold shell parts, hidden when the shell is hidden."""
    y = abs(np.array(i['matrix'])[1, 3]); return i['frame'] == 'base_link' and (i['part'] in ('H32', 'H33') or i['part'] == 'H04' and y > 12)


def module(axis):
    """Left actuator module of one axis with its own fasteners."""
    fr = {'hip': ('base_link', 'left_hip', 'left_thigh'), 'knee': ('base_link', 'left_knee', 'left_crank'), 'wheel': ('left_shank', 'left_wheel')}[axis]; O = {'hip': (0, 0), 'knee': (G['knee_motor_x']*1e3, 0)}
    def f(i, p):
        if i['flip'] != 1 or not i['frame'].startswith(fr) or i['frame'] == 'left_wheel' and i['part'] not in ('A07', 'A08', 'H03'): return False
        if p['group'] not in MODULE and not (i['part'] in ('H02', 'H03', 'H04', 'H10')): return False
        if i['frame'] == 'base_link':
            x, y, z = np.array(i['matrix'])[:3, 3]; return abs(x-O[axis][0]) < 33 and abs(z) < 33 and (p['group'] in MODULE or y < 50)
        if i['part'] in ('H10',): return i['frame'].endswith(('thigh', 'crank', 'wheel')) and False
        if i['frame'] == 'left_thigh' and p['group'] not in MODULE and i['part'] != 'H03': return False
        return True
    return f


def tube(s, a, b, r=1.1, c=ACC): s.p.add_mesh(pv.Line(a, b).tube(radius=r), color=c, lighting=False)


def render(n):
    iso = {7: (1, .85, .42), 8: (1, -.85, .42), 9: (-1, .85, .42), 10: (-1, -.85, .42)}; V = {1: (1, 0, 0), 2: (-1, 0, 0), 3: (0, 1, 0), 4: (0, -1, 0), 5: (0, 0, 1), 6: (0, 0, -1)}
    if n <= 6: Shot(n, grab(n), V[n], zoom=.93, up=(1, 0, 0) if n > 4 else (0, 0, 1), floor=n < 5).finish()
    elif n <= 10: Shot(n, grab(n), iso[n], persp=22).finish()
    elif n in (11, 12, 13): Shot(n, grab(n), {11: (.75, 1, .2), 12: (1, .55, .2), 13: (.75, 1, .3)}[n], persp=22).finish(f"{NAMES[n-1].replace('_', ' ').capitalize()}, {max(a.bounds[1][2] for *_, a in grab(n)):.0f} mm tall")
    elif n == 14: Shot(n, grab(n, True), (1, .42, .34), persp=18, floor=False, zoom=1.1).finish('Exploded assembly')
    elif n == 15: Shot(n, grab(n), (1, .8, .38), persp=22, alpha=lambda i, p: .16 if p['group'] == 'shell' else 1.).finish('Transparent body', ssao=False)
    elif n == 16:
        I = grab(n, only=lambda i, p: p['group'] != 'shell' and not shell_screw(i, p) and not (i['part'] in ('B01', 'H31', 'H10') and i['flip'] == 1 and np.array(i['matrix'])[1, 3] > 40 or i['part'] == 'B01' and i['flip'] == 1) and i['frame'] in ('base_link',) or 'crank' in i['frame'] or 'knee_' in i['frame'] or 'hip_' in i['frame'] and i['part'] != 'H10'); d = (.55, 1, .42); s = Shot(n, I, d, persp=20, floor=False, zoom=.86)
        s.finish('Internal layout, left side plate removed', [(t, (c, sd)) for t, c, sd in (('4S battery', 'E06', None), ('Power board', 'E07', None), ('Leg motor drivers', 'E01', 1), ('Wheel motor driver', 'E02', None), ('ESP32 master', 'E03', None), ('IMU', 'E04', None), ('Lower deck', 'B02', None), ('Knee motor module', 'A10', 1), ('Stop button', 'E10', None), ('Fan', 'E09', None))])
    elif n == 17:
        I = grab(n, only=lambda i, p: p['group'] == 'electronics' and i['part'] != 'E06' or i['part'] in ('B12', 'B13', 'B03')); d = (.8, .9, .55); s = Shot(n, I, d, persp=20, floor=False, zoom=.86, alpha=lambda i, p: .22 if i['part'] == 'B03' else 1.)
        s.finish('Electronics', [(t, (c, sd)) for t, c, sd in (('Leg drivers', 'E01', 1), ('Wheel driver', 'E02', None), ('ESP32 master', 'E03', None), ('IMU', 'E04', None), ('CAN transceivers', 'E05', None), ('Power board', 'E07', None), ('Fan', 'E09', None), ('Stop button', 'E10', None))], ssao=False)
    elif n == 18:
        I = grab(n, only=lambda i, p: i['part'] in ('E06', 'B02', 'B06', 'E07', 'B04') or i['part'] == 'B01'); d = (-.9, .8, .6); s = Shot(n, [(i, p, a.copy().apply_translation([-70, 0, 0]) if i['part'] == 'B06' else a) for i, p, a in I], d, persp=20, floor=False, zoom=.74, alpha=lambda i, p: .22 if i['part'] in ('B01', 'B04', 'E07') else 1.)
        s.finish('Battery placement', [('4S 1500 mAh pack', ('E06', None)), ('Rear door', ('B06', None)), ('Cradle in the lower deck', ('B02', None))], ssao=False)
    elif n in (19, 20, 21):
        ax = {19: 'hip', 20: 'knee', 21: 'wheel'}[n]; extra = {'hip': ('T01', 'L02'), 'knee': ('L01', 'L03'), 'wheel': ('S01', 'W01', 'W02')}[ax]; f = module(ax); I = grab(n, only=lambda i, p: f(i, p) or i['part'] in extra and i['flip'] == 1); d = (.85, .9, .35)
        s = Shot(n, I, d, persp=20, floor=False, zoom=.9, alpha=lambda i, p: .28 if i['part'] in ('T01', 'W01', 'W02', 'A11') else 1.); t = {'hip': [('Motor can', 'A11'), ('Gear housing', 'A10'), ('Thigh beam', 'T01'), ('Bell crank for the knee drive', 'L02')], 'knee': [('Motor can', 'A11'), ('Gear housing', 'A10'), ('Crank', 'L01'), ('Drive rod', 'L03')], 'wheel': [('Shin with motor can', 'S01'), ('Gear housing', 'A10'), ('Rim', 'W01'), ('Rubber tread', 'W02'), ('Motor plate', 'A12')]}[ax]
        s.finish(f'{ax.capitalize()} actuator, left', [(a, (c, None)) for a, c in t], ssao=False)
    elif n == 22:
        f = module('hip'); I = grab(n, only=lambda i, p: f(i, p) or i['frame'] == 'left_thigh' and i['part'] in ('A07', 'A08', 'H03')); c = np.array([0, 0, np.mean([a.bounds.mean(0)[2] for i, p, a in I if i['part'] == 'A10'])])
        half = [(i, p, a) for i, p, a in I]; s = Shot(n, half, (1, .0, .0), floor=False, clip=((-1, 0, 0), (.05, 0, c[2])), zoom=.84); w = lambda y, z: (0, y+.7, c[2]+z)
        s.finish('Gearbox cross-section, 5.5:1 planetary', [('5010 stator and rotor', w(22, 18)), ('Steel sun pinion, 12 teeth', w(42.4, 3.5)), ('Planet, 21 teeth', w(42.4, 16.5)), ('54 tooth ring in the housing', w(42.4, 29)), ('Output carrier', w(57, 9)), ('6806ZZ output bearing', w(55.4, -18)), ('Encoder magnet', w(8, 0)), ('MT6816 encoder', w(4, -9)), ('Aluminium motor plate', w(8.5, -24)), ('Motor can', w(20, -28))], ssao=False)
    elif n == 23:
        f = module('hip'); I = grab(n, only=lambda i, p: f(i, p) and i['part'] in ('A01', 'A12', 'A13', 'A14', 'A15')); y = {'A15': -52, 'A14': -34, 'A13': -16, 'A12': 0, 'A01': 26}; I = [(i, p, a.copy().apply_translation([0, y[i['part']], 0])) for i, p, a in I]; d = (.75, -1, .4); s = Shot(n, I, d, persp=20, floor=False, zoom=.78)
        s.finish('Encoder assembly', [('Encoder cap', ('A15', None)), ('MT6816 sensor board', ('A14', None)), ('Diametric magnet, 6 x 2.5 mm', ('A13', None)), ('Motor plate', ('A12', None)), ('5010 motor', ('A01', None))])
    elif n == 24:
        L = ('L01', 'L02', 'L03', 'L04', 'L05', 'L11'); I = grab(n, only=lambda i, p: i['flip'] == 1 and (i['frame'] != 'base_link') and p['group'] != 'shell' and 'planet' not in i['frame'] and 'sun' not in i['frame']); d = (.45, 1, .12); d = (.25, 1, .1); s = Shot(n, I, d, floor=False, zoom=.92, alpha=lambda i, p: .16 if i['part'] in ('T01', 'T03', 'H04', 'H23') else .45 if i['part'] in ('W01', 'W02') else 1.)
        s.finish('Leg mechanism, thigh shown transparent', [(t, (c, None)) for t, c in (('Knee motor crank', 'L01'), ('Drive rod', 'L03'), ('Bell crank on the hip axis', 'L02'), ('Thigh rod', 'L04'), ('Shin lever', 'L05'), ('Knee spring', 'L11'), ('Shin', 'S01'), ('Wheel', 'W01'))], ssao=False)
    elif n == 25: dimensioned()
    elif n == 26:
        F = fk('stand', True); M, c = whole(F); c = c*1e3; s = Shot(n, grab(n), (0, 1, 0), alpha=lambda i, p: .3); w = F['left_wheel'][1]*1e3
        s.p.add_mesh(pv.Sphere(radius=7, center=c), color=ACC, lighting=False); tube(s, c, [c[0], c[1], 0]); s.p.add_mesh(pv.Sphere(radius=4, center=[w[0], 0, w[2]]), color='#2A6F97', lighting=False)
        s.finish('Centre of mass, standing', [(f'Centre of mass, {c[2]:.0f} mm above the floor', c), (f'Axle, {abs(c[0]-w[0]):.0f} mm {"behind" if w[0] < c[0] else "ahead of"} it', [w[0], 0, w[2]]), (f'Total calculated mass {M:.2f} kg', [c[0], c[1], 4])], ssao=False)
    elif n == 27:
        F = fk('stand', True); s = Shot(n, grab(n), (1, .75, .3), persp=20, alpha=lambda i, p: .35); lab = []
        for l, nm in (('left_thigh', 'left_hip_joint'), ('left_shank', 'left_knee_joint'), ('left_wheel', 'left_wheel_joint'), ('right_thigh', 'right_hip_joint'), ('right_shank', 'right_knee_joint'), ('right_wheel', 'right_wheel_joint')):
            t = F[l][1]*1e3; sg = 1 if 'left' in l else -1; a = t*[1, 0, 1]+[0, sg*62, 0]; b = a+[0, sg*78, 0]; s.p.add_mesh(pv.Arrow(start=a-[0, 0, 0] if sg > 0 else b, direction=(0, 1, 0), scale=78, shaft_radius=.025, tip_radius=.07, tip_length=.2), color=ACC, lighting=False); lab.append((nm, b))
        s.finish('Joint axes, all positive about +Y', lab, ssao=False)
    elif n == 28:
        f = module('hip'); off = dict(A15=-100, A14=-84, A13=-66, A12=-50, A01=-22, A11=22, A02=52, A07=74, A04=94, A05=94, A06=94, A10=134, A08=184, A09=214); I = [(i, p, a.copy().apply_translation([0, off[i['part']], 0])) for i, p, a in grab(n, only=lambda i, p: f(i, p) and i['part'] in off or i['frame'] == 'left_thigh' and i['part'] in ('A07', 'A08'))]; d = (1, .42, .36); s = Shot(n, I, d, persp=14, floor=False, zoom=.98)
        s.finish('Actuator assembly, exploded along its axis', [(t, (c, None)) for t, c in (('Encoder cap', 'A15'), ('Motor plate', 'A12'), ('5010 motor', 'A01'), ('Motor can', 'A11'), ('Rear carrier', 'A07'), ('Planets', 'A04'), ('Sun pinion', 'A02'), ('Ring housing', 'A10'), ('Output carrier', 'A08'), ('6806ZZ', 'A09'))])
    elif n == 29:
        d = (1, .8, .42); I = grab(n, only=lambda i, p: p['group'] != 'shell' and not shell_screw(i, p) and i['frame'] == 'base_link'); Shot(n, I, d, persp=22, floor=False).finish('Chassis without shell')
    elif n == 30: Shot(n, grab(n), (1, .72, .24), persp=26, hide_caption=True, zoom=1.1).finish()


def dimensioned():
    """Front and side view with overall and joint dimensions."""
    I = grab(25); ims = []; F = fk('stand', True)
    for d in ((1, 0, 0), (0, 1, 0)):
        s = Shot(25, I, d, size=(1000, 1350), zoom=.86); s.p.enable_ssao(radius=14, bias=.4, kernel_size=64); s.p.enable_anti_aliasing('ssaa'); s.im = Image.fromarray(s.p.screenshot(return_img=True)).convert('RGB'); s.dr = ImageDraw.Draw(s.im); f = font(28, True); v = s.v; lo, hi = v.min(0), v.max(0)
        def dim(a, b, txt, off, vert):
            a, b = s.px(a), s.px(b)
            if vert: x = off; s.dr.line([(a[0], a[1]), (x, a[1])], fill='#B9C0C5', width=1); s.dr.line([(b[0], b[1]), (x, b[1])], fill='#B9C0C5', width=1); p, q = (x, a[1]), (x, b[1])
            else: y = off; s.dr.line([(a[0], a[1]), (a[0], y)], fill='#B9C0C5', width=1); s.dr.line([(b[0], b[1]), (b[0], y)], fill='#B9C0C5', width=1); p, q = (a[0], y), (b[0], y)
            s.dr.line([p, q], fill=INK, width=3)
            for z in (p, q): s.dr.ellipse((z[0]-5, z[1]-5, z[0]+5, z[1]+5), fill=INK)
            m = ((p[0]+q[0])/2, (p[1]+q[1])/2); s.dr.text(m, txt, font=f, fill=INK, anchor='mm', stroke_width=9, stroke_fill='#F5F6F6')
        if d[0]:
            dim([0, lo[1], lo[2]], [0, hi[1], lo[2]], f'{hi[1]-lo[1]:.0f} overall', 1215, False); wy = G['wheel_y']*1e3; dim([0, -wy, 0], [0, wy, 0], f'{2*wy:.0f} track', 1150, False); dim([0, hi[1], lo[2]], [0, hi[1], hi[2]], f'{hi[2]-lo[2]:.0f}', 930, True); dim([0, lo[1], hi[2]], [0, -lo[1]*0+hi[1]*0-62.5, hi[2]], '', 60, False) if False else None
        else:
            dim([lo[0], 0, lo[2]], [hi[0], 0, lo[2]], f'{hi[0]-lo[0]:.0f}', 1215, False); w = F['left_wheel'][1]*1e3; h = F['left_thigh'][1]*1e3; k = F['left_shank'][1]*1e3
            dim(w-[RW_, 0, RW_]*np.array([0, 0, 1]), h, f'{h[2]:.0f} hip', 905, True); dim([w[0], 0, 0], [w[0], 0, 2*RW_], f'dia {2*RW_:.0f}', 90, True); dim(k, h, '150', 180, True) if False else None
        ims.append(s.im); s.p.close()
    out = Image.new('RGB', (2000, 1500), '#F8F9F9'); [out.paste(im, (1000*k, 150)) for k, im in enumerate(ims)]; dr = ImageDraw.Draw(out)
    dr.text((60, 48), 'Dimensions in mm, standing pose', font=font(44, True), fill=INK); dr.text((60, 104), 'MiniTRON-6 revision '+cfg['revision']+', rendered from CAD. Thigh and shin links are 150 mm between axes.', font=font(25), fill=SOFT); out.save(DEST/f'25_{NAMES[24]}.png'); print('25', flush=True)


RW_ = G['wheel_radius']*1e3
if __name__ == '__main__':
    for n in (map(int, sys.argv[1:]) if len(sys.argv) > 1 else range(1, 31)): render(n)
