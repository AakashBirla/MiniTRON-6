"""Proportion check against LimX Dynamics' published WF_TRON1A meshes, both scaled to the same height.

Both robots are shown in the zero-pose leg posture of the published model (thigh and shin 30 deg off vertical).
Writes renders/comparison_tron1.png and validation/tron1_comparison.json. Reference meshes are read locally, not copied.
"""
import render as r
from render import *
import tron1_reference as T
from scipy.ndimage import binary_fill_holes


def main():
    ref, org = T.posed(); q = (radians_(30), -radians_(60), 0.)
    mine = [(p['color'], p['material'], a) for i, p, a in scene(q)]
    col = {'base': ('D9DCDE', 'abs'), 'abad': ('8A8F96', 'abs'), 'hip': ('4A4F55', 'abs'), 'knee': ('E07B2A', 'abs'), 'wheel': ('1B1C1E', 'rubber')}
    theirs = [(*next(v for k, v in col.items() if l.lower().startswith(k)), m.copy().apply_scale(1e3)) for l, m in ref.items()]
    B = lambda s: (np.min([a.bounds[0] for *_, a in s], 0), np.max([a.bounds[1] for *_, a in s], 0)); (l1, h1), (l2, h2) = B(theirs), B(mine); k = (h2-l2)[2]/(h1-l1)[2]
    for *_, a in theirs: a.apply_translation(-np.r_[(l1+h1)[:2]/2, l1[2]]); a.apply_scale(k)
    for *_, a in mine: a.apply_translation(-np.r_[(l2+h2)[:2]/2, l2[2]])
    fake = lambda s: [({'part': c, 'frame': '', 'flip': 1}, dict(color=c, material=m), a) for c, m, a in s]
    tiles = {}; masks = {}
    for nm, s in (('TRON 1', theirs), ('MiniTRON-6', mine)):
        for v, d in (('front', (1, 0, 0)), ('side', (0, 1, 0)), ('iso', (1, .85, .42))):
            sh = Shot(1, fake(s), d, persp=22 if v == 'iso' else 0, size=(640, 900), zoom=1.05); half = 300.
            if v != 'iso': sh.p.camera.focal_point = (0, 0, 226); sh.p.camera.position = tuple(np.array([0, 0, 226.])+np.array(d)*3000); sh.p.camera.parallel_scale = half
            sh.p.reset_camera_clipping_range(); sh.p.enable_anti_aliasing('ssaa'); tiles[nm, v] = Image.fromarray(sh.p.screenshot(return_img=True)).convert('RGB'); sh.p.close()
            if v != 'iso':
                p = pv.Plotter(off_screen=True, window_size=(640, 900), lighting='none'); p.set_background('white')
                for *_, a in s: p.add_mesh(pv.wrap(a), color='black', lighting=False)
                p.enable_parallel_projection(); p.camera_position = [tuple(np.array([0, 0, 226.])+np.array(d)*3000), (0, 0, 226), (0, 0, 1)]; p.camera.parallel_scale = half; p.reset_camera_clipping_range(); masks[nm, v] = binary_fill_holes(np.asarray(p.screenshot(return_img=True))[..., 0] < 128); p.close()
    def dims(s, wheel, hipz, body):
        lo, hi = B(s); H = hi[2]-lo[2]; return dict(width_over_height=float((hi-lo)[1]/H), length_over_height=float((hi-lo)[0]/H), wheel_dia_over_height=wheel/H, hip_height_over_height=hipz/H)
    tw = ref['wheel_L_Link'].extents[2]*1e3; hip = (org['hip_L_Link'][2]*1e3-l1[2]); F = fk(list(q), True)
    a = dims(theirs, tw*k, hip*k, ref['base_Link'].extents[1]*1e3*k); b = dims(mine, 2*RW_, F['left_thigh'][1][2]*1e3, 125.); iou = {}
    for v in ('front', 'side'):
        m, n = masks['TRON 1', v], masks['MiniTRON-6', v]; best = max(((m & np.roll(n, dx, 1)).sum()/(m | np.roll(n, dx, 1)).sum(), dx) for dx in range(-40, 41, 2)); iou[v] = float(best[0]); masks['MiniTRON-6', v] = np.roll(n, best[1], 1)
    out = dict(reference='LimX Dynamics WF_TRON1A, Apache-2.0', scale_applied=float(k), tron1=a, minitron6=b, silhouette_iou=iou); dump(ROOT/'validation/tron1_comparison.json', out)
    im = Image.new('RGB', (2560, 2060), '#F8F9F9'); dr = ImageDraw.Draw(im); dr.text((60, 44), 'Proportions against TRON 1', font=font(48, True), fill=INK)
    dr.text((60, 106), f"LimX published wheeled model scaled to {k:.2f}, same leg posture. TRON 1 geometry by LimX Dynamics (Apache-2.0), colours are ours.", font=font(27), fill=SOFT)
    for row, nm in enumerate(('TRON 1', 'MiniTRON-6')):
        for c, v in enumerate(('front', 'side', 'iso')): im.paste(tiles[nm, v], (640*c, 180+930*row))
        dr.text((60, 200+930*row), nm, font=font(36, True), fill=ACC if row else INK)
    for c, v in enumerate(('front', 'side')):
        m, n = masks['TRON 1', v], masks['MiniTRON-6', v]; t = np.full((*m.shape, 3), 248, np.uint8); t[m & ~n] = (150, 158, 165); t[n & ~m] = (224, 140, 92); t[m & n] = (70, 78, 85); im.paste(Image.fromarray(t).resize((576, 810)), (1950, 200+930*c)); dr.text((1950, 200+930*c), f'{v.capitalize()} outline overlap {100*iou[v]:.0f}%', font=font(30, True), fill=INK)
        dr.text((1950, 240+930*c), 'grey: only TRON 1, orange: only MiniTRON-6', font=font(23), fill=SOFT)
    im.save(DEST/'comparison_tron1.png'); print(json.dumps(out, indent=1))


def radians_(d): return float(np.radians(d))


if __name__ == '__main__': main()
