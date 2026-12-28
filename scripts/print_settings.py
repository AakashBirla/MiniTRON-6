"""Print settings per part, measured on the exported STL files. Writes CAD/print_settings.csv.

Overhang area is every face steeper than 45 degrees from vertical that is not on the bed. Time and cost
are estimates: volume flow FLOW for a 0.4 mm nozzle with 0.2 mm layers in ABS, one extra minute per 3 layers.
"""
import csv, json
import numpy as np, trimesh
from common import ROOT, CAD, cfg
FLOW, LAYER, PRICE = 6.0, 0.2, 703*1.18/1000                # mm3/s, mm, INR per g (Numaker ABS incl. GST)
PARTS = {r['code']: r for r in csv.DictReader(open(CAD/'assembly/part_list.csv'))}
WHY = {'A04': 'Teeth must be round and smooth, slow outer wall 30 mm/s', 'A07': 'Flat', 'A08': 'Posts up, solid', 'A10': 'Teeth vertical, seam between two teeth, slow outer wall', 'A11': 'Open side up', 'T01': 'Load runs along the layers', 'S01': 'Load runs along the layers', 'W01': 'Hub face up, round tread seat', 'B01': 'Flat, largest side on the bed', 'B02': 'Cradle up', 'B05': 'Nose up, tree supports inside', 'B07': 'Roof down on the bed', 'B03': 'Top tray on the bed, posts up'}


def analyse(f):
    a = trimesh.load_mesh(f); n, A, c = a.face_normals, a.area_faces, a.triangles_center
    down = (n[:, 2] < -np.sin(np.radians(45)-1e-3)) & (c[:, 2] > .35); bed = A[(n[:, 2] < -.999) & (c[:, 2] < .02)].sum()
    return a, float(A[down].sum()), float(bed)


def main():
    rows, tot = [], dict(g=0, h=0)
    for f in sorted((CAD/'stl').glob('*.stl')):
        code = f.stem.rstrip('LR') if f.stem[-1] in 'LR' and f.stem[:-1] in PARTS else f.stem
        if code not in PARTS: continue
        p = PARTS[code]; a, over, bed = analyse(f); hand = f.stem != code; q = int(p['qty'])//(2 if hand else 1); g = float(p['mass_each_g']); inf = float(p['infill'] or cfg['printing']['infill'])
        sup = 'none' if over < 120 else 'small, tree' if over < 900 else 'tree supports'; w = {'none': .03, 'small, tree': .06, 'tree supports': .16}[sup]; gs = g*(1+w); h = gs/1.04e-3/FLOW/3600+a.extents[2]/LAYER/3/60
        brim = '5 mm brim' if bed < 900 or max(a.extents[:2]) > 100 else 'none'
        rows.append([f.stem, p['name'], q, *(round(float(x), 1) for x in a.extents), round(over), sup, brim, 4 if inf < 1 else 'solid', '5 top, 5 bottom', f'{inf:.0%}', 'gyroid' if inf < 1 else 'rectilinear', round(g, 1), round(gs, 1), round(h, 1), round(gs*PRICE, 1), WHY.get(code, '')]); tot['g'] += gs*q; tot['h'] += h*q
    head = 'file name qty bed_x_mm bed_y_mm height_mm overhang_mm2 supports brim walls_0.45mm skins infill pattern part_g filament_g_with_supports time_h_estimate filament_INR note'.split()
    with open(CAD/'print_settings.csv', 'w', newline='') as f: w = csv.writer(f); w.writerow(head); w.writerows(rows)
    s = dict(files=len(rows), pieces=sum(r[2] for r in rows), filament_g=round(tot['g']), machine_hours_estimate=round(tot['h']), filament_INR=round(tot['g']*PRICE)); (CAD/'print_summary.json').write_text(json.dumps(s, indent=1)+'\n'); print(s)
    for r in rows: print(*[r[i] for i in (0, 2, 3, 4, 5, 6, 7, 8, 11, 14, 15)])


if __name__ == '__main__': main()
