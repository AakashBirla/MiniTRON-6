"""Fill docs/src/*.md with current results, write docs/*.md and print docs/pdf/*.pdf with headless Chrome.

{{ expression }} in a source file is evaluated with the data below, so no number is typed twice.

  python docs/build_docs.py                 all documents
  python docs/build_docs.py engineering_report --no-pdf
"""
import csv, html, io, json, re, shutil, subprocess, sys, tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import markdown
from PIL import Image
D = Path(__file__).resolve().parent; ROOT = D.parent; sys.path.insert(0, str(ROOT/'scripts'))
from common import cfg
J = lambda p: json.loads((ROOT/p).read_text()); T = lambda p: list(csv.DictReader(open(ROOT/p)))
R, LAB, DESC, BUD, PRN, LINK, TR = J('engineering/results.json'), J('validation/lab_checks.json'), J('validation/description_checks.json'), J('BOM/budget_analysis/summary.json'), J('CAD/print_summary.json'), J('validation/linkage_equivalence.json'), J('validation/tron1_comparison.json')
OFF = J('validation/offline_checks.json')
RAIL, ST, BOM, PRT = R['jump']['rail'], R['statics'], T('BOM/components.csv'), T('CAD/print_settings.csv'); NOM = RAIL['nominal: 15 A, 0.5 ohm, 14.8 V']


def table(head, rows): return '\n'.join(['| '+' | '.join(head)+' |', '|'+'---|'*len(head)]+['| '+' | '.join(str(c) for c in r)+' |' for r in rows])
def inr(x): return f'₹{x:,.0f}'
def capabilities(): return table(['Capability', 'Verdict', 'Reason', 'Basis'], R['capabilities'])
def architecture(): return table(['Layout', 'Leg inertia about the hip, g m²', 'Holding heat per leg, W', 'Compliance', 'Extra cost, ₹ (estimate)', 'Machining', 'Impact tolerance'], [[a[0], f'{1e3*a[1]:.1f}', f'{a[2]:.1f}', a[3], a[4], a[5], a[6]] for a in R['architecture']])
def ratios(): return table(['Ratio', 'Ideal jump, mm', 'Holding current, A', 'Holding heat per motor, W', 'Peak bus power, W', 'Lowest bus voltage, V'], [[r['N'], f"{r['jump']:.0f}", f"{r['hold_A']:.1f}", f"{r['hold_W']:.1f}", f"{r['P']:.0f}", f"{r['V']:.1f}"] for r in R['jump']['ratio_sweep'] if r['layout'].endswith('spring')])
def rail(): return table(['Case', 'Rise, mm', 'Takeoff, m/s', 'Wheel clearance, mm', 'Peak bus power, W', 'Lowest bus voltage, V'], [[n]+([f"{c['com_rise_mm']:.0f}", f"{c['takeoff_mps']:.2f}", f"{c['wheel_clearance_mm']:.0f}", f"{c['peak_bus_W']:.0f}", f"{c['min_bus_V']:.1f}"] if c['took_off'] else ['does not take off', '', '', '', '']) for n, c in RAIL.items()])
def targets(): return table(['Target rise, mm', 'Takeoff, m/s', 'Energy, J', 'Air time, s', 'Mean push force, N', 'Force against available', 'Design A'], [[f"{t['mm']:.0f}", f"{t['v']:.2f}", f"{t['PE']:.1f}", f"{t['flight']:.2f}", f"{t['F']:.0f}", f"{t['ratio']:.2f}", t['ok']] for t in R['jump']['targets']])
def drops(): return table(['Drop, mm', 'Contact force, N', 'Body weights', 'Knee flexion, deg', 'Result'], [[f"{d['drop_mm']:.0f}", f"{d['peak_contact_N']:.0f}", f"{d['peak_contact_bw']:.1f}", f"{d['max_knee_flex_deg']:.0f}", 'hits the knee stop' if d['bottomed'] else 'absorbed'] for d in R['jump']['drops']])
def fea():
    N = dict(T01='Thigh beam, ABS', S01='Shin, ABS', B01='Torso side plate, ABS', L05='Shin lever, 6061', L01='Knee crank, 6061', A08='Output carrier, ABS', W01='Wheel rim, ABS'); f = R['parts']['fea']
    return table(['Part', 'Stress, 99.9 percentile, MPa', 'Deflection, mm', 'Safety factor along layers', 'Safety factor across layers'], [[f'{k} {n}', f"{f[k]['printed_p999_MPa']:.1f}", f"{f[k]['printed_disp_mm']:.2f}", f"{f[k]['sf_strong']:.1f}", f"{f[k]['sf_layers']:.1f}" if n.endswith('ABS') else 'metal'] for k, n in N.items()])
def printing(): return table(['File', 'Part', 'Qty', 'Infill', 'Walls', 'Supports', 'Brim', 'Height, mm', 'Filament each, g', 'Time each, h', 'Note'], [[r['file'], r['name'], r['qty'], r['infill'], r['walls_0.45mm'], r['supports'], r['brim'], r['height_mm'], r['filament_g_with_supports'], r['time_h_estimate'], r['note']] for r in PRT])
def groups(): return table(['Group', 'Cost'], [[k, inr(v)] for k, v in BUD['by_category'].items()]+[['**Total**', f"**{inr(BUD['design_A_total'])}**"]])
def bom(): return table(['Part', 'Model', 'Qty', 'Line total', 'Basis', 'Seller'], [[r['Part'], r['SKU or specification'], r['Qty'], inr(float(r['Line INR'])), r['Basis'], f"[{r['Seller or RFQ']}]({r['Source URL']})" if r['Source URL'] else r['Seller or RFQ']] for r in BOM])
def masses(): return table(['Link', 'Mass, g'], [[k.replace('_', ' '), f'{1e3*v:.0f}'] for k, v in R['link_mass_kg'].items()]+[['**Total**', f"**{1e3*R['mass_kg']:.0f}**"]])
def power(): return table(['Mode', 'Battery power, W', 'Runtime, min'], [[m['mode'], f"{m['W']:.0f}", f"{m['minutes']:.0f}"] for m in R['energy']['modes']])


def offline(): return table(['Check', 'Covers', 'Result', 'Outcome'], [[c['name'], c['covers'], c['result'].split('|')[0].strip()[:90], 'pass' if c['passed'] else '**FAIL**'] for c in OFF['checks']])
def lab_tasks():
    t = (ROOT/'validation/lab_checks.md').read_text(); s = t[t.index('| Task | Level'):]; return s[:s.index('\n\n')]
def lab_balance():
    t = (ROOT/'validation/lab_checks.md').read_text(); s = t[t.index('| Case | Standing'):]; return s[:s.index('\n\n')]
def lab_probes():
    t = (ROOT/'validation/lab_checks.md').read_text(); s = t[t.index('| Probe | Result'):]; return s[:s.index('\n\n')]


def fill(t, extra=None):
    ns = {**globals(), **(extra or {})}
    return re.sub(r'\{\{(.+?)\}\}', lambda m: str(eval(m[1].strip(), ns)), t, flags=re.S)


CSS = """@page{size:A4;margin:17mm 16mm 18mm}*{box-sizing:border-box}body{font:10.2pt/1.5 'Noto Sans','Noto Sans Devanagari','DejaVu Sans',sans-serif;color:#20262b;margin:0}
h1{font-size:23pt;line-height:1.15;margin:0 0 4mm;letter-spacing:-.01em}h2{font-size:14.5pt;margin:9mm 0 2.5mm;break-after:avoid;border-top:1.4pt solid #20262b;padding-top:2.5mm}h3{font-size:11.5pt;margin:5mm 0 1.5mm;break-after:avoid}
p{margin:0 0 2.6mm}ul,ol{margin:0 0 3mm;padding-left:6mm}li{margin-bottom:.9mm}a{color:#1b5a8c;text-decoration:none}
table{border-collapse:collapse;width:100%;margin:1mm 0 4mm;font-size:8.5pt;line-height:1.35}th{text-align:left;background:#eceff1;font-weight:600;vertical-align:bottom}th,td{padding:1.2mm 1.6mm;border-bottom:.4pt solid #cfd5d9;vertical-align:top}tr{break-inside:avoid}thead{display:table-header-group}
img{max-width:100%;max-height:112mm;display:block;margin:2mm auto}figure{margin:3mm 0 4mm;break-inside:avoid}figcaption{font-size:8.6pt;color:#566069;text-align:center}
blockquote{margin:3mm 0 4mm;padding:2.4mm 4mm;background:#fdf1e8;border-left:2.4pt solid #c8541b;break-inside:avoid}blockquote p:last-child{margin:0}
code{font:8.8pt 'DejaVu Sans Mono',monospace;background:#f1f3f4;padding:0 .8mm}pre{background:#f1f3f4;padding:2.5mm 3mm;overflow-wrap:anywhere;white-space:pre-wrap;break-inside:avoid;margin:1mm 0 3.5mm}pre code{background:none;padding:0;font-size:8pt}
.wide table{font-size:7.4pt}.new{break-before:page}"""


def pdf(name, text, base, tmp):
    def shrink(m):
        src = m[2]; p = (base/src).resolve()
        if src.startswith('http') or not p.exists():
            assert src.startswith('http'), f'{name}: missing image {src}'; return m[0]
        out = tmp/(name+'_'+re.sub(r'\W', '_', str(p.relative_to(ROOT)))+'.jpg')
        if not out.exists(): i = Image.open(p).convert('RGBA'); b = Image.new('RGB', i.size, 'white'); b.paste(i, mask=i.split()[3]); b.thumbnail((1700, 1700)); b.save(out, quality=88)
        return f'<figure><img src="{out}"><figcaption>{html.escape(m[1])}</figcaption></figure>'
    text = re.sub(r'^(\s*)- \[ \] ', r'\1- ☐ ', text, flags=re.M)
    body = markdown.markdown(re.sub(r'!\[([^\]]*)\]\(([^)]+)\)', shrink, text), extensions=['tables', 'fenced_code', 'sane_lists', 'md_in_html']); body = re.sub(r'<p>(<figure>.*?</figure>)</p>', r'\1', body, flags=re.S)
    body = re.sub(r'href="(?!https?:|#)[^"]*"', '', body); title = re.search(r'^# (.+)$', text, re.M)[1]
    h = tmp/(name+'.html'); h.write_text(f'<!doctype html><html lang="en"><meta charset="utf-8"><title>{html.escape(title)}</title><style>{CSS}</style><body>{body}</body></html>'); out = D/'pdf'/(name+'.pdf')
    subprocess.run(['google-chrome', '--headless=new', '--disable-gpu', '--no-pdf-header-footer', f'--user-data-dir={tmp/("p_"+name)}', f'--print-to-pdf={out}', h.as_uri()], check=True, capture_output=True, timeout=100); return f'{out.relative_to(ROOT)}  {out.stat().st_size/1e6:.1f} MB'


def appendices(base):
    """Detailed electronics documents, one heading level lower, image paths made relative to electronics/."""
    out = ''
    for k, f in zip('ABCDE', ('motor_controllers/MOTOR_CONTROLLERS.md', 'power_system/POWER_SYSTEM.md', 'communication/COMMUNICATION.md', 'wiring/PINMAPS.md', 'firmware/README.md')):
        t, code = [], False
        for l in (base/f).read_text().splitlines():
            if l.startswith('```'): code = not code
            if not code and l.startswith('#'): l = f'<div class="new"></div>\n\n## Appendix {k}. {l[2:]}' if l.startswith('# ') else '#'+l
            t.append(re.sub(r'\]\((?!https?:|#)([^)]+)\)', lambda m: '](' + str(Path(f).parent/m[1]) + ')', l))
        out += '\n\n'+'\n'.join(t)
    return out


def main(a):
    want = [x for x in a if not x.startswith('-')]; docs = []
    for f in sorted((D/'src').glob('*.md')):
        if want and f.stem not in want: continue
        t = fill(f.read_text())
        if f.stem == 'README': (ROOT/f.name).write_text(t.replace('](../', '](')); continue      # lives in the project root, no PDF
        (D/f.name).write_text(t); docs.append((f.stem, t, D))
    e = ROOT/'electronics/ELECTRONICS_GUIDE.md'
    if e.exists() and (not want or 'electronics_guide' in want): docs.append(('electronics_guide', e.read_text()+appendices(e.parent), e.parent))
    print(len(docs), 'documents')
    if '--no-pdf' in a: return
    with tempfile.TemporaryDirectory() as t, ThreadPoolExecutor(3) as x:
        for r in x.map(lambda d: pdf(*d, Path(t)), docs): print(r)


if __name__ == '__main__': main(sys.argv[1:])
