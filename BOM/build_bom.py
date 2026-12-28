"""Build MiniTRON_BOM.xlsx, suppliers.csv and budget_analysis/ from components.csv and alternatives.csv."""
import csv, json
from decimal import Decimal, ROUND_HALF_UP
from pathlib import Path
import xlsxwriter as xw
HERE = Path(__file__).resolve().parent; ROOT = HERE.parent; cfg = json.loads((ROOT/'design.json').read_text()); LIMIT, TARGET = 50000, 45000


def read(n): 
    with open(HERE/n) as f: return list(csv.DictReader(f))
def cost(r): return float((Decimal(r['Qty'])*Decimal(r['Unit INR'])*(1+Decimal(r['Tax add']))).quantize(Decimal('.01'), rounding=ROUND_HALF_UP))


C, ALT = read('components.csv'), read('alternatives.csv'); total = sum(map(cost, C)); allow = sum(cost(r) for r in C if r['Basis'] == 'Allowance'); cats = list(dict.fromkeys(r['Category'] for r in C)); n = len(C)+1
qty = {r['code']: int(r['qty']) for r in csv.DictReader(open(ROOT/'CAD/assembly/part_list.csv'))}
NEED = {'BLDC 5010 360KV': 'A01', 'Rotor encoder': 'A14', 'Diametric magnets': 'A13', 'Leg motor driver': 'E01', 'Wheel motor driver, dual': 'E02', 'CAN transceiver': 'E05', 'Planet bearing 623ZZ': 'A05', 'Rod bearing 624ZZ': 'L06', 'Knee bearing 608ZZ': 'L09', 'Bell crank bearing 6805ZZ': 'L08', 'Planet dowels': 'A06', 'Rotor pinion A02': 'A02', 'Knee springs L11': 'L11', 'Heat-set inserts': 'H10', 'M3 x 35 socket screws': 'H02'}
for p, c in NEED.items(): assert int(next(r for r in C if r['Part'] == p)['Qty']) >= qty[c], (p, 'quantity below CAD', qty[c])

STAGE = [  # stage, what, price INR, basis, effect
 ('Save', 'Swap the shunts yourself (hot air)', -600, 'Allowance removed', 'No change if the rework passes the bench test'),
 ('Save', 'POM or printed bush instead of the 6805ZZ', -400, 'Allowance removed', 'The joint only swings, slightly more friction'),
 ('Save', 'Use a 4S charger you already have', -2799, 'Listed price', 'Must have a balance port'),
 ('Upgrade 1', 'Machined POM or nylon planets, 18 pcs', 2700, 'Allowance, INR 150 each', 'Longer gear life, first thing to upgrade'),
 ('Upgrade 2', 'Two MKS ODrive V3.6 for the legs instead of four Mega', round(2*7988.6-4*2714, 2), 'Listed price, 10 in stock', 'No shunt rework, needs new card plates and firmware'),
 ('Upgrade 3', 'Gear set 7:1 and 20 A after a measured winding resistance', 3600, 'Allowance, pinions and planets again', 'Calculated rail jump rises to roughly 80 to 95 mm, slower legs'),
 ('Upgrade 4', 'One spare motor, pinion and leg driver', round(1499+500+2714, 2), 'Listed prices and one allowance', 'Avoids weeks of waiting after a failure')]


def main():
    out = HERE/'budget_analysis'; out.mkdir(exist_ok=True)
    with open(HERE/'suppliers.csv', 'w', newline='') as f:
        w = csv.writer(f); w.writerow(['Supplier', 'Lines', 'Order value INR', 'Parts', 'First URL', 'Checked'])
        for s in dict.fromkeys(r['Seller or RFQ'] for r in C): L = [r for r in C if r['Seller or RFQ'] == s]; w.writerow([s, len(L), f'{sum(map(cost, L)):.2f}', '; '.join(r['Part'] for r in L), next((r['Source URL'] for r in L if r['Source URL']), 'no listing'), L[0]['Review date']])
    ak = next(a for a in ALT if a['Role'] == 'B leg drive'); bleg = cost(ak); blo, bhi = bleg+43000, bleg+110000
    (out/'summary.json').write_text(json.dumps(dict(design_A_total=round(total, 2), allowances=round(allow, 2), verified_listing_share=round(1-allow/total, 3), plus20_on_allowances=round(total+.2*allow, 2), original_limit=LIMIT, original_target=TARGET, over_limit=round(total-LIMIT, 2), by_category={c: round(sum(cost(r) for r in C if r['Category'] == c), 2) for c in cats}, design_B_low=round(blo), design_B_high=round(bhi)), indent=1)+'\n')
    wb = xw.Workbook(HERE/'MiniTRON_BOM.xlsx'); wb.set_properties({'title': 'MiniTRON-6 bill of materials', 'author': 'MiniTRON-6'}); ink, acc, pale, inp = '#20262B', '#B8481A', '#F1F3F4', '#1F4E9E'
    F = lambda **k: wb.add_format({'font_name': 'Calibri', 'font_size': 11, 'font_color': ink, 'valign': 'vcenter', **k}); rs = '[$₹-4009] #,##0.00;[Red]-[$₹-4009] #,##0.00'; T = F(font_size=17, bold=True); note = F(font_color='#5B656C', text_wrap=True, valign='top'); hd = F(bold=True, font_color='white', bg_color=ink, text_wrap=True, border=1, border_color='#FFFFFF')
    txt, wr, cur, big, pc = F(), F(text_wrap=True), F(num_format=rs), F(num_format=rs, bold=True, font_size=12), F(num_format='0%'); edit, editm, editp = F(font_color=inp), F(font_color=inp, num_format=rs), F(font_color=inp, num_format='0%'); link = F(font_color='#1155CC', underline=1); soft = F(text_wrap=True, bg_color='#FFF3EA'); lab = F(bold=True)
    D, S, O, L, U = (wb.add_worksheet(x) for x in ('Dashboard', 'Components', 'Options', 'Alternatives', 'Suppliers'))
    for sh in (D, S, O, L, U): sh.hide_gridlines(2); sh.set_landscape(); sh.set_paper(9); sh.fit_to_pages(1, 0); sh.set_footer('&LMiniTRON-6 '+cfg['revision']+'&RPage &P of &N')
    # components
    heads = ['Category', 'Part', 'Model or specification', 'Qty', 'Unit price', 'GST to add', 'Line total', 'Price basis', 'Stock text', 'Seller', 'Link', 'Maker', 'Notes on fit and risk', 'Alternative', 'Alternative link', 'Checked']; keys = list(C[0]); S.write_row(0, 0, heads, hd); S.freeze_panes(1, 2); S.autofilter(0, 0, len(C), len(heads)-1); S.set_row(0, 32)
    for j, w in enumerate((19, 27, 34, 7, 12, 9, 13, 14, 20, 22, 8, 16, 62, 30, 11, 12)): S.set_column(j, j, w)
    for i, r in enumerate(C, 1):
        S.set_row(i, 15*max(1, -(-len(r['Fit and risk'])//62), -(-len(r['SKU or specification'])//34))+4)
        for j, k in enumerate(keys):
            v = r[k]
            if k == 'Qty': S.write_number(i, j, float(v), edit)
            elif k == 'Unit INR': S.write_number(i, j, float(v), editm)
            elif k == 'Tax add': S.write_number(i, j, float(v), editp)
            elif k == 'Line INR': S.write_formula(i, j, f'=ROUND(D{i+1}*E{i+1}*(1+F{i+1}),2)', cur, cost(r))
            elif v.startswith('http'): S.write_url(i, j, v, link, 'open')
            else: S.write_string(i, j, v, soft if v == 'Allowance' else wr)
    S.write(len(C)+2, 5, 'Total', lab); S.write_formula(len(C)+2, 6, f'=SUM(G2:G{n})', big, total); S.data_validation(f'D2:D{n}', dict(validate='decimal', criteria='>=', value=0)); S.data_validation(f'E2:E{n}', dict(validate='decimal', criteria='>=', value=0))
    # options
    O.set_column(0, 0, 13); O.set_column(1, 1, 58); O.set_column(2, 2, 15); O.set_column(3, 3, 38); O.set_column(4, 4, 62); O.set_column(5, 5, 9); O.write(0, 0, 'Savings and upgrades', T); O.write(1, 0, 'Set Use to 1 to see the effect on the Dashboard. Prices marked allowance are engineering estimates, not quotes.', F(font_color='#5B656C')); O.write_row(3, 0, ['Type', 'Change', 'Cost change', 'Basis', 'Effect', 'Use'], hd)
    for i, r in enumerate(STAGE, 4): O.write(i, 0, r[0], txt); O.write(i, 1, r[1], wr); O.write_number(i, 2, r[2], editm); O.write(i, 3, r[3], wr); O.write(i, 4, r[4], wr); O.write_number(i, 5, 0, edit)
    O.data_validation(4, 5, 3+len(STAGE), 5, dict(validate='list', source=[0, 1])); e = 4+len(STAGE)
    O.write(e+1, 0, 'Design B, full dynamic range (150 to 200 mm jumps, flips)', F(bold=True, font_size=13)); O.write_row(e+2, 0, ['Type', 'Item', 'Cost', 'Basis', 'Comment', ''], hd)
    O.write_row(e+3, 0, ['Leg drives', ak['Item']+', four pieces incl. 18 percent GST']); O.write_formula(e+3, 2, f"=Alternatives!H{ALT.index(ak)+2}", cur, bleg); O.write(e+3, 3, 'Listed at '+ak['Seller']+', '+ak['Availability'], wr); O.write(e+3, 4, ak['Conditions'], wr)
    O.write_row(e+4, 0, ['Everything else', 'Wheel drives, 6S power, metal structure, control, low case']); O.write_number(e+4, 2, 43000, editm); O.write(e+4, 3, 'Estimate', wr); O.write(e+4, 4, 'A new mechanical design around 1.5 to 2 times the mass of Design A. Not part of this CAD.', wr)
    O.write_row(e+5, 0, ['Everything else', 'The same, high case']); O.write_number(e+5, 2, 110000, editm); O.write(e+5, 3, 'Estimate', wr); O.write(e+5, 4, 'Includes spares, an onboard computer and quotes that come in high.', wr)
    O.write(e+6, 1, 'Design B, low', lab); O.write_formula(e+6, 2, f'=C{e+4}+C{e+5}', big, blo); O.write(e+7, 1, 'Design B, high', lab); O.write_formula(e+7, 2, f'=C{e+4}+C{e+6}', big, bhi)
    # alternatives, suppliers
    ah = ['Role', 'Seller', 'Item', 'Qty', 'Unit price', 'GST to add', 'Stock text', 'Line total', 'Conditions', 'Link', 'Checked']; L.write_row(0, 0, ah, hd); L.freeze_panes(1, 1)
    for j, w in enumerate((24, 20, 34, 7, 13, 10, 20, 14, 70, 8, 12)): L.set_column(j, j, w)
    for i, r in enumerate(ALT, 1):
        L.set_row(i, 15*max(1, -(-len(r['Conditions'])//70))+4); L.write(i, 0, r['Role'], wr); L.write(i, 1, r['Seller'], wr); L.write(i, 2, r['Item'], wr); L.write_number(i, 3, float(r['Qty']), edit); L.write_number(i, 4, float(r['Unit INR']), editm); L.write_number(i, 5, float(r['Tax add']), editp); L.write(i, 6, r['Availability'], wr); L.write_formula(i, 7, f'=ROUND(D{i+1}*E{i+1}*(1+F{i+1}),2)', cur, cost(r)); L.write(i, 8, r['Conditions'], wr); L.write_url(i, 9, r['URL'], link, 'open'); L.write(i, 10, r['Checked'], txt)
    sup = read('suppliers.csv'); U.write_row(0, 0, list(sup[0]), hd); U.freeze_panes(1, 1)
    for j, w in enumerate((32, 7, 17, 90, 9, 12)): U.set_column(j, j, w)
    for i, r in enumerate(sup, 1): U.write(i, 0, r['Supplier'], txt); U.write_number(i, 1, int(r['Lines']), txt); U.write_formula(i, 2, f'=SUMIF(Components!J$2:J${n},A{i+1},Components!G$2:G${n})', cur, float(r['Order value INR'])); U.write(i, 3, r['Parts'], wr); U.write_url(i, 4, r['First URL'], link, 'open') if r['First URL'].startswith('http') else U.write(i, 4, 'none', txt); U.write(i, 5, r['Checked'], txt); U.set_row(i, 15*max(1, -(-len(r['Parts'])//90))+4)
    # dashboard
    D.set_column(0, 0, 40); D.set_column(1, 1, 18); D.set_column(2, 2, 74); D.write(0, 0, 'MiniTRON-6 cost', T); D.merge_range('A2:C2', 'Prices were read on 28 December 2026. Nothing has been ordered. Check stock, GST and fit again before you pay.', note); D.write_row(3, 0, ['Item', 'INR', 'What it means'], hd)
    k = f'G2:G{n}'; opt = f'SUMPRODUCT(Options!C5:C{4+len(STAGE)},Options!F5:F{4+len(STAGE)})'
    R = [('Design A total', f'=SUM(Components!{k})', total, 'Everything needed to build one robot, with charger and shipping. Printer, PC and tools (bench supply, multimeter, soldering or hot-air station) are not included.'), ('With selected options', f'=B5+{opt}', total, 'Changes when you set Use on the Options sheet.'), ('Items that still need a quote', f'=SUMIF(Components!H2:H{n},"Allowance",Components!{k})', allow, 'Engineering allowances: pinions, aluminium plates, springs, local hardware.'),
         ('Total if those quotes come 20 percent higher', '=B5+0.2*B7', total+.2*allow, 'A sensible amount to keep ready.'), ('Original limit', LIMIT, LIMIT, 'The first brief said INR 50,000 with a 45,000 target. The limit was later relaxed.'), ('Above the original limit', '=B5-B9', total-LIMIT, 'Positive means Design A costs more than the first brief allowed.')]
    for i, (a, b, v, t) in enumerate(R, 4): D.write(i, 0, a, lab if i == 4 else txt); D.write_formula(i, 1, b, big if i == 4 else cur, v) if isinstance(b, str) else D.write_number(i, 1, b, editm); D.write(i, 2, t, wr)
    D.write_row(11, 0, ['Cost by group', 'INR', ''], hd)
    for i, c in enumerate(cats, 12): D.write(i, 0, c, txt); D.write_formula(i, 1, f'=SUMIF(Components!A$2:A${n},A{i+1},Components!G$2:G${n})', cur, sum(cost(r) for r in C if r['Category'] == c))
    ch = wb.add_chart({'type': 'bar'}); z = 12+len(cats); ch.add_series({'categories': ['Dashboard', 12, 0, z-1, 0], 'values': ['Dashboard', 12, 1, z-1, 1], 'fill': {'color': acc}, 'gap': 60, 'data_labels': {'value': True, 'num_format': '#,##0'}}); ch.set_legend({'none': True}); ch.set_y_axis({'reverse': True, 'line': {'none': True}}); ch.set_x_axis({'visible': False, 'major_gridlines': {'visible': False}}); ch.set_title({'name': 'Cost by group, INR', 'name_font': {'size': 12}}); ch.set_size({'width': 520, 'height': 270}); ch.set_chartarea({'border': {'none': True}}); D.insert_chart(11, 2, ch, {'x_offset': 8, 'y_offset': 24})
    D.write(z+8, 0, 'Buy in this order', F(bold=True, font_size=13))
    for i, t in enumerate(('One motor, one Mega board, one encoder, 1 mOhm shunts, one pinion, bearings for one module: about INR 7,500.', 'Bench test: 15 A for 0.3 s, 4 A for 20 minutes, measured winding resistance and torque constant.', 'Only if it passes: remaining motors, boards, plates and bearings.', 'Battery, charger and power board after the first actuator works on a current-limited supply.')): D.merge_range(z+9+i, 0, z+9+i, 2, f'{i+1}.  {t}', wr)
    wb.close(); print(f'{len(C)} lines, INR {total:,.2f}, of which allowances {allow:,.2f}; design B {blo:,.0f} to {bhi:,.0f}')


if __name__ == '__main__': main()
