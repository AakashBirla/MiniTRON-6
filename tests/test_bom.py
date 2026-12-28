"""Bill of materials: arithmetic, formulas, quantities against CAD, links."""
import csv, json, sys
from decimal import Decimal, ROUND_HALF_UP
from urllib.parse import urlparse
import openpyxl
from common import ROOT
sys.path.insert(0, str(ROOT/'BOM')); import build_bom as b
C = list(csv.DictReader(open(ROOT/'BOM/components.csv')))


def test_line_totals():
    for r in C: assert Decimal(r['Line INR']) == (Decimal(r['Qty'])*Decimal(r['Unit INR'])*(1+Decimal(r['Tax add']))).quantize(Decimal('.01'), rounding=ROUND_HALF_UP), r['Part']


def test_summary_and_workbook_total():
    t = sum(Decimal(r['Line INR']) for r in C); s = json.loads((ROOT/'BOM/budget_analysis/summary.json').read_text()); assert abs(Decimal(str(s['design_A_total']))-t) < Decimal('.01')
    f = openpyxl.load_workbook(ROOT/'BOM/MiniTRON_BOM.xlsx'); v = openpyxl.load_workbook(ROOT/'BOM/MiniTRON_BOM.xlsx', data_only=True); assert f['Dashboard']['B5'].value.startswith('=SUM(') and abs(v['Dashboard']['B5'].value-float(t)) < .01


def test_quantities_cover_cad():
    q = {r['code']: int(r['qty']) for r in csv.DictReader(open(ROOT/'CAD/assembly/part_list.csv'))}
    for p, c in b.NEED.items(): assert int(next(r for r in C if r['Part'] == p)['Qty']) >= q[c], p


def test_links_and_price_basis():
    """A priced listing needs a link. A line without a link must be marked as an allowance."""
    for r in C:
        u = r['Source URL']; assert (u and urlparse(u).scheme == 'https' and urlparse(u).netloc) or r['Basis'] == 'Allowance', r['Part']


def test_six_motors():
    assert next(r for r in C if r['Part'] == 'BLDC 5010 360KV')['Qty'] == '6'
