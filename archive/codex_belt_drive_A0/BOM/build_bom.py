"""Regenerate the workbook from the dated CSVs using Python 3.10+ and XlsxWriter."""
import csv, json
from pathlib import Path
from decimal import Decimal, ROUND_HALF_UP
import xlsxwriter as xw
here=Path(__file__).resolve().parent
model=json.loads((here.parent/'design.json').read_text())
assert (model['motor']['kv'], model['transmission']['pin'],model['transmission']['leg_belt_mm'],model['transmission']['wheel_belt_mm'],model['battery']['capacity_Ah'])==(360,16,180,200,1.5), 'Re-source hardware before updating this revision.'
def read(file):
    with (here/f'{file}.csv').open() as f:
        head,*rows=csv.reader(f)
    return head,rows
def cost(r):
    return float((Decimal(r[3])*Decimal(r[4])*(1+Decimal(r[5]))).quantize(Decimal('.01'),rounding=ROUND_HALF_UP))
cols,rows=read('components')
ac,alts=read('alternatives')
for r in rows:
    assert abs(cost(r)-float(r[6]))<.001, f'Stale extended price in {r[1]}'
assert next(int(r[3]) for r in rows if 'BLDC 5010' in r[1])==6
total=round(sum(map(cost,rows)),2)
estimate=sum(cost(r) for r in rows if r[7]=='Allowance')
group=list(dict.fromkeys(r[0] for r in rows))
n=len(rows)+1
wb=xw.Workbook(here/'MiniTRON_BOM.xlsx')
wb.set_properties({'title':'MiniTRON-6 · procurement envelope','author':'MiniTRON-6'})
navy='#11273F';teal='#007770';red='#A63821';pale='#E8F1F5'
def fmt(**kw):
    return wb.add_format(dict({'font_name':'Calibri','font_size':11,'font_color':navy,'valign':'vcenter'},**kw))
title=fmt(bg_color=navy,font_color='white',bold=True,font_size=17,indent=1)
hdr=fmt(bg_color=teal,font_color='white',bold=True,text_wrap=True,indent=1)
small=fmt(text_wrap=True,indent=1,bg_color=pale)
warn=fmt(text_wrap=True,indent=1,font_color=red,bold=True,bg_color='#FFEBE5')
money='"₹" #,##0.00;[Red]("₹" #,##0.00);"-"'
big=fmt(font_size=13,bold=True,num_format=money,font_color=teal,bg_color='#D8F4F0',indent=1)
bad=fmt(font_color=red,bg_color='#FFEBE5',bold=True)
dim=fmt(font_color='#1462AA',underline=True,text_wrap=True,indent=1)
dash,items,alt=[wb.add_worksheet(s) for s in ('Dashboard','Components','Alternatives')]
for sh in (dash,items,alt):
    sh.hide_gridlines(2);sh.set_landscape();sh.fit_to_pages(1,0)
    sh.set_footer('&LMiniTRON-6 / A0  ·  Planning only&R&P of &N')
for sh,head,rr,widths in [(items,cols,rows,[17,24,25,8,15,10,16,15,20,20,13,22,55,20,13,15]),(alt,ac+['Line INR'],alts,[25,23,30,8,15,10,22,51,14,16,18])]:
    sh.set_zoom(85);sh.freeze_panes(1,2);sh.repeat_rows(0)
    sh.set_row(0,34);sh.write_row(0,0,head,hdr);sh.autofilter(0,0,len(rr),len(head)-1)
    for j,width in enumerate(widths):sh.set_column(j,j,width)
    for i,r in enumerate(rr,1):
        idx=i+1;sh.set_row(i,65)
        for j,val in enumerate(r):
            color=('#F1F6F9' if i%2 else 'white')
            if j in (3,4,5):
                sh.write_number(i,j,float(val),fmt(num_format={3:'0',4:money,5:'0%'}[j],font_color='#1259A2',bg_color='#E5F1FF',indent=1))
            elif val.startswith('http'): sh.write_url(i,j,val,dim,'Open ↗')
            elif j==6 and sh==items:continue
            else:
                alert=val in ['Allowance','Category','Backorder','Tax unclear','Out of stock','Conflicting stock text','RFQ only']
                sh.write(i,j,val,warn if alert else fmt(indent=1,text_wrap=True,bg_color=color))
        sh.write_formula(i,6 if sh==items else 10,f'=ROUND(D{idx}*E{idx}*(1+F{idx}),2)',fmt(num_format=money,bold=True,bg_color='#DCF0EB',indent=1),cost(r))
    for col,typ,mx in [('D','integer',10000),('E','decimal',1000000),('F','decimal',1)]:
        sh.data_validation(f'{col}2:{col}{len(rr)+1}',dict(validate=typ,criteria='between',minimum=0,maximum=mx))
    sh.set_tab_color(teal)
dash.set_tab_color(navy);dash.set_zoom(95);dash.set_column('A:A',25);dash.set_column('B:B',20);dash.set_column('C:H',12)
dash.merge_range('A1:H1',f'MiniTRON-6   /   {model["revision"]}     •     India hardware budget',title);dash.set_row(0,40)
dash.merge_range('A2:H2','28 Dec 2026   /   PLANNING ONLY    •    Confirm all quotes, tax, quantity, acceptable substitutes and fit before ordering.',warn);dash.set_row(1,32)
def line(i,name,expr,val,note):
    dash.write(f'A{i}',name,small);dash.set_row(i-1,29)
    if expr:dash.write_formula(f'B{i}',expr,big,val)
    else:dash.write_number(f'B{i}',val,fmt(num_format=money,bold=True,bg_color='#E5F1FF',font_color='#1259A2'))
    dash.merge_range(f'C{i}:H{i}',note,small)
line(4,'Hard ceiling','',50000,'Includes hardware, machining, shipping and provisional tax. Excludes existing printer and PC.')
line(5,'Desired spend','',45000,'Change blue values in Components if quantity, inclusive unit price or added tax changes.')
line(6,'A  /  planned',f'=SUM(Components!G2:G{n})',total,'All six BLDC axes, one kilogram of ABS+, safety panel and assembly allowances.')
line(7,'Spare to ceiling','=B4-B6',50000-total,'Stop if negative. This balance cannot guarantee cover for unpriced items.')
line(8,'Margin to target','=B5-B6',45000-total,'If negative, the preferred ₹5,000 buffer is not preserved.')
line(9,'Allowances inside A',f'=SUMIF(Components!H2:H{n},"Allowance",Components!G2:G{n})',estimate,'Unquoted engineering allowances. Product prices elsewhere may also change.')
line(10,'20% RFQ overrun','=B6+0.20*B9',total+.2*estimate,'Illustrative total if every unquoted allowance rises 20%.')
dash.conditional_format('B7:B8',{'type':'cell','criteria':'<','value':0,'format':bad})
for i in [6,10]:dash.conditional_format('B'+str(i),{'type':'cell','criteria':'>','value':'$B$4','format':bad})
dash.merge_range('A12:B12','A   /   Cost by workstream',hdr)
for i,g in enumerate(group,13):
    dash.set_row(i-1,24);dash.write(f'A{i}',g,small)
    dash.write_formula(f'B{i}',f'=SUMIF(Components!A2:A{n},A{i},Components!G2:G{n})',big,sum(cost(r) for r in rows if r[0]==g))
chart=wb.add_chart({'type':'bar'})
chart.add_series({'categories':'=Dashboard!$A$13:$A$19','values':'=Dashboard!$B$13:$B$19','fill':{'color':teal},'border':{'none':True}})
chart.set_legend({'none':True});chart.set_size({'width':515,'height':240});chart.set_x_axis({'num_format':'0,"k"','min':0});chart.set_chartarea({'border':{'none':True}});dash.insert_chart('C12',chart)
dash.merge_range('A21:H21','B   /   Research alternative with four integrated leg drives and two independent BLDC wheels',hdr);dash.set_row(20,25)
line(22,'Leg drives alone','=Alternatives!K10',cost(alts[-1]),'AK80-9 V3.0 candidate. Confirm stock, exact revision, drive inclusion and GST.')
line(23,'B  /  low scenario','=B22+43000',cost(alts[-1])+43000,'Add ₹43,000 for wheel drives, separate power rails, structure, controls and protection.')
line(24,'B  /  high scenario','=B22+110000',cost(alts[-1])+110000,'₹110,000 add-on scenario. Redesign and qualification are necessary. No full-flip guarantee.')
dash.merge_range('A26:H26','Basis  /  Incl. GST = displayed inclusive amount. Category = indirect price. Price + GST and Tax unclear add an 18% allowance. Allowance = gross unverified cost. Links open retailer pages or quoting services. Alternatives do not change A.',small)
dash.set_row(25,43);dash.fit_to_pages(1,1)
wb.close()
print(f'{len(rows)} lines, INR {total:.2f}, allowances {estimate:.2f}, headroom {50000-total:.2f}')
