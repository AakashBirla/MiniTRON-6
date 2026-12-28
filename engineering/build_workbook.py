"""Write engineering/MiniTRON_calculations.xlsx. Every number is an input from design.json or CAD, or a live formula.

The cached results come from evaluating the same formulas in Python, so viewers that do not recalculate show
correct values. tests/test_engineering.py compares them with engineering/model.py.
"""
import json, math, re
import xlsxwriter as xw
from xlsxwriter.utility import xl_rowcol_to_cell as rc
from model import cfg, G, GB, MOT, DRV, BAT, SPR, LINKS, MASS, ROOT, pins, com, inertia
R = json.loads((ROOT/'engineering/results.json').read_text()); OUT = ROOT/'engineering/MiniTRON_calculations.xlsx'
V = {}                      # name or Sheet!cell -> value
FN = dict(SIN=math.sin, COS=math.cos, SQRT=math.sqrt, ATAN2=lambda x, y: math.atan2(y, x), ACOS=math.acos, ASIN=math.asin, ATAN=math.atan, TAN=math.tan, LN=math.log, PI=lambda: math.pi, DEGREES=math.degrees, RADIANS=math.radians, MAX=max, MIN=min, ABS=abs, IF=lambda c, a, b: a if c else b, MOD=lambda a, b: a % b)


class Sheet:
    def __init__(s, wb, name, title, note, widths):
        s.wb, s.name, s.ws, s.r = wb, name, wb.add_worksheet(name), 0; s.ws.hide_gridlines(2); s.ws.set_landscape(); s.ws.set_paper(9); s.ws.fit_to_pages(1, 0)
        for j, w in enumerate(widths): s.ws.set_column(j, j, w)
        s.ws.write(0, 0, title, F['title']); s.ws.write(1, 0, note, F['note']); s.r = 3

    def head(s, *t): s.ws.write_row(s.r, 0, t, F['head']); s.r += 1
    def gap(s, t=None): s.r += 1; t and s.ws.write(s.r, 0, t, F['sub']); s.r += bool(t)

    def put(s, r, c, x, fmt='0.0000'):
        cell = rc(r, c); f = F['num:'+fmt]
        if isinstance(x, str) and x.startswith('='):
            v = evaluate(x, s.name); s.ws.write_formula(r, c, x, f, v); V[f'{s.name}!{cell}'] = v
        elif isinstance(x, (int, float)): s.ws.write_number(r, c, x, F['in:'+fmt]); V[f'{s.name}!{cell}'] = x
        else: s.ws.write_string(r, c, x or '', F['text'])

    def row(s, label, x, unit='', basis='', name=None, fmt='0.0000'):
        s.ws.write_string(s.r, 0, label, F['text']); s.put(s.r, 1, x, fmt); s.ws.write_string(s.r, 2, unit, F['text']); s.ws.write_string(s.r, 3, basis, F['text'])
        if name: s.wb.define_name(name, f"='{s.name}'!${'B'}${s.r+1}"); V[name] = V[f'{s.name}!{rc(s.r, 1)}']
        s.r += 1


def evaluate(x, sheet):
    e = x[1:].replace('^', '**').replace('<>', '!='); e = re.sub(r'"([^"]*)"', lambda m: repr(m[1]), e); e = re.sub(r'(?<![<>!=])=(?!=)', '==', e)
    e = re.sub(r"\$?([A-Z])\$?(\d+)\b(?!\()", lambda m: f"_c('{m[1]}{m[2]}')", e)
    return eval(e, {'__builtins__': {}}, {**FN, **{k: v for k, v in V.items() if '!' not in k}, '_c': lambda a: V[f'{sheet}!{a}']})


wb = xw.Workbook(OUT); wb.set_properties({'title': 'MiniTRON-6 calculations'}); base = {'font_name': 'Calibri', 'font_size': 11, 'font_color': '#20262B', 'valign': 'top'}
F = dict(title=wb.add_format({**base, 'bold': True, 'font_size': 16}), note=wb.add_format({**base, 'font_color': '#5B656C'}), head=wb.add_format({**base, 'bold': True, 'font_color': 'white', 'bg_color': '#20262B', 'text_wrap': True}), sub=wb.add_format({**base, 'bold': True, 'font_size': 13}), text=wb.add_format({**base, 'text_wrap': True}))
for f in ('0', '0.0', '0.00', '0.000', '0.0000', '0.00E+00', '0%', '0.0%'): F['num:'+f] = wb.add_format({**base, 'num_format': f}); F['in:'+f] = wb.add_format({**base, 'num_format': f, 'font_color': '#1F4E9E', 'bg_color': '#EEF3FB'})
MV, CAD_, EST, DES, UNV = 'Vendor data', 'Calculated from CAD', 'Estimate', 'Design choice', 'Unverified until bench test'

I = Sheet(wb, 'Inputs', 'Inputs', 'Blue cells are inputs. Change one and every sheet follows. design.json stays the source for CAD and simulation.', (44, 14, 12, 60)); I.head('Quantity', 'Value', 'Unit', 'Basis')
for a in (('Thigh length', G['thigh'], 'm', DES, 'thigh'), ('Shank length', G['shank'], 'm', DES, 'shank'), ('Wheel radius', G['wheel_radius'], 'm', DES, 'r_wheel'), ('Half track', G['wheel_y'], 'm', DES, 'half_track'), ('Hip axis to top of torso', G['top'], 'm', DES, 'top_h'), ('Gravity', 9.81, 'm/s2', 'Constant', 'grav')): I.row(*a)
for n, k in (('Torso', 'base_link'), ('Thigh, one', 'left_thigh'), ('Shank, one', 'left_shank'), ('Wheel, one', 'left_wheel')):
    c = LINKS[k]['com']; t = {'base_link': 'b', 'left_thigh': 't', 'left_shank': 's', 'left_wheel': 'w'}[k]; I.row(n+' mass', LINKS[k]['mass'], 'kg', CAD_, 'm_'+t)
    if t != 'w': I.row(n+' centre of mass x', c[0], 'm', CAD_+', link frame', 'cx_'+t); I.row(n+' centre of mass z', c[2], 'm', CAD_+', link frame', 'cz_'+t)
J = inertia(cfg['poses']['stand'])
I.row('Yaw inertia at stand', float(J[2, 2]), 'kg m2', CAD_, 'Izz'); I.row('Wheel spin inertia, one', LINKS['left_wheel']['inertia'][1][1], 'kg m2', CAD_, 'I_wheel', '0.00E+00')
I.row('Motor KV', MOT['kv'], 'rpm/V', MV, 'KV', '0'); I.row('Winding resistance, equivalent DC', MOT['resistance'], 'ohm', UNV+', upper bound from vendor load data', 'R_mot', '0.000'); I.row('Rotor inertia', MOT['inertia'], 'kg m2', EST, 'J_rotor', '0.00E+00'); I.row('Pole pairs', MOT['pole_pairs'], '', MV, 'pole_pairs', '0')
I.row('Saturation loss at 20 A', MOT['saturation_at_20A'], '', EST, 'sat_20', '0%'); I.row('Peak current, legs', DRV['hip']['peak_A'], 'A', DES+', 0.3 s', 'I_leg', '0.00'); I.row('Peak current, wheels', DRV['wheel']['peak_A'], 'A', DES, 'I_whl', '0.00'); I.row('Continuous current', MOT['continuous_A'], 'A', EST, 'I_cont', '0.00')
I.row('Sun, planet, ring teeth: sun', GB['sun'], '', DES, 'z_sun', '0'); I.row('Planet teeth', GB['planet'], '', DES, 'z_pl', '0'); I.row('Ring teeth', GB['ring'], '', DES, 'z_ring', '0'); I.row('Number of planets', GB['planets'], '', DES, 'n_pl', '0'); I.row('Module', GB['module_mm'], 'mm', DES, 'gear_m', '0.0'); I.row('Face width', GB['face_mm'], 'mm', DES, 'gear_b', '0.0')
I.row('Gearbox efficiency', DRV['hip']['efficiency'], '', EST+', printed planets', 'eta', '0%'); I.row('Spring preload', SPR['preload_N'], 'N', DES, 'F_pre', '0.0'); I.row('Spring rate', SPR['rate_N_m'], 'N/m', DES, 'k_sp', '0'); I.row('Spring free angle', SPR['free_knee_deg'], 'deg', DES, 'K_free', '0.0')
lv = pins()[0]; I.row('Spring anchor x, thigh frame', SPR['anchor_x'], 'm', DES, 'ax_s'); I.row('Spring anchor z below hip', SPR['anchor_z'], 'm', DES, 'az_s'); I.row('Shin lever pin x', float(lv[0]), 'm', CAD_, 'lx_s'); I.row('Shin lever pin z', float(lv[2]), 'm', CAD_, 'lz_s')
I.row('Battery nominal voltage', BAT['nominal_V'], 'V', MV, 'V_nom', '0.0'); I.row('Battery capacity', BAT['capacity_Ah'], 'Ah', MV, 'Q_bat', '0.00'); I.row('Pack and wiring resistance', BAT['resistance'], 'ohm', EST, 'R_bat', '0.000'); I.row('Usable share of capacity', .8, '', DES, 'use_bat', '0%'); I.row('Electronics power', 8., 'W', EST, 'P_aux', '0.0'); I.row('Balance correction power', 4., 'W', EST, 'P_bal', '0.0')
I.row('Thermal resistance winding to air', MOT['thermal_K_per_W'], 'K/W', EST, 'R_th', '0.0'); I.row('Thermal capacity', MOT['thermal_capacity_J_per_K'], 'J/K', EST, 'C_th', '0.0'); I.row('Ambient', 35., 'C', DES, 'T_amb', '0.0'); I.row('Winding limit', 100., 'C', DES, 'T_max', '0.0'); I.row('Tyre friction', cfg['contact']['mu'], '', EST, 'mu', '0.00')
I.gap('Derived'); I.row('Total mass', '=m_b+2*(m_t+m_s+m_w)', 'kg', 'Formula', 'mass'); I.row('Torque constant', '=60/(2*PI()*KV)', 'N m/A', 'Formula', 'kt', '0.00000'[:6]); I.row('Gear ratio', '=1+z_ring/z_sun', '', 'Formula, ring fixed', 'N_g', '0.00')

S = Sheet(wb, 'Statics', 'Leg kinematics and holding torque', 'Two wheels on the ground, body pitched so the centre of mass is over the axle. Column E is yours to change.', (50, 14, 14, 14, 14, 44)); S.head('Per leg', 'Stand', 'Crouch', 'Extend', 'Your pose', 'Meaning'); P0 = [cfg['poses'][k][:2] for k in ('stand', 'crouch', 'extend')]+[[.7, -1.55]]
row = {}
def line(key, label, f, fmt='0.0000', note=''):
    row[key] = S.r+1; S.ws.write_string(S.r, 0, label, F['text'])
    for j in range(4): S.put(S.r, j+1, f(j) if callable(f) else re.sub(r'\{(\w+)\}', lambda m: f'{"BCDE"[j]}{row[m[1]]}', f), fmt)
    S.ws.write_string(S.r, 5, note, F['text']); S.r += 1
line('h', 'Hip angle, rad', lambda j: P0[j][0]); line('k', 'Knee angle, rad', lambda j: P0[j][1], note='Negative is flexed')
line('x', 'Wheel x from hip, m', '=-thigh*SIN({h})-shank*SIN({h}+{k})', note='Forward kinematics'); line('z', 'Wheel z from hip, m', '=-thigh*COS({h})-shank*COS({h}+{k})')
line('ikk', 'Knee from inverse kinematics, rad', '=-ACOS(({x}^2+{z}^2-thigh^2-shank^2)/(2*thigh*shank))', note='Must equal the knee angle'); line('ikh', 'Hip from inverse kinematics, rad', '=ATAN2(-{z},-{x})-ATAN2(thigh+shank*COS({ikk}),shank*SIN({ikk}))', note='Must equal the hip angle')
line('det', 'Jacobian determinant, m2', '=thigh*shank*SIN({k})', note='Zero means singular'); line('H', 'Overall height, m', '=r_wheel-{z}+top_h')
for a, ang, o in (('t', '{h}', ('0', '0')), ('s', '({h}+{k})', ('-thigh*SIN({h})', '-thigh*COS({h})'))):
    line('x'+a, f'{"Thigh" if a == "t" else "Shank"} mass centre x, m', f'={o[0]}+cx_{a}*COS{ang if ang[0] == "(" else "("+ang+")"}+cz_{a}*SIN{ang if ang[0] == "(" else "("+ang+")"}'); line('z'+a, f'{"Thigh" if a == "t" else "Shank"} mass centre z, m', f'={o[1]}-cx_{a}*SIN{ang if ang[0] == "(" else "("+ang+")"}+cz_{a}*COS{ang if ang[0] == "(" else "("+ang+")"}')
line('cx', 'Robot centre of mass x from axle, m', '=(m_b*cx_b+2*(m_t*{xt}+m_s*{xs}+m_w*{x}))/mass-{x}'); line('cz', 'Robot centre of mass z above axle, m', '=(m_b*cz_b+2*(m_t*{zt}+m_s*{zs}+m_w*{z}))/mass-{z}')
line('p', 'Body pitch for balance, rad', '=ATAN2({cz},-{cx})', note='Nose down is positive'); line('N', 'Ground force per wheel, N', '=mass*grav/2', '0.00')
rx = lambda X, Z: f'(({X})*COS({{p}})+({Z})*SIN({{p}}))'
line('Th', 'Hip torque, N m', '='+rx('{x}', '{z}')+'*{N}-grav*(m_t*'+rx('{xt}', '{zt}')+'+m_s*'+rx('{xs}', '{zs}')+'+m_w*'+rx('{x}', '{z}')+')')
kx, kz = '(0-thigh*SIN({h}))', '(0-thigh*COS({h}))'; line('Tk', 'Knee torque, N m', '='+rx('{x}-'+kx, '{z}-'+kz)+'*{N}-grav*(m_s*'+rx('{xs}-'+kx, '{zs}-'+kz)+'+m_w*'+rx('{x}-'+kx, '{z}-'+kz)+')', note='Extension is positive')
line('ex', 'Spring pin x, m', '=lx_s*COS({k})+lz_s*SIN({k})'); line('ez', 'Spring pin z, m', '=0-lx_s*SIN({k})+lz_s*COS({k})-thigh'); line('L', 'Spring length, m', '=SQRT(({ex}-ax_s)^2+({ez}+az_s)^2)')
line('L0', 'Spring length at the free angle, m', '=SQRT((lx_s*COS(RADIANS(K_free))-lz_s*SIN(RADIANS(K_free))-ax_s)^2+(lx_s*SIN(RADIANS(K_free))+lz_s*COS(RADIANS(K_free))-thigh+az_s)^2)'); line('Fs', 'Spring force, N', '=MAX(0,F_pre+k_sp*({L}-{L0}))', '0.0')
line('Ts', 'Spring torque on the knee, N m', '={Fs}*(({ex}-ax_s)*(lx_s*SIN({k})-lz_s*COS({k}))+({ez}+az_s)*(lx_s*COS({k})+lz_s*SIN({k})))/{L}', note='Carries most of the standing load'); line('TB', 'Motor B (knee) output torque, N m', '={Tk}-{Ts}'); line('TA', 'Motor A (hip) output torque, N m', '={Th}-{TB}', note='The parallelogram feeds the knee reaction to motor A')
for m, n in (('A', 'hip'), ('B', 'knee')):
    line('i0'+m, f'Motor {m} ({n}) current, first guess, A', f'=ABS({{T{m}}})/(kt*N_g*eta)', '0.000'); line('i1'+m, f'Motor {m} current with saturation, A', f'={{i0{m}}}/(1-sat_20*({{i0{m}}}/20)^2)', '0.000'); line('i'+m, f'Motor {m} current, final, A', f'={{i0{m}}}/(1-sat_20*({{i1{m}}}/20)^2)', '0.000')
line('P', 'Copper heat, whole robot, W', '=2*R_mot*({iA}^2+{iB}^2)', '0.0'); line('ok', 'Below the continuous limit', '=IF(MAX({iA},{iB})<=I_cont,"yes","no, time limited")', '0')

A = Sheet(wb, 'Actuator', 'Actuator, gears, heat', 'One custom planetary module, used six times. Leg and wheel modules differ only in current limit.', (50, 14, 12, 60)); A.head('Quantity', 'Value', 'Unit', 'Basis')
A.row('Leg peak output torque', '=I_leg*kt*(1-sat_20*(I_leg/20)^2)*N_g*eta', 'N m', 'Calculated', 'T_leg'); A.row('Leg continuous output torque', '=I_cont*kt*(1-sat_20*(I_cont/20)^2)*N_g*eta', 'N m', 'Calculated', 'T_legc'); A.row('Wheel peak output torque', '=I_whl*kt*(1-sat_20*(I_whl/20)^2)*N_g*eta', 'N m', 'Calculated', 'T_whl')
A.row('No-load output speed', '=V_nom/(kt*N_g)', 'rad/s', 'Calculated', 'w_nl', '0.0'); A.row('Speed at full leg torque', '=(V_nom-I_leg*R_mot)/(kt*N_g)', 'rad/s', 'Calculated', 'w_corner', '0.0'); A.row('Reflected rotor inertia', '=J_rotor*N_g^2', 'kg m2', 'Calculated', 'J_ref', '0.00E+00'); A.row('Electrical frequency at 3000 rpm', '=3000/60*pole_pairs', 'Hz', 'Calculated', None, '0'); A.row('Encoder step at the output, 14 bit rotor side', '=360/16384/N_g', 'deg', 'Calculated', None, '0.0000')
A.gap('Gear geometry'); A.row('Centre distance', '=gear_m*(z_sun+z_pl)/2', 'mm', 'Calculated', 'a_g', '0.00'); A.row('Coaxial check, ring minus sun minus 2 planets', '=z_ring-z_sun-2*z_pl', '', 'Must be 0', None, '0'); A.row('Assembly check, (sun + ring) mod planets', '=MOD(z_sun+z_ring,n_pl)', '', 'Must be 0', None, '0')
A.row('Gap between neighbouring planet tips', f'=2*a_g*SIN(PI()/n_pl)-gear_m*(z_pl+2*{GB["planet_addendum"]})', 'mm', 'Must be positive', None, '0.00'); A.row('Tooth force per planet at peak', '=I_leg*kt*(1-sat_20*(I_leg/20)^2)/(gear_m*z_sun/2000)/n_pl', 'N', 'Calculated', 'F_t', '0.0')
A.row('Bending stress, simplified (force / face / module)', '=F_t/(gear_b*gear_m)', 'MPa', 'Divide by the Lewis factor, about 0.3', 's_t', '0.00'); A.row('Lewis factor back-calculated for the planet', f'=s_t/{R["gears"]["at_15A"]["planet_MPa"]:.4f}', '', 'From engineering/actuator_design/sizing.py', None, '0.00')
A.gap('Heat'); A.row('Continuous current for the winding limit', '=SQRT((T_max-T_amb)/R_th/R_mot)', 'A', 'Calculated from estimates', None, '0.00'); A.row('Thermal time constant', '=R_th*C_th', 's', 'Estimate', 'tau_th', '0')
for i in (6, 8, 10, 12, 15): A.row(f'Time to the winding limit at {i} A', f'=0-tau_th*LN(1-(T_max-T_amb)/(R_th*R_mot*{i}^2))', 's', 'Calculated from estimates', None, '0')

W = Sheet(wb, 'Driving', 'Driving, balance and battery', 'Standing pose.', (50, 14, 12, 60)); W.head('Quantity', 'Value', 'Unit', 'Basis'); W.ws.write(W.r, 0, '')
W.row('Centre of mass above axle', f"=0+{V['Statics!B%d' % row['cz']]:.6f}", 'm', 'From the Statics sheet at stand', 'h_com'); W.row('Centre of mass above ground', '=h_com+r_wheel', 'm', 'Calculated', 'h_g'); W.row('Effective moving mass', '=mass+2*(I_wheel+J_ref)/r_wheel^2', 'kg', 'With spinning parts', 'm_eff')
W.row('Speed at zero torque', '=w_nl*r_wheel', 'm/s', 'Upper bound. With drag 5.9 m/s, see results.json', None, '0.00'); W.row('Acceleration, torque limit', '=2*T_whl/r_wheel/m_eff', 'm/s2', 'Calculated', 'a_max', '0.00'); W.row('Acceleration, grip limit', '=mu*grav', 'm/s2', 'Calculated', None, '0.00'); W.row('Body lean for that acceleration', '=DEGREES(ATAN(a_max/grav))', 'deg', 'Calculated', None, '0.0')
W.row('Steepest slope, peak torque', '=DEGREES(ASIN(MIN(1,2*T_whl/(mass*grav*r_wheel))))', 'deg', 'Calculated', 'phi_d', '0.0'); W.row('Kerb from standstill', '=1000*r_wheel*(1-COS(RADIANS(phi_d)))', 'mm', 'Calculated', None, '0.0'); W.row('Sideways acceleration at tipping', '=grav*half_track/h_g', 'm/s2', 'Calculated', None, '0.00'); W.row('Yaw acceleration', '=2*T_whl/r_wheel*half_track/Izz', 'rad/s2', 'Calculated', None, '0')
W.gap('Battery'); W.row('Usable energy', '=V_nom*Q_bat*use_bat', 'Wh', 'Calculated', 'E_use', '0.0'); st = [f"{V['Statics!%s%d' % (c, row['P'])]:.4f}" for c in 'BC']
W.row('Power, balancing at stand', f'={st[0]}+P_aux+P_bal', 'W', 'Calculated', 'P_stand', '0.0'); W.row('Runtime, balancing at stand', '=60*E_use/P_stand', 'min', 'Calculated', None, '0'); W.row('Power, holding the crouch', f'={st[1]}+P_aux+P_bal', 'W', 'Calculated', 'P_crouch', '0.0'); W.row('Runtime, holding the crouch', '=60*E_use/P_crouch', 'min', 'Energy only. The motors overheat earlier', None, '0'); W.row('Bus voltage at 600 W', '=0.5*(V_nom+SQRT(V_nom^2-4*R_bat*600))', 'V', 'Calculated', None, '0.0')

K = Sheet(wb, 'Jump', 'Jump targets and simulated result', 'Targets are formulas. The simulated rows are results of engineering/jump_sim.py on a vertical rail, without balance.', (40, 13, 13, 13, 13, 13, 16)); K.head('Rise of the centre of mass, mm', 'Takeoff m/s', 'Energy J', 'Air time s', 'Push force N', 'Mean power W', 'Force / weight'); s0 = K.r
for h in (50, 100, 150, 200):
    r = K.r; q = r+1; K.put(r, 0, h, '0')
    for j, (f, fm) in enumerate(((f'=SQRT(2*grav*A{q}/1000)', '0.00'), (f'=mass*grav*A{q}/1000', '0.00'), (f'=2*B{q}/grav', '0.000'), (f'=mass*(grav+B{q}^2/2/0.1)', '0.0'), (f'=E{q}*B{q}/2', '0.0'), (f'=E{q}/(mass*grav)', '0.00')), 1): K.put(r, j, f, fm)
    K.r += 1
K.ws.write(K.r, 0, 'Push stroke 0.10 m, constant acceleration.', F['note']); K.gap(); K.gap('Simulated on the rail'); K.head('Case', 'Rise mm', 'Takeoff m/s', 'Wheel clearance mm', 'Peak bus W', 'Lowest bus V', 'Result')
for n, c in R['jump']['rail'].items():
    K.ws.write(K.r, 0, n, F['text'])
    if c['took_off']: [K.put(K.r, j, float(c[k]), f) for j, (k, f) in enumerate((('com_rise_mm', '0'), ('takeoff_mps', '0.00'), ('wheel_clearance_mm', '0'), ('peak_bus_W', '0'), ('min_bus_V', '0.0')), 1)]
    K.ws.write(K.r, 6, 'takes off' if c['took_off'] else 'does not leave the ground', F['text']); K.r += 1
K.gap('Drops on the rail'); K.head('Drop height, mm', 'Contact N', 'Body weights', 'Knee flex deg', 'Peak current A', '', 'Result')
for d in R['jump']['drops']: [K.put(K.r, j, float(d[k]), f) for j, (k, f) in enumerate((('drop_mm', '0'), ('peak_contact_N', '0'), ('peak_contact_bw', '0.0'), ('max_knee_flex_deg', '0'), ('peak_A', '0.0')))]; K.ws.write(K.r, 6, 'hits the knee stop' if d['bottomed'] else 'absorbed', F['text']); K.r += 1

C = Sheet(wb, 'Capabilities', 'What Design A can do', 'Nothing here has been measured on hardware. Each line says where it comes from.', (26, 32, 92, 14)); C.head('Capability', 'Verdict', 'Why', 'Basis')
for x in R['capabilities']: C.ws.write_row(C.r, 0, x, F['text']); C.ws.set_row(C.r, 32); C.r += 1
wb.close()
if __name__ == '__main__': json.dump({'cells': len(V), 'row': row}, open(ROOT/'engineering/torque_calculations/workbook_map.json', 'w')); print(len([k for k in V if '!' in k]), 'numeric cells;', {k: round(V[f'Statics!{c}{row[k2]}'], 4) for k, c, k2 in (('hip', 'B', 'Th'), ('knee', 'B', 'Tk'), ('spring', 'B', 'Ts'), ('iB', 'B', 'iB'), ('iB crouch', 'C', 'iB'), ('W stand', 'B', 'P'), ('W crouch', 'C', 'P'))}, 'T_leg', round(V['T_leg'], 4), 'T_whl', round(V['T_whl'], 4), 'a', round(V['a_max'], 3))
