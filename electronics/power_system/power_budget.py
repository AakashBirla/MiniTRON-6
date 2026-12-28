"""Electrical sizing of MiniTRON-6, computed from design.json. Nothing here is a measurement.

Run:  .venv/bin/python electronics/power_system/power_budget.py
Writes power_budget_output.txt next to this file.
"""
import sys
from math import pi, sin, cos, atan2, sqrt, log, exp, degrees, radians
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT/'scripts'))
from common import cfg, G, fk, splitmat, pins, Ry   # geometry helpers shared by the whole project

MOT, DRV, BAT, SPR = cfg['motor'], cfg['drive'], cfg['battery'], cfg['knee_spring']
KT, R, g = MOT['kt'], MOT['resistance'], 9.81
LINKS = splitmat(); MASS = sum(l['mass'] for l in LINKS.values())
OUT = []


def say(*a):
    s = ' '.join(str(x) for x in a); OUT.append(s); print(s)


def head(t): say(); say('== '+t+' '+'='*max(0, 86-len(t)))


# ---------------------------------------------------------------- assumptions with their origin
A = dict(
    modulation=0.95,          # usable share of the bus voltage, same value as engineering/jump_sim.py
    chain=12e-3,              # ohm, wire + XT60 + fuse + relay, estimate, see the wiring table
    rds_hot=9e-3,             # ohm, AP30H80Q 6 mohm max at 10 V (LCSC), x 1.5 for a hot junction
    board_cap=[('Mega', 4, 470+4*4.7+3*10), ('V2.0 dual', 1, 470+7*4.7)],   # uF, from the official schematics
    extra_cap=2*1000,         # uF, two 1000 uF 35 V low ESR parts on the power board
    r_pre=3.9, r_brake1=3.9, f_brake=3.0, tol=.05,   # R1 and each half of R5 are the same part, F9, resistor tolerance
    ptc_ohm=(.31, .72), ptc_test=(3.25, 5.3),   # RXEF065: lowest and highest resistance, trip time 5.3 s at 3.25 A and 20 degC (Littelfuse RXEF sheet)
    r_coil_series=22.0, r_coil=90.0,
    logic_W_board=0.6,        # W per driver board: ESP32 without radio about 60 to 80 mA at 3.3 V plus losses, estimate
)


# ---------------------------------------------------------------- statics (same method as engineering/model.py)
def spring_torque(K):
    lever = pins()[0]
    def L(k):
        e = Ry(-k)@lever+[0, 0, -G['thigh']]; return sqrt((e[0]+.022)**2+(e[2]+SPR['anchor_z'])**2)
    F = max(0., SPR['preload_N']+SPR['rate_N_m']*(L(K)-L(radians(SPR['free_knee_deg']))))
    return F*(L(K+1e-6)-L(K-1e-6))/2e-6


def kt_eff(i): return KT*(1-MOT['saturation_at_20A']*(abs(i)/20)**2)


def current(axis, tau):
    d = DRV[axis]; i = 0.
    for _ in range(20): i = abs(tau)/(kt_eff(i)*d['ratio']*d['efficiency'])
    return i


def static(q):
    F = fk(q); pts = {n: (R_@np.array(LINKS[n]['com'])+t) for n, (R_, t) in F.items() if n in LINKS}
    com = sum(LINKS[n]['mass']*p for n, p in pts.items())/MASS
    foot = F['left_wheel'][1]
    p = atan2(-(com-foot)[0], (com-foot)[2]); T = Ry(p)
    x = lambda v: (T@(v-foot))[0]
    N = MASS*g/2
    def tau(o, subs): return -x(o)*N-sum((x(pts[l])-x(o))*LINKS[l]['mass']*g for l in subs)
    hip = tau(F['left_thigh'][1], ['left_thigh', 'left_shank', 'left_wheel'])
    knee = tau(F['left_shank'][1], ['left_shank', 'left_wheel'])
    b = knee-spring_torque(-q[1]); a = hip-b
    return dict(hip=hip, knee=knee, A=a, B=b, iA=current('hip', a), iB=current('knee', b))


head('1. Motor currents')
Ip = MOT['peak_A']; Iw = DRV['wheel']['peak_A']; Ic = MOT['continuous_A']
for n, i in (('leg peak', Ip), ('leg continuous', Ic), ('wheel peak', Iw)):
    say(f'{n:15s} {i:5.2f} A equivalent DC = {i/.866:5.2f} A phase amplitude = {i/.866/sqrt(2):5.2f} A rms, copper loss {i*i*R:6.1f} W')
say(f'leg I2t reserve above continuous: ({Ip:g}^2-{Ic:g}^2)*{MOT["peak_s"]:g} s = {(Ip**2-Ic**2)*MOT["peak_s"]:.1f} A2s')
dT = Ip**2*R*MOT['peak_s']/MOT['thermal_capacity_J_per_K']
say(f'winding temperature step for one {MOT["peak_s"]:g} s peak: {dT:.2f} K (heat capacity {MOT["thermal_capacity_J_per_K"]:g} J/K, estimate in design.json)')
say(f'continuous rise at {Ic:g} A: {Ic**2*R*MOT["thermal_K_per_W"]:.0f} K')

head('2. Bus power and battery current')
S = {p: static(cfg['poses'][p]) for p in cfg['poses']}
for p, s in S.items():
    P = 2*R*(s['iA']**2+s['iB']**2)
    say(f'{p:7s} hold: motor A {s["iA"]:4.1f} A, motor B {s["iB"]:4.1f} A, copper {P:5.1f} W for both legs')
elec = 5*A['logic_W_board']+3.0
say(f'electronics without motors: {elec:.1f} W (5 driver boards x {A["logic_W_board"]} W + 3 W on the 5 V rail)')


def bus(I_legs, w, V0, m=A['modulation']):
    """Four leg motors at I_legs and motor speed w. The duty cycle caps motor voltage at m*Vbus."""
    V = V0
    for _ in range(200):
        Vm = min(I_legs*R+KT*w, m*V); P = 4*I_legs*Vm+elec
        V = .5*V+.5*(V0-P/V*(BAT['resistance']+A['chain']))
    return P, V, P/V


say('four leg motors at the peak current, battery plus wiring resistance '+f'{1e3*(BAT["resistance"]+A["chain"]):.0f} mohm')
for V0 in (16.8, 14.8, 13.2):
    for w, t in ((117., 'speed from jump_sim'), (1e9, 'voltage limited worst case')):
        P, V, I = bus(Ip, w, V0); say(f'  rest {V0:4.1f} V, {t:27s}: {P:4.0f} W, bus {V:5.2f} V, battery {I:4.1f} A')
Ipk = max(bus(Ip, 1e9, v)[2] for v in (16.8, 14.8, 13.2))
say(f'design pulse current: {Ipk:.0f} A for 0.2 s')
Ibr = Ip*A['modulation']; say(f'per leg driver, worst DC input current: {Ibr:.1f} A (duty {A["modulation"]} x {Ip:g} A)')

head('3. Fuse, connector and relay against the pulse')
say(f'40 A ATOF fuse: {Ipk/40*100:.0f} % of rating. Littelfuse table: 135 % opens after 0.75 s or later, 200 % after 0.15 s or later')
say(f'30 A ATOF fuse: {Ipk/30*100:.0f} % of rating, so it may open near 0.15 s, too close to a 0.2 s pulse')
tmin = exp(log(.75)+(log(.15)-log(.75))*(log(Ipk/40/1.35)/log(2/1.35))); say(f'log interpolation, minimum opening time of the 40 A fuse at {Ipk:.0f} A: about {tmin:.2f} s')
say(f'short circuit current from the battery model: {BAT["max_V"]/(BAT["resistance"]+A["chain"]):.0f} A, fuse interrupt rating 1000 A at 32 V')
say(f'XT60: 30 A rated, 60 A momentary (Amass sheet). {Ipk:.0f} A is at that limit, so the firmware power limiter must stay on')


def open_max(k):
    """Longest opening time of a Littelfuse 297 mini or ATOF fuse at k times its rating, log interpolation of the table."""
    T = [(1.35, 600.), (2., 5.), (3.5, .25), (6., .1)]
    if k < 1.35: return float('inf')
    for (a, ta), (b, tb) in zip(T, T[1:]):
        if k <= b: return exp(log(ta)+log(tb/ta)*log(k/a)/log(b/a))
    return .1


def cement(t):
    """Allowed overload of a cement wire-wound resistor, times its rating. Yageo SQP sheet: 4 x rated voltage for 1 s
    (10,000 cycles), 2.5 x rated voltage for 5 s. Beyond 5 s the same energy as in the 5 s test."""
    if t <= 1: return 16.
    return exp(log(16)+log(6.25/16)*log(t)/log(5)) if t <= 5 else max(1., 6.25*5/t)


head('4. Wires: resistance, voltage drop and adiabatic heating')
rho = 1.72e-8; area = lambda awg: pi/4*(.127e-3*92**((36-awg)/39))**2
irms_ph = Ip/.866/sqrt(2)
for name, awg, L, I, t in (('battery trunk, out and back', 12, .30, Ipk, .2), ('leg driver feed, out and back', 16, .36, Ibr, .2),
                           ('leg driver feed, out and back', 18, .36, Ibr, .2), ('leg motor phase, one wire', 16, .22, irms_ph, .3),
                           ('leg motor phase, one wire', 18, .22, irms_ph, .3), ('wheel motor phase, one wire', 20, .75, Iw/.866/sqrt(2), 1.)):
    a = area(awg); r = rho*L/a; dT = (I/a)**2*rho*t/(385*8960)
    say(f'  {name:31s} AWG{awg} {a*1e6:5.2f} mm2 {L:4.2f} m {1e3*r:6.2f} mohm, {I:5.1f} A: drop {I*r*1e3:5.0f} mV, heating {dT:5.2f} K in {t} s')

head('5. Bulk capacitance')
C = sum(n*c for _, n, c in A['board_cap']); Ct = (C+A['extra_cap'])*1e-6
for n, k, c in A['board_cap']: say(f'  {n}: {k} x {c:.0f} uF already on the boards')
say(f'  on the boards {C:.0f} uF + {A["extra_cap"]} uF on the power board = {Ct*1e6:.0f} uF nominal')
say(f'  wiring energy 0.5*L*I^2 with 1 uH and {Ipk:.0f} A = {.5e-6*Ipk**2*1e3:.1f} mJ, bus rise at 16.8 V = {(sqrt(16.8**2+2*.5e-6*Ipk**2/Ct)-16.8)*1e3:.0f} mV')
Icap = .612*irms_ph
say(f'  inverter ripple current, worst case about 0.61 x phase rms = {Icap:.1f} A rms per leg board during the 0.2 s pulse')
say(f'  the 470 uF part on a Mega alone would see {Ip*.25/(470e-6*25e3)*1e3:.0f} mV peak to peak at 25 kHz plus its ESR drop')
say(f'  energy from 16.8 V to 25 V in {Ct*1e6:.0f} uF: {.5*Ct*(25**2-16.8**2):.2f} J')

head('6. Precharge')
Rp = A['r_pre']; Rlo, Rhi = Rp+A['ptc_ohm'][0], Rp+A['ptc_ohm'][1]
say(f'  R1 {Rp} ohm and the PTC: {Rlo:.2f} to {Rhi:.2f} ohm. Inrush {16.1/Rlo:.1f} A, time constant {Rhi*Ct*1e3:.0f} ms, 95 % after {3*Rhi*Ct*1e3:.0f} ms, resistor energy {.5*Ct*16.8**2:.2f} J')
Pl = 5*A['logic_W_board']; Vd = .7   # two Schottky diodes in the path, about 0.35 V each at 0.2 A, estimate
def settle(V, r, P): d = (V-Vd)**2-4*r*P; return (V-Vd+sqrt(d))/2 if d > 0 else None
for V in (16.8, 14.8, 13.2):
    for r in (Rhi, 10., 47.):
        v = settle(V, r, Pl)
        say(f'  battery {V:.1f} V, {Pl:.1f} W of driver logic, {r:4.1f} ohm and two Schottky diodes: '+(f'settles at {v:.1f} V = {v/V*100:.0f} % of the battery, {Pl/v:.2f} A' if v else 'no stable point, the boards brown out for ever'))
say(f'  the relay closes above 80 % of the battery (firmware). Residual step at 80 %: {.2*16.8:.1f} V, limited by {1e3*(BAT["resistance"]+A["chain"]):.0f} mohm to {.2*16.8/(BAT["resistance"]+A["chain"]):.0f} A for {Ct*(BAT["resistance"]+A["chain"])*1e3:.2f} ms (relay make rating 120 A)')
say(f'  relay commanded on but contact open: homing adds about 6 W, then the bus is {settle(14.8, Rlo, Pl+6)/14.8*100:.0f} to {settle(14.8, Rhi, Pl+6)/14.8*100:.0f} % of 14.8 V. Firmware limit 85 %')
say('  shorted bus. F8 alone (2 A) is not enough, the PTC in series with R1 limits the energy:')
for V in (16.8, 13.2, 12.):
    I = (V-Vd)/Rlo; k = I/2; tf = open_max(k); I0, t0 = A['ptc_test']; tp = t0*(I0/I)**2; P = I*I*Rp
    say(f'    {V:4.1f} V: {I:.1f} A, {P:3.0f} W in R1. F8 alone at {k*100:.0f} %: '+(f'up to {tf:.0f} s, {P*tf:.0f} J' if tf < 1e9 else 'may never open')+f'. PTC: {tp:.1f} s, {P*tp:.0f} J = {P/(10*cement(tp))*100:.0f} % of the limit of a 10 W part, {P/(7*cement(tp))*100:.0f} % of a 7 W part, {P/(5*cement(tp))*100:.0f} % of a 5 W part')

head('7. Relay coil')
for V in (16.8, 14.8, 13.2, 11.0):
    vc = V*A['r_coil']/(A['r_coil']+A['r_coil_series']); say(f'  bus {V:4.1f} V: coil {vc:4.1f} V, {1e3*V/(A["r_coil"]+A["r_coil_series"]):.0f} mA, series resistor {(V/(A["r_coil"]+A["r_coil_series"]))**2*A["r_coil_series"]:.2f} W')

head('8. Regeneration and brake chopper')
say('  largest electrical power a motor can push into the bus is (kt*w)^2/(4R), at I = kt*w/(2R)')
tot = {}
for r_, n in ((R, 'design.json resistance'), (R/2, 'half that resistance')):
    P = 0.
    for ax, k in (('hip', 4), ('wheel', 2)):
        e = KT*DRV[ax]['speed']*DRV[ax]['ratio']; i = min(e/2/r_, DRV[ax]['peak_A']); P += k*(e*i-i*i*r_)
    tot[n] = P; say(f'  all six motors at their speed limits, {n} {r_:.2f} ohm: {P:.0f} W')
Vz, Rb1 = 18.6, A['r_brake1']; Rb = Rb1/2
say(f'  chopper 2 x {Rb1} ohm in parallel at {Vz} V absorbs {Vz**2/Rb:.0f} W ({Vz**2/Rb1:.0f} W each) and draws {Vz/Rb:.1f} A')
Vref, Ra, Rbb, Rf, Vg = 2.495, 100e3, 15.68e3, 1.5e6, 12.
von = Ra*(Vref/Rbb+Vref/Rf)+Vref; voff = Ra*(Vref/Rbb-(Vg-Vref)/Rf)+Vref
say(f'  comparator divider 100k over 15k+680R, feedback 1.5M, reference 2.495 V: on at {von:.2f} V, off at {voff:.2f} V')
lo = min(Ra*k*(Vref*r/(Rbb*j)+Vref*r/Rf)+Vref*r for k in (.99, 1.01) for j in (.99, 1.01) for r in (.99, 1.01)); hi = max(Ra*k*(Vref*r/(Rbb*j)+Vref*r/Rf)+Vref*r for k in (.99, 1.01) for j in (.99, 1.01) for r in (.99, 1.01))
say(f'  with 1 % resistors and a 1 % reference the turn-on point is between {lo:.2f} and {hi:.2f} V')
Jm = .5*MOT['inertia']*((DRV['wheel']['speed']*DRV['wheel']['ratio'])**2*2+(DRV['hip']['speed']*DRV['hip']['ratio'])**2*4)
say(f'  rotor kinetic energy at full speed, all motors: {Jm:.1f} J. Fall energy m*g*0.1 m = {MASS*g*.1:.1f} J, most of it lost in copper and structure')
rw = G['wheel_radius']; vmax = DRV['wheel']['speed']*rw
def pulse(v): return Jm+MASS*g*.1+.5*MASS*v*v
for v, n in ((.6, 'command limit of the firmware'), (1.5, 'after a push, estimate'), (vmax, 'wheel speed limit, runaway')):
    E = pulse(v); t = E/(Vz**2/Rb)
    say(f'  all kinetic and fall energy at {v:.1f} m/s ({n}): {E:4.1f} J = one pulse of {t*1e3:3.0f} ms, {E/2:4.1f} J in each resistor, fuse I2t {E/Rb:4.1f} A2s (3 A mini fuse melts at 9.4 or more)')
say(f'  a 10 W part may take 160 W for 1 s (160 J), a 7 W part 112 J, a 5 W part 80 J, at 10,000 repetitions (Yageo SQP sheet)')
say(f'  mean heating of a 48 x 9.5 x 9 mm body, about 8 J/K (2.2 g/cm3, 0.9 J/gK, estimate): {pulse(1.5)/2/8:.1f} K per pulse')
say('  Q2 fails as a short with the battery connected. Worst case of 5 % resistor tolerance and slowest fuse:')
for If in (5., A['f_brake']):
    for V in (12., 13.2, 14.8, 16.8):
        out = []
        for tl in (1+A['tol'], 1-A['tol']):
            i = V/(Rb*tl); t = open_max(i/If); P = V*V/(Rb1*tl); out.append((P/cement(t) if t < 1e9 else P, i, t, P))
        u, i, t, P = max(out)
        say(f'    F9 {If:.0f} A, {V:4.1f} V: {i:.1f} A = {i/If*100:.0f} %, opens within {t:6.1f} s, {P:.0f} W and {P*t:5.0f} J each, limit used: 10 W part {u/10*100:.0f} %, 7 W {u/7*100:.0f} %, 5 W {u/5*100:.0f} %' if t < 1e9 else f'    F9 {If:.0f} A, {V:4.1f} V: {i:.1f} A = {i/If*100:.0f} %, may never open, {P:.0f} W in each part for ever')
say(f'  coasting back EMF at the wheel speed limit: {KT*DRV["wheel"]["speed"]*DRV["wheel"]["ratio"]:.1f} V line to line, below the battery, so a passive spin cannot raise the bus')

head('9. 5 V and 3.3 V rails')
rows = [('ESP32 DevKit, radio off', 5, .09, .16), ('ESP32 radio burst (optional Bluetooth build)', 5, .0, .34), ('40 mm fan', 5, .15, .20),
        ('IMU module, on DevKit 3.3 V', 5, .005, .01), ('CAN transceiver of the master, on DevKit 3.3 V', 5, .02, .07), ('Buzzer and status LED', 5, .005, .04)]
t = np.array([(a, b) for *_, a, b in rows]).sum(0)
for n, v, a, b in rows: say(f'  {n:50s} {a*1e3:4.0f} mA typical {b*1e3:4.0f} mA peak')
say(f'  {"sum on the 5 V rail":50s} {t[0]*1e3:4.0f} mA typical {t[1]*1e3:4.0f} mA peak, {5*t[1]:.1f} W peak')
say(f'  battery side at 85 % efficiency and 14.8 V: {5*t[0]/.85/14.8*1e3:.0f} mA typical')
say('  each driver board makes its own 3.3 V from the motor bus and feeds its encoder and CAN transceiver (about 25 to 80 mA)')

head('10. Runtime with 80 % of the capacity')
E = BAT['capacity_Ah']*BAT['nominal_V']*.8
wheelW = 2*1.0**2*R+3
stand = 2*R*(S['stand']['iA']**2+S['stand']['iB']**2); crouch = 2*R*(S['crouch']['iA']**2+S['crouch']['iB']**2)
for n, P in (('disarmed, electronics only', elec), ('standing and balancing', elec+stand+wheelW), ('slow driving, estimate', elec+stand+wheelW+15),
             ('holding the crouch pose with the motors', elec+crouch+wheelW), ('jump every 5 s, 130 J battery energy each, estimate', elec+stand+wheelW+130/5)):
    say(f'  {n:52s} {P:5.1f} W  {P/14.8:4.1f} A  {E/P*60:5.0f} min')
say(f'  usable energy {E:.1f} Wh. Crouch hold needs {S["crouch"]["iB"]:.1f} A in motor B, above the {Ic:g} A continuous rating: rest on the stops instead')

head('11. Current-sense range, INA240A2 gain 50 at 1.65 V, ESP32 ADC accurate from 0.15 to 2.45 V')
for n, rs, need in (('leg, stock 10 mohm', .010, Ip/.866), ('leg, 1 mohm', .001, Ip/.866), ('wheel, stock 10 mohm', .010, Iw/.866), ('wheel, 5 mohm', .005, Iw/.866), ('wheel, 2 mohm', .002, Iw/.866), ('wheel, 1 mohm', .001, Iw/.866)):
    k = rs*50; v = 1.65+need*k
    say(f'  {n:21s} {k*1e3:4.0f} mV/A, accurate {-(1.65-.15)/k:6.1f} to {(2.45-1.65)/k:+5.1f} A, amplifier limit {(3.1-1.65)/k:+5.1f} A, needs +-{need:4.1f} A = {v:4.2f} V, +-60 mV ADC error = {.06/k:4.2f} A')

head('12. Loss in one leg driver at the peak (calculated, not measured)')
ipk = Ip/.866; Pc = 3*irms_ph**2*A['rds_hot']; Prev = Ibr**2*A['rds_hot']; Psw = 3*11.5*(2/pi*ipk)*60e-9*25e3
say(f'  bridge conduction {Pc:.1f} W, reverse-polarity FET {Prev:.1f} W, switching about {Psw:.1f} W, two 1 mohm shunts {2*irms_ph**2*1e-3:.2f} W')
say(f'  stalled rotor, one phase carries the full amplitude: {ipk**2*A["rds_hot"]:.1f} W split over the two FETs of that phase')
say(f'  the stock 10 mohm shunts would dissipate {irms_ph**2*1e-2:.1f} W each')

head('13. Stop pressed while standing, no balance, no motor torque')
D = KT**2/R*DRV['hip']['ratio']**2
say(f'  shorted phases act as a damper of {D*1e3:.0f} mN m s/rad at each gearbox output')
for lab, dmp in (('phases shorted', D), ('phases open', 0.)):
    K, w, t, dt = -cfg['poses']['stand'][1], 0., 0., 1e-4; a = G['thigh']; m = MASS/2; Jr = 2*MOT['inertia']*DRV['hip']['ratio']**2/4
    while K < -cfg['limits']['knee'][0] and t < 3:
        q = m*g*a*sin(K/2)-spring_torque(K)-2*DRV['knee']['friction']*.5-dmp/2*w-m*a*a*sin(K/2)*cos(K/2)/2*w*w
        w += q/(m*(a*sin(K/2))**2+Jr)*dt; w = max(w, 0); K += w*dt; t += dt
    say(f'  {lab:15s}: legs fold from stand to the crouch stop in {t:.2f} s, body speed at the stop {a*sin(K/2)*w:.2f} m/s, like a free fall from {(a*sin(K/2)*w)**2/2/g*1e3:.0f} mm')
h = .2; say(f'  tipping over: time constant sqrt(h/g) with the mass {h:.1f} m above the axle = {sqrt(h/g)*1e3:.0f} ms, so a 2 degree lean becomes 20 degrees in about {sqrt(h/g)*log(20):.2f} s')

head('14. Encoder magnet, field on the axis of a diametric cylinder')


def field(D_, h_, z, Br=1.17):
    """Surface-charge integral. N35 grade assumed. z is the gap from the magnet face, metres."""
    f = np.linspace(0, 2*pi, 181)[:-1]; s = np.linspace(0, h_, 61); s = (s[1:]+s[:-1])/2
    F, S_ = np.meshgrid(f, s); r = np.sqrt((D_/2)**2+(z+S_)**2)
    return Br/(4*pi)*np.sum(np.cos(F)*np.cos(F)*(D_/2)/r**3)*(D_/2)*(f[1]-f[0])*(s[1]-s[0])


for z in (.8, 1.2, 2., 3.):
    say(f'  6 x 2.5 mm: {1e3*field(6e-3, 2.5e-3, z*1e-3):4.0f} mT at {z} mm, 10 x 2.5 mm: {1e3*field(10e-3, 2.5e-3, z*1e-3):4.0f} mT (datasheet minimum 30 mT, gap up to 3 mm)')

(HERE/'power_budget_output.txt').write_text('\n'.join(OUT).lstrip('\n')+'\n')
