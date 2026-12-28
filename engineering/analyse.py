"""All MiniTRON-6 sizing calculations from design.json, CAD masses and the rail simulation.

Writes results.json, CSV tables and figures. Labels used in the output:
  calculated    follows from geometry, CAD mass and the motor model
  estimate      engineering judgement or a typical handbook value
  simulation    from jump_sim.py (vertical rail, no balance)
"""
import csv
from model import *
sys.path.insert(0, str(ROOT/'engineering/actuator_design'))
import sizing
from scipy.linalg import solve_continuous_are
E = ROOT/'engineering'; OUT = {}


def table(path, head, rows):
    with open(E/path, 'w', newline='') as f: w = csv.writer(f); w.writerow(head); w.writerows([[f'{x:.6g}' if isinstance(x, float) else x for x in r] for r in rows])


def kinematics():
    hl, kl, sl = (cfg['limits'][a] for a in ('hip', 'knee', 'shin')); rows = []
    for h in np.linspace(*hl, 60):
        for k in np.linspace(*kl, 80):
            if sl[0] <= h+k <= sl[1]:
                x, z = leg_fk(h, k); J = jac(h, k); s = np.linalg.svd(J, compute_uv=False); rows.append([h, k, x, z, abs(np.linalg.det(J)), s[1]/s[0]])
    R = np.array(rows); table('kinematics/workspace.csv', 'hip_rad knee_rad wheel_x_m wheel_z_m det_J_m2 isotropy'.split(), rows)
    err = max(np.hypot(*(leg_fk(*leg_ik(x, z))-[x, z])) for x, z in R[::37, 2:4])
    num = max(np.abs(jac(h, k)-np.c_[(leg_fk(h+1e-6, k)-leg_fk(h-1e-6, k))/2e-6, (leg_fk(h, k+1e-6)-leg_fk(h, k-1e-6))/2e-6]).max() for h, k in R[::37, :2])
    under = R[abs(R[:, 2]) < .02]
    return dict(samples=len(R), leg_length_min_m=float(np.hypot(R[:, 2], R[:, 3]).min()), leg_length_max_m=float(np.hypot(R[:, 2], R[:, 3]).max()), hip_height_min_m=float((-under[:, 3]).min()+RW), hip_height_max_m=float((-under[:, 3]).max()+RW),
                total_height_min_m=float((-under[:, 3]).min()+RW+G['top']), total_height_max_m=float((-under[:, 3]).max()+RW+G['top']),
                ik_error_m=float(err), jacobian_error=float(num), min_det_J_m2=float(R[:, 4].min()), singular='knee straight (k = 0) or folded (k = -pi); joint limits keep |k| between %.0f and %.0f deg' % (degrees(-kl[1]), degrees(-kl[0])))


def stance_pose(hh):
    """Pose with hip at height hh and whole-robot COM over the axle, torso level."""
    from scipy.optimize import brentq
    def f(x): q = [*leg_ik(x, -(hh-RW)), 0]; m, c = com(q); return c[0]
    return [*leg_ik(brentq(f, -.06, .06), -(hh-RW)), 0]


def statics():
    rows = []; res = {}
    for hh in np.linspace(.22, .355, 28):
        q = stance_pose(hh); a, b = static(q), static(q, spring=False)
        rows.append([hh, hh+G['top'], q[0], q[1], a['hip'], a['knee'], a['spring'], a['motor_A'], a['motor_B'], a['i_A'], a['i_B'], a['P_A']+a['P_B'], b['i_A'], b['i_B'], b['P_A']+b['P_B']])
    table('torque_calculations/stance_sweep.csv', 'hip_height_m total_height_m hip_rad knee_rad hip_Nm knee_Nm spring_Nm motorA_Nm motorB_Nm iA_A iB_A copper_W_per_leg iA_nospring iB_nospring copper_W_per_leg_nospring'.split(), rows)
    for n, q in cfg['poses'].items():
        s, u = static(q), static(q, spring=False); one = static(q, accel=g)
        res[n] = dict(total_height_m=height(q), hip_Nm=s['hip'], knee_Nm=s['knee'], spring_Nm=s['spring'], motor_A_Nm=s['motor_A'], motor_B_Nm=s['motor_B'], iA=s['i_A'], iB=s['i_B'], copper_W_total=2*(s['P_A']+s['P_B']),
                      iA_no_spring=u['i_A'], iB_no_spring=u['i_B'], copper_W_total_no_spring=2*(u['P_A']+u['P_B']), one_leg_iA=one['i_A'], one_leg_iB=one['i_B'], one_leg_possible=bool(max(one['i_A'], one['i_B']) <= DRV['hip']['peak_A']))
    r = np.array(rows); ok = r[(r[:, 9] < MOT['continuous_A']) & (r[:, 10] < MOT['continuous_A'])]
    res['continuous_hip_height_range_m'] = [float(ok[:, 0].min()), float(ok[:, 0].max())]; return res, r


def curves():
    rows = []
    for axis in ('hip', 'wheel'):
        for V in (BAT['min_V'], BAT['nominal_V'], BAT['max_V']):
            w0 = V/(KT*DRV[axis]['ratio'])
            for w in np.linspace(0, w0, 60): i = imax(axis, w, V); rows.append([axis, V, w, i, torque(axis, i), torque(axis, i)*w])
    table('torque_calculations/curves.csv', 'axis bus_V output_rad_s motor_A torque_Nm power_W'.split(), rows); d = DRV['hip']; w = DRV['wheel']
    return dict(leg=dict(peak_Nm=torque('hip', 15), cont_Nm=torque('hip', MOT['continuous_A']), noload_rad_s=BAT['nominal_V']/(KT*d['ratio']), corner_rad_s=(BAT['nominal_V']-15*RM)/(KT*d['ratio']), rotor_inertia_out=MOT['inertia']*d['ratio']**2, backdrive_Nm=d['friction']),
                wheel=dict(peak_Nm=torque('wheel', w['peak_A']), cont_Nm=torque('wheel', MOT['continuous_A']), noload_rad_s=BAT['nominal_V']/(KT*w['ratio'])))


def wheels():
    m, c = com(cfg['poses']['stand']); h = c[2]-RW; tp = torque('wheel', DRV['wheel']['peak_A']); tc = torque('wheel', min(MOT['continuous_A'], DRV['wheel']['peak_A'])); Iw = LINKS['left_wheel']['inertia'][1][1]+MOT['inertia']*DRV['wheel']['ratio']**2
    me = m+2*Iw/RW**2; crr = .02
    def top(V):                                                  # rolling + drive drag against available torque
        w = np.linspace(1, V/(KT*DRV['wheel']['ratio']), 4000); T = np.array([torque('wheel', imax('wheel', x, V)) for x in w]); L = crr*m*g*RW/2+DRV['wheel']['friction']+DRV['wheel']['damping']*w+.5*1.2*1.1*.06*(w*RW)**2*RW/2
        return float(w[np.flatnonzero(T > L)[-1]]*RW)
    a_t = 2*tp/RW/me; phi = np.arcsin(min(1, 2*tp/(m*g*RW))); J = inertia(cfg['poses']['stand']); half = G['wheel_y']
    return dict(com_height_m=h+RW, top_speed_mps={str(V): top(V) for V in (13.2, 14.8, 16.8)}, accel_torque_limit=a_t, accel_traction_limit=cfg['contact']['mu']*g, lean_for_accel_deg=degrees(atan2(a_t, g)), grade_peak_deg=degrees(np.arcsin(min(1, 2*tp/(m*g*RW)))), grade_cont_deg=degrees(np.arcsin(min(1, 2*tc/(m*g*RW)))),
                static_kerb_mm=1e3*RW*(1-cos(phi)), kerb_needs_mu=float(np.tan(phi)), lateral_tip_mps2=g*half/(h+RW), yaw_accel_rad_s2=2*tp/RW*half/J[2, 2], tip_speed_at_0p5m_radius=sqrt(.5*g*half/(h+RW)), yaw_rate_tip_spin_note='spinning on the spot is limited by wheel speed, not tipping', Izz=J[2, 2], Iyy=J[1, 1])


def balance():
    """Planar wheeled inverted pendulum, LQR, saturated wheel torque with 10 ms delay. Finds the largest pitch and push it recovers."""
    out = {}
    for n in ('stand', 'crouch'):
        q = cfg['poses'][n]; m, c = com(q); Fr = frames(q); mw = 2*LINKS['left_wheel']['mass']; mb = m-mw; _, cb = com(q, links=[l for l in REAL if 'wheel' not in l]); L = cb[2]-RW
        Jt = inertia(q)[1, 1]-mw*(c[2]-RW)**2-mb*(cb[2]-c[2])**2; Iw = 2*(LINKS['left_wheel']['inertia'][1][1]+MOT['inertia']*DRV['wheel']['ratio']**2); Mx = m+Iw/RW**2; Jp = max(Jt, .005)+mb*L*L; tmax = 2*torque('wheel', DRV['wheel']['peak_A'])
        def dyn(s, T):
            x, v, th, om = s; A_ = np.array([[Mx, mb*L*cos(th)], [mb*L*cos(th), Jp]]); b = np.array([T/RW+mb*L*sin(th)*om*om-.02*m*g*np.tanh(v/.02), mb*g*L*sin(th)-T]); a = np.linalg.solve(A_, b); return np.array([v, a[0], om, a[1]])
        e = 1e-6; z = np.zeros(4); f0 = dyn(z, 0); Am = np.array([(dyn(z+e*np.eye(4)[i], 0)-f0)/e for i in range(4)]).T; Am[1, 1] = 0; Am[3, 1] = 0; Bm = ((dyn(z, e)-f0)/e)[:, None]
        P = solve_continuous_are(Am, Bm, np.diag([8., 4., 30., 2.]), [[6.]]); K = (Bm.T@P)[0]/6
        def ok(s, T=4.):
            dt = .002; buf = [0.]*5; s = np.array(s, float); far = 0.
            for _ in range(int(T/dt)):
                buf.append(float(np.clip(-K@s, -tmax, tmax))); s = s+dt*dyn(s+.5*dt*dyn(s, buf[0]), buf.pop(0)); far = max(far, abs(s[0]))
                if abs(s[2]) > 1.2: return False, far
            return abs(s[2]) < .03, far
        def largest(mk, hi):
            lo = 0.
            for _ in range(12): mid = (lo+hi)/2; lo, hi = (mid, hi) if ok(mk(mid))[0] else (lo, mid)
            return lo
        th = largest(lambda a: [0, 0, a, 0], .9); J_ = largest(lambda j: [0, j/m, 0, 0], 30.); om = largest(lambda a: [0, 0, 0, a], 20.)
        out[n] = dict(lqr_K=K.tolist(), pendulum_m=L, unstable_rad_s=float(np.linalg.eigvals(Am).real.max()), max_pitch_deg=degrees(th), max_push_Ns=J_, max_pitch_rate_rad_s=om, travel_m=ok([0, 0, .8*th, 0])[1])
    return out


def jumping():
    J = json.loads((E/'dynamics/jump_results.json').read_text()); nom = J['cases']['nominal: 15 A, 0.5 ohm, 14.8 V']; rows = []; m = MASS; stroke = .10; F_leg = None
    # mean ground force available in the rail simulation push
    v = nom['takeoff_mps']; F_mean = m*(g+v*v/2/stroke)
    for h in (.05, .10, .15, .20):
        vt = sqrt(2*g*h); a = vt*vt/2/stroke; F = m*(a+g); rows.append([1e3*h, vt, m*g*h, .5*m*vt*vt, 2*vt/g, stroke*1e3, F, F/F_mean, F*vt/2, 'yes, on the rail' if 1e3*h <= nom['com_rise_mm'] else 'no'])
    table('dynamics/jump_targets.csv', 'com_rise_mm takeoff_mps potential_J kinetic_J flight_s push_stroke_mm mean_ground_force_N force_vs_available mean_power_W within_design_A'.split(), rows)
    R = sizing.Robot; uns = 2*(LINKS['left_wheel']['mass']+.75*LINKS['left_shank']['mass']); sweep = []; lay = {'knee motor on thigh': dict(body=False), 'both motors in torso': {}, 'both in torso + spring': dict(spring=sizing.Knee())}
    for n, kw in lay.items():
        rob = R(mass=m, unsprung=uns, **kw)
        for N in (4.5, 5, 5.5, 6, 6.5, 7, 8):
            j = rob.jump(N, 15); hs = rob.hold(radians(33), N); sweep.append([n, N, 1e3*j['h'], j['v'], j['P'], j['w']*N*30/pi, j['V'], 1e3*rob.land(N, 15), hs[1], hs[2], MOT['inertia']*N*N])
    table('torque_calculations/ratio_sweep.csv', 'layout ratio ideal_jump_mm takeoff_mps peak_bus_W motor_rpm min_bus_V landing_limit_mm hold_A hold_W_per_motor reflected_inertia_kgm2'.split(), sweep)
    return dict(rail=J['cases'], drops=J['drops'], reactions=J['reactions_100mm'], targets=[dict(zip('mm v PE KE flight stroke F ratio P ok'.split(), r)) for r in rows], ratio_sweep=[dict(zip('layout N jump v P rpm V land hold_A hold_W J'.split(), r)) for r in sweep])


def flips(J):
    r = J['rail']['nominal: 15 A, 0.5 ohm, 14.8 V']; tuck = [1.1, -2.15, 0]; I = inertia(tuck)[1, 1]; Is = inertia(cfg['poses']['extend'])[1, 1]; t = r['flight_s']; lean = radians(35)
    need = 2*pi-2*lean; w = need/t; L = I*w; F = MASS*(g+r['takeoff_mps']**2/2/.10); lever = .045; L_push = F*lever*r['push_s']
    Iw = 2*(LINKS['left_wheel']['inertia'][1][1]+MOT['inertia']*DRV['wheel']['ratio']**2); L_wheel = Iw*DRV['wheel']['speed']; have = L_push+L_wheel; t_need = need*I/have
    return dict(Iyy_tucked=I, Iyy_extended=Is, flight_s=t, rotation_needed_rad=need, pitch_rate_needed=w, momentum_needed=L, momentum_from_push_estimate=L_push, momentum_from_wheels=L_wheel, shortfall_ratio=L/have, flight_needed_s=t_need, com_rise_needed_mm=1e3*g*t_need**2/8,
                note='35 deg lean at takeoff and landing, 45 mm ground force offset during the push (estimate). Offset pushing also costs jump height, so the real gap is larger.')


def getup():
    """Static test of lying postures: can a wheel reach the floor with the COM between wheel and shell contact?"""
    pts = []
    parts = json.loads((ROOT/'CAD/assembly/parts.json').read_text()); import trimesh
    for f in ('B05', 'B06', 'B07', 'B01L', 'B09', 'E10'):
        fs = sorted((ROOT/'CAD/components').glob(f+'*.stl'))
        for i in parts['instances']:
            if i['part'] == f[:3] and fs: m = trimesh.load_mesh(fs[0]); pts.append(trimesh.transform_points(m.vertices, np.array(i['matrix'])))
    P = np.vstack(pts)[:, [0, 2]]/1e3; from scipy.spatial import ConvexHull
    H = P[ConvexHull(P).vertices]; res = {}
    for name, dirn in (('on its face', 1), ('on its back', -1)):
        best = None
        for th in np.linspace(.6, 1.9, 53)*dirn:                       # torso pitch, + is nose down
            R_ = np.array([[cos(th), sin(th)], [-sin(th), cos(th)]]); W = H@R_.T; low = W[:, 1].min(); cx = W[W[:, 1].argmin(), 0]
            for h in np.linspace(*cfg['limits']['hip'], 30):
                for k in np.linspace(*cfg['limits']['knee'], 40):
                    if not cfg['limits']['shin'][0] <= h+k <= cfg['limits']['shin'][1]: continue
                    w = R_@leg_fk(h, k)
                    if abs(w[1]-RW-low) > .004: continue
                    _, c = com([h, k, 0], th); wx = frames([h, k, 0], th)['base_link'][1]; cg_ = c[0]; hip = wx[0]
                    # frames() puts the wheel centre at x = 0
                    s_wheel, s_shell = 0., hip+cx; a, b = sorted((s_wheel, s_shell)); mar = min(cg_-a, b-cg_)
                    share = abs(cg_-s_shell)/max(1e-6, abs(s_wheel-s_shell))
                    if best is None or share > best['wheel_load_share']: best = dict(torso_pitch_deg=degrees(th), hip=float(h), knee=float(k), margin_mm=1e3*float(mar), wheel_load_share=float(share) if mar > -.05 else 0.)
        res[name] = best
    return res


def thermal(st):
    Rt, Ct = MOT['thermal_K_per_W'], MOT['thermal_capacity_J_per_K']; Ta = 35.; tau = Rt*Ct
    f = lambda i: Ta+Rt*i*i*RM
    def time_to(i, T=100., T0=Ta): d = Rt*i*i*RM; return tau*np.log(d/(d-(T-T0))) if d > T-T0 else float('inf')
    return dict(ambient_C=Ta, time_constant_s=tau, steady_C={n: f(max(st[n]['iA'], st[n]['iB'])) for n in cfg['poses']}, continuous_A_for_100C=sqrt((100-Ta)/Rt/RM), seconds_to_100C={str(i): time_to(i) for i in (6, 8, 10, 12, 15)}, jump_rise_K_per_motor=15**2*RM*.19/Ct,
                rule='winding resistance rises 0.39 percent per K, so sustained loads run hotter than this constant-R model', basis='estimate: 8 K/W and 45 J/K are typical for a 92 g outrunner in a vented printed can')


def energy(st, W):
    Wh = BAT['capacity_Ah']*BAT['nominal_V']; use = .8*Wh; aux = 8.; rows = []
    roll = lambda v: (.02*MASS*g*v+2*(DRV['wheel']['friction']+DRV['wheel']['damping']*v/RW)*v/RW)/DRV['wheel']['efficiency']+2*RM*current('wheel', (.02*MASS*g*RW/2+DRV['wheel']['friction']))**2
    for n, P in (('balancing at stand height', st['stand']['copper_W_total']+aux+4), ('driving 1 m/s at stand height', st['stand']['copper_W_total']+aux+4+roll(1.)), ('driving 2 m/s', st['stand']['copper_W_total']+aux+4+roll(2.)), ('holding the crouch', st['crouch']['copper_W_total']+aux+4)): rows.append([n, P, 60*use/P])
    table('dynamics/power.csv', ['mode', 'bus_W', 'runtime_min'], rows); fall = MASS*g*.10; C = 1e-3*2.; V0 = 16.8
    return dict(energy_Wh=Wh, usable_Wh=use, modes=[dict(mode=a, W=b, minutes=c) for a, b, c in rows], landing_energy_J_100mm=fall, regen_note='at landing speeds the back-EMF is below the I R drop, so most landing energy turns into winding heat', bus_rise_if_10pct_returns_V=sqrt(V0*V0+2*.1*fall/C)-V0, capacitance_F=C, pack_max_A_120C_claim=180, sag_at_60A_V=60*BAT['resistance'])


def gears():
    p = sizing.planetary(GB['sun'], GB['planet'], GB['module_mm'], GB['face_mm'], GB['planets'], 15., backlash=GB['backlash_mm'], tip=GB['planet_addendum'])
    p20 = sizing.planetary(GB['sun'], GB['planet'], GB['module_mm'], GB['face_mm'], GB['planets'], 20., backlash=GB['backlash_mm'], tip=GB['planet_addendum'])
    v = 2*pi/60*3000*GB['sun']*GB['module_mm']/2000
    return dict(at_15A=p, at_20A=p20, ABS_limit_MPa=33., ABS_fatigue_guess_MPa=10., sf_static_planet=33/p['planet_MPa'], sf_fatigue_planet=10/p['planet_MPa'], sun_yield_MPa_EN8=465., sf_sun=465/p['sun_MPa'], pitch_line_mps_3000rpm=v, bearing_623_N=p['planet_pin_N']/2, bearing_623_C0_N=224., verdict='static strength is fine, wear and heat of ABS planets are not proven. Grease them, inspect after 2 h and keep a printed spare set. Nylon or POM planets are the first upgrade.')


def small_parts():
    F = spring_force(-cfg['limits']['knee'][0]); C_ = 8/1.2; Kw = (4*C_-1)/(4*C_-4)+.615/C_; tau = 8*F*8/(pi*1.2**3)*Kw
    fea = {}
    for n in ('T01', 'S01', 'L01', 'L05', 'A08', 'W01', 'B01'):
        f = E/f'structural_analysis/{n}.json'
        if f.exists() and 'sf_layers' in f.read_text(): d = json.loads(f.read_text()); fea[n] = {k: d[k] for k in ('load', 'printed_p999_MPa', 'printed_disp_mm', 'print_factor', 'sf_strong', 'sf_layers', 'mesh_change_percent')}
    rod = json.loads((E/'structural_analysis/L05.json').read_text())['lever_force_N']; b_, t_ = 9., 5.; I = b_*t_**3/12; Pcr = pi**2*69000*I/150**2
    return dict(spring=dict(max_force_N=F, shear_MPa=tau, music_wire_allow_MPa=900., sf=900/tau), rod=dict(force_N=rod, stress_MPa=rod/((b_-0)*t_), buckling_N=Pcr, sf_buckling=Pcr/rod),
                bolts=dict(output_M3_shear_N_each=torque('hip', 15)/.0087/6*1.5, note='6 x M3 class 12.9 or A2-70, shear capacity above 1.5 kN each'), bearings=dict(b6806_radial_N=2*json.loads((E/'dynamics/jump_results.json').read_text())['reactions_100mm']['hip']['F_max'], b6806_C0_N=2900., note='C0 values are typical catalogue figures'), fea=fea)


def architecture():
    """Numbers for the leg layouts. Leg inertia about the hip at a straight leg; hold values per leg at the stand pose."""
    q = cfg['poses']['stand']; st = static(q); su = static(q, spring=False); mod = .32
    def Ih(extra=0.): return sum(LINKS[l]['inertia'][1][1]+LINKS[l]['mass']*float(np.sum((np.array(LINKS[l]['com'])[[0, 2]]+[0, z])**2)) for l, z in (('left_thigh', 0), ('left_shank', -A), ('left_wheel', -A-B)))+extra
    ks, hs = su['knee'], su['hip']; P = lambda a, b: current('hip', a)**2*RM+current('hip', b)**2*RM
    rows = [
     ['Serial, knee motor on the knee', Ih(mod*A*A+3e-4), P(hs, ks), 'direct', 0, 'low', 'poor', 'exact in URDF'],
     ['Serial, knee motor on thigh top with belt 1:1', Ih(mod*.045**2+.0004), P(hs, ks), 'belt stretch', 1500, 'medium', 'fair', 'exact in URDF'],
     ['Both in torso, belt to knee (codex A0 idea)', Ih(.0003), P(su['motor_A'], su['motor_B']), 'belt stretch, idlers', 2600, 'medium', 'good', 'coupling needed'],
     ['Five-bar, two hip motors, wheel motor at foot', Ih(.05*A*A), P(su['motor_A'], su['motor_B']), 'extra pivots', 1800, 'medium', 'good', 'closed loop'],
     ['Coaxial hollow shaft', Ih(.0003), P(su['motor_A'], su['motor_B']), 'direct', 5000, 'high', 'good', 'coupling needed'],
     ['CHOSEN: both in torso, double parallelogram + spring', Ih(), P(st['motor_A'], st['motor_B']), 'rod bearings only', 3300, 'medium', 'good', 'coupling + spring, error below 2 percent'],
     ['Same without spring', Ih(), P(su['motor_A'], su['motor_B']), 'rod bearings only', 2800, 'medium', 'good', 'coupling']]
    table('actuator_design/architecture_comparison.csv', 'layout leg_inertia_kgm2 hold_heat_W_per_leg transmission_compliance extra_cost_INR_estimate machining impact_tolerance simulation'.split(), rows); return rows


def capabilities(R):
    j = R['jump']['rail']; n = j['nominal: 15 A, 0.5 ohm, 14.8 V']; W = R['wheels']; b = R['balance']['stand']; f = R['flips']; d = {round(x['drop_mm']): x for x in R['jump']['drops']}; s = R['statics']
    return [
     ['Self-balance', 'expected', f"LQR model recovers {b['max_pitch_deg']:.0f} deg pitch and a {b['max_push_Ns']:.1f} N s push with real torque limits", 'calculated'],
     ['Stand still', 'expected', f"{s['stand']['iB']:.1f} A in the knee motor, {s['stand']['copper_W_total']:.0f} W copper heat in total with the spring ({s['stand']['copper_W_total_no_spring']:.0f} W without)", 'calculated'],
     ['Roll forward and back', 'expected', f"about {W['top_speed_mps']['14.8']:.1f} m/s top speed, {W['accel_torque_limit']:.1f} m/s2", 'calculated'],
     ['Turn', 'expected', f"differential wheel torque, sideways tipping starts at {W['lateral_tip_mps2']:.1f} m/s2", 'calculated'],
     ['Variable height', 'expected', f"{1e3*R['kinematics']['total_height_min_m']:.0f} to {1e3*R['kinematics']['total_height_max_m']:.0f} mm overall height", 'calculated'],
     ['Squat', 'expected, time limited', f"deep crouch needs {s['crouch']['iB']:.1f} A in the knee motors, above the 4 A continuous rating", 'calculated'],
     ['Step (lift one leg)', 'only while rolling or for an instant', 'six joints have no hip roll, so the robot cannot shift its weight over one wheel. Single-leg stance is dynamic only', 'calculated'],
     ['Small obstacles', 'expected, small', f"{W['static_kerb_mm']:.0f} mm kerb from standstill on wheel torque alone, more with speed and leg compliance", 'calculated'],
     ['Jump', 'about 50 mm', f"{n['com_rise_mm']:.0f} mm COM rise on a vertical rail at 15 A, {j['reduced: 10 A']['com_rise_mm']:.0f} mm at 10 A. 100 mm and more is out of reach", 'simulation'],
     ['Land', 'to 100 mm drop', f"100 mm drop absorbed without hitting the knee stop ({d[100]['peak_contact_bw']:.1f} body weights), 150 mm hits the stop", 'simulation'],
     ['Disturbance recovery', 'expected, limited', f"push up to {b['max_push_Ns']:.1f} N s at the COM, uses {b['travel_m']:.1f} m of floor", 'calculated'],
     ['Front or back flip', 'not possible with Design A', f"needs {f['com_rise_needed_mm']:.0f} mm rise, the robot has {n['com_rise_mm']:.0f} mm. Simulation research task only", 'calculated'],
     ['Get up after a fall', 'not proven', 'static reach check only, see results.json. Hand restart is the plan until a policy proves otherwise', 'calculated']]


def figures(R, sweep):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True, 'grid.color': '#E3E6E8', 'axes.axisbelow': True, 'axes.edgecolor': '#8A9299', 'figure.dpi': 170})
    F = E/'figures'; F.mkdir(exist_ok=True); c1, c2, c3, ink = '#C8541B', '#2A6F97', '#7A8288', '#22282C'
    fig, ax = plt.subplots(figsize=(6.2, 3.3)); w = np.linspace(0, 125, 300)
    for V, ls in ((13.2, ':'), (14.8, '-'), (16.8, '--')): ax.plot(w, [torque('hip', imax('hip', x, V)) for x in w], color=c1, ls=ls, lw=2, label=f'leg module, {V} V')
    ax.plot(w, [torque('wheel', imax('wheel', x, 14.8)) for x in w], color=c2, lw=2, label='wheel module, 14.8 V')
    d = np.genfromtxt(E/'dynamics/jump_nominal.csv', delimiter=',', names=True); k = (d['t'] > .25) & (d['t'] < .25+R['jump']['rail']['nominal: 15 A, 0.5 ohm, 14.8 V']['push_s']); ax.plot(abs(d['wB'][k]), abs(d['tauB'][k]), color=ink, lw=1.2, label='knee motor during the jump')
    ax.axhline(torque('hip', 4), color=c3, lw=1); ax.text(124, torque('hip', 4)+.03, 'continuous, 4 A', ha='right', color=c3); ax.set(xlabel='module output speed (rad/s)', ylabel='torque (N m)', xlim=(0, 125), ylim=(0, 2.1)); ax.legend(frameon=False, fontsize=8); fig.tight_layout(); fig.savefig(F/'torque_speed.png'); plt.close(fig)
    fig, ax = plt.subplots(figsize=(6.2, 3.1)); ax.plot(1e3*sweep[:, 1], 2*sweep[:, 14], color=c3, lw=2); ax.plot(1e3*sweep[:, 1], 2*sweep[:, 11], color=c1, lw=2); ax.text(1e3*sweep[6, 1], 2*sweep[6, 14]+8, 'without knee spring', color=c3); ax.text(1e3*sweep[3, 1], 2*sweep[3, 11]+10, 'with knee spring', color=c1)
    ax.axvline(1e3*height(cfg['poses']['stand']), color=ink, lw=.8, ls=':'); ax.text(1e3*height(cfg['poses']['stand'])+1, ax.get_ylim()[1]*.92, 'stand pose'); ax.set(xlabel='overall height (mm)', ylabel='winding heat, four leg motors (W)', ylim=(0, None)); fig.tight_layout(); fig.savefig(F/'stance_heat.png'); plt.close(fig)
    fig, ax = plt.subplots(3, 1, figsize=(6.2, 5.0), sharex=True); t = d['t']-.25; ax[0].plot(t, 1e3*(d['com_z']-d['com_z'][0]), color=c1, lw=2); ax[0].plot(t, 1e3*d['wheel_clear'], color=c2, lw=1.5); ax[0].set_ylabel('height (mm)'); ax[0].legend(['centre of mass', 'wheel clearance'], frameon=False, fontsize=8)
    ax[1].plot(t, d['contact_N'], color=ink, lw=1.2); ax[1].axhline(MASS*g, color=c3, lw=.8, ls=':'); ax[1].set_ylabel('floor force (N)'); ax[2].plot(t, d['P'], color=c1, lw=1.4); ax[2].set_ylabel('bus power (W)'); ax[2].set_xlabel('time from start of push (s)'); ax[2].set_xlim(-.05, .6); fig.tight_layout(); fig.savefig(F/'jump.png'); plt.close(fig)
    ws = np.genfromtxt(E/'kinematics/workspace.csv', delimiter=',', names=True); fig, ax = plt.subplots(figsize=(4.3, 4.0)); ax.scatter(1e3*ws['wheel_x_m'], 1e3*ws['wheel_z_m'], s=2, color='#D9A58C', lw=0)
    for n, q in cfg['poses'].items():
        x, z = leg_fk(q[0], q[1]); kx, kz = -A*sin(q[0]), -A*cos(q[0]); ax.plot([0, 1e3*kx, 1e3*x], [0, 1e3*kz, 1e3*z], '-o', color=ink, ms=3, lw=1.2); ax.annotate(n, (1e3*x, 1e3*z), xytext=(8, -3), textcoords='offset points')
    ax.set_aspect('equal'); ax.set(xlabel='wheel centre x (mm)', ylabel='wheel centre z from the hip (mm)'); fig.tight_layout(); fig.savefig(F/'workspace.png'); plt.close(fig)


def main():
    R = OUT; R['revision'] = cfg['revision']; R['mass_kg'] = MASS; R['com_stand_m'] = com(cfg['poses']['stand'])[1].tolist(); R['link_mass_kg'] = {n: LINKS[n]['mass'] for n in REAL}
    R['kinematics'] = kinematics(); R['statics'], sweep = statics(); R['actuator'] = curves(); R['motor_identification'] = sizing.identify(); R['wheels'] = wheels(); R['balance'] = balance(); R['jump'] = jumping(); R['flips'] = flips(R['jump']); R['getup_static'] = getup()
    R['thermal'] = thermal(R['statics']); R['energy'] = energy(R['statics'], R['wheels']); R['gears'] = gears(); R['parts'] = small_parts(); R['architecture'] = architecture(); R['capabilities'] = capabilities(R)
    def clean(o): return {str(k): clean(v) for k, v in o.items()} if isinstance(o, dict) else [clean(v) for v in o] if isinstance(o, (list, tuple)) else o.item() if isinstance(o, np.generic) else o
    (E/'results.json').write_text(json.dumps(clean(R), indent=1)+'\n'); figures(R, sweep); return clean(R)


if __name__ == '__main__':
    R = main()
    for k in ('mass_kg', 'kinematics', 'statics', 'actuator', 'wheels', 'balance', 'flips', 'getup_static', 'thermal', 'energy', 'parts'): print(k, json.dumps(R[k], default=float)[:1500])
    for r in R['architecture']+R['capabilities']: print(r)
    for r in R['jump']['ratio_sweep']: print({k: round(v, 4) if isinstance(v, float) else v for k, v in r.items()})
    g_ = R['gears']; print({k: v for k, v in g_.items() if k not in ('at_15A', 'at_20A')}, {k: round(v, 3) for k, v in g_['at_15A'].items()})
