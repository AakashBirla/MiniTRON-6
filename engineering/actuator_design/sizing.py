"""Actuator sizing: motor identification from the vendor test table, reduction ratio
sweep, saturated jump and landing simulation, thermal hold, and planetary gear stress.

Units are SI unless a name says otherwise. Nothing here is a hardware measurement.
Run:  python sizing.py
"""
from pathlib import Path
from math import pi, sin, cos, radians, sqrt, tan, acos
import csv, json
import numpy as np
D = json.loads((Path(__file__).resolve().parents[2]/'design.json').read_text()); SP = D['knee_spring']

HERE = Path(__file__).resolve().parent
g = 9.81
KV = float(D['motor']['kv'])
KT = 60/(2*pi*KV)          # equivalent-DC torque constant, N m/A


def identify():
    """Bound the winding resistance from the vendor propeller table (14 V, 1665 propeller).

    Only the last row can be read as a DC operating point (full throttle). It contains ESC,
    lead and iron losses, so it is an upper bound, not a winding measurement.
    """
    d = np.array([[float(v) for v in r.values()] for r in csv.DictReader(open(HERE/'vendor_motor_test.csv'))])
    w, I = d[-1, 3]*2*pi/60, d[-1, 1]
    return dict(kt_dc=KT, back_emf_V=w*KT, R_upper_bound=(14-w*KT)/I, shaft_W=(14-(14-w*KT))*I,
                efficiency_full_throttle=w*KT/14)


class Knee:
    """Extension spring between the thigh and the shin lever pin, parallel to the main rod."""
    r = SP['lever_radius']; k0 = radians(D['geometry']['knee_square_deg']); L = D['geometry']['thigh']   # lever radius, knee angle with lever square to thigh, link
    def __init__(s, T0=SP['preload_N'], rate=SP['rate_N_m'], free=radians(SP['free_knee_deg'])):
        s.T0, s.rate, s.free = T0, rate, free
        s.l0 = s.length(free)
    def geom(s, K):                              # K = |knee angle|
        a = K-s.k0                               # lever swing away from square
        x, z = -s.r*cos(a), -s.L-s.r*sin(a)      # pin in the thigh frame, thigh runs along -z
        return x, z
    def length(s, K, top=.045):
        x, z = s.geom(K); return sqrt((x-SP['anchor_x'])**2+(z+top)**2)
    def tension(s, K): return max(0, s.T0+s.rate*(s.length(K)-s.l0))
    def torque(s, K, e=1e-5):                    # extension torque, from the energy gradient
        return s.tension(K)*(s.length(K+e)-s.length(K-e))/(2*e)


class Robot:
    """Symmetric two-leg vertical model. Wheel stays under the hip, |knee| = 2 beta.

    body=True : both leg motors in the torso, motors see thigh and shin absolute angles (beta each).
    body=False: knee motor rides on the thigh and alone carries the vertical load at 2 beta.
    """
    L = .15; mass = 3.594; unsprung = .80        # kg, both wheels, wheel actuators and lower shins (overwritten from CAD by analyse.py)
    R = D['motor']['resistance']; J = D['motor']['inertia']; eta = D['drive']['hip']['efficiency']               # ohm (upper bound), rotor kg m2, gearbox efficiency
    V0 = 14.8; Rb = .055; aux = 8.0              # V, ohm pack+loom, W electronics
    body = True; spring = None
    def __init__(s, **k):
        s.__dict__.update(k)
    def kt(s, i):                                # saturation allowance, engineering estimate
        return KT*(1 - .10*min(1, (abs(i)/20)**2))
    def torque(s, w_joint, N, Imax, Vbus):
        w = abs(w_joint)*N
        i = max(0, min(Imax, (Vbus - KT*w)/s.R))
        return i*s.kt(i)*N*s.eta, i
    def sp(s, b): return s.spring.torque(2*b) if s.spring else 0.
    def hold(s, beta, N):
        """Static current of the loaded motor(s): torque per motor is F L sin(beta) in both layouts."""
        t = (s.mass-s.unsprung)*g/2*s.L*sin(beta) - s.sp(beta)
        i = abs(t)/(KT*N*s.eta)
        return t, i, i*i*s.R
    def jump(s, N, Imax, b0=radians(58), b1=radians(12), dt=4e-5):
        """Bang-bang extension from rest. Returns whole-robot COM rise after takeoff."""
        ms = s.mass-s.unsprung; b, bd, t, E, V = b0, 0., 0., 0., s.V0
        n = 2 if s.body else 1                   # loaded motors per leg
        gear = 1 if s.body else 2                # motor-side joint speed per beta speed
        pk = dict(P=0, i=0, w=0, V=V)
        while True:
            tau, i = s.torque(gear*bd, N, Imax, V)
            Jr = 2*n*s.J*(gear*N)**2
            M = ms*(2*s.L*sin(b))**2 + Jr
            Q = -2*n*gear*tau - 4*s.sp(b) + ms*g*2*s.L*sin(b)
            bdd = (Q - ms*(2*s.L)**2*sin(b)*cos(b)*bd**2)/M
            zdd = -2*s.L*(cos(b)*bd**2 + sin(b)*bdd)
            grf = ms*(g+zdd) + s.unsprung*g
            v = -2*s.L*sin(b)*bd
            if t > 0 and (grf <= 0 or b <= b1): break
            if t > 1 or (t > .02 and v < 1e-3): return dict(h=0, t=t, v=0, grf=0, ok=False, **pk, heat=E)
            pe = 2*n*(tau*gear*abs(bd)/s.eta + i*i*s.R) + s.aux
            V = .5*(s.V0 + sqrt(max(0, s.V0**2-4*s.Rb*pe)))
            E += i*i*s.R*dt
            pk = dict(P=max(pk['P'], pe), i=max(pk['i'], i), w=max(pk['w'], gear*abs(bd)), V=min(pk['V'], V))
            bd += bdd*dt; b += bd*dt; t += dt
        vc = v*ms/s.mass                         # wheels are picked up inelastically
        return dict(h=vc**2/(2*g), t=t, v=vc, grf=grf, ok=True, **pk, heat=E)
    def land(s, N, Imax, b0=radians(15), b1=radians(62)):
        """Free-fall height that saturated legs stop within the stroke (energy balance, no wheel impact loss)."""
        ms = s.mass-s.unsprung
        beta = np.linspace(b0, b1, 200)
        tau = Imax*s.kt(Imax)*N/s.eta            # gearbox friction helps when back-driven
        W = 4*tau*(b1-b0) + np.trapezoid([4*s.sp(b) for b in beta], beta) - ms*g*2*s.L*(cos(b0)-cos(b1))
        return max(0, W/(ms*g))


# Lewis form factor, 20 deg full depth, load near pitch point (standard table, interpolated)
_Y = np.array([[10,.201],[11,.226],[12,.245],[13,.261],[14,.276],[15,.289],[16,.295],[17,.302],[18,.308],[20,.320],
               [22,.330],[24,.337],[26,.344],[28,.352],[30,.358],[34,.371],[38,.383],[45,.399],[50,.408],[60,.421],[75,.433],[100,.446]])
def lewis(z): return float(np.interp(z, _Y[:, 0], _Y[:, 1]))


def planetary(S, P, mod=1.0, b=12.0, n=3, Imax=20., E_p=2.2e9, share=1.15, backlash=.18, tip=1.):
    """Fixed-ring single stage. b, mod, backlash in mm. Returns ratio, geometry and tooth loads."""
    R = S+2*P
    assert (S+R) % n == 0, 'planet phasing'
    assert (S+P)*sin(pi/n) > P+2, 'neighbouring planets collide'
    N = 1+R/S
    T = Imax*KT*.9
    Ft = T/(S*mod/2000)/n*share
    s_b = lambda z: Ft/(b*mod*lewis(z))          # MPa
    # Hertz line contact at the pitch point, steel sun on polymer planet
    phi = radians(20); rs, rp = S*mod/2*sin(phi), P*mod/2*sin(phi)
    E = 1/((1-.35**2)/E_p + (1-.3**2)/206e9)
    hz = sqrt(Ft/cos(phi)/(b*1e-3)*E/pi*(1/rs+1/rp)*1e3)/1e6
    inv = lambda a: tan(a)-a
    def contact(z1, z2, internal=False, h1=1., h2=1.):
        r1, r2 = z1*mod/2, z2*mod/2                  # h1, h2: addendum in modules
        a1 = sqrt((r1+h1*mod)**2-(r1*cos(phi))**2)
        if internal:
            a2 = sqrt((r2-h2*mod)**2-(r2*cos(phi))**2); s = a1-a2+(r2-r1)*sin(phi)
        else:
            a2 = sqrt((r2+h2*mod)**2-(r2*cos(phi))**2); s = a1+a2-(r1+r2)*sin(phi)
        return s/(pi*mod*cos(phi))
    ring_pd = R*mod
    return dict(S=S, P=P, R=R, module=mod, face_mm=b, ratio=N, centre_mm=(S+P)*mod/2, ring_pd_mm=ring_pd,
                housing_od_mm=ring_pd+2*(1.25*mod)+2*3.0, tooth_N=Ft, sun_MPa=s_b(S), planet_MPa=s_b(P),
                ring_MPa=s_b(R), hertz_MPa=hz, contact_ratio_sun=contact(S, P, h2=tip), contact_ratio_ring=contact(P, R, True, h1=tip),
                backlash_deg=backlash/(ring_pd/2)*180/pi*1.0*2,
                planet_pin_N=2*Ft, rpm_planet_rel=P and S/P)


def main():
    out = {'motor_identification': identify()}
    print(json.dumps(out, indent=1))
    rows = []
    layouts = {'thigh motor': Robot(body=False), 'body motors': Robot(), 'body motors + spring': Robot(spring=Knee())}
    for name, rob in layouts.items():
        print(f'\n{name}: hold per loaded motor at beta 15/33/45 deg, jump and landing')
        for N in (5, 5.5, 6, 6.55, 7, 8):
            for I in (12, 15, 18, 20):
                j = rob.jump(N, I); h = [rob.hold(radians(x), N) for x in (15, 33, 45)]
                r = dict(layout=name, ratio=N, peak_A=I, jump_mm=1e3*j['h'], v_takeoff=j['v'], push_s=j['t'], peak_W=j['P'],
                         motor_rpm=j['w']*N*30/pi, bus_min_V=j['V'], landing_mm=1e3*rob.land(N, I), motor_heat_J=j['heat'],
                         **{f'hold{d}_{u}': h[n][m] for n, d in enumerate((15, 33, 45)) for m, u in ((1, 'A'), (2, 'W'))})
                rows.append(r)
                if N in (5.5, 6, 7): print(f"N{N:<4} {I:3}A jump {r['jump_mm']:4.0f} mm v {r['v_takeoff']:4.2f} t {r['push_s']:5.3f} P {r['peak_W']:4.0f} W rpm {r['motor_rpm']:5.0f} Vmin {r['bus_min_V']:4.1f} land {r['landing_mm']:4.0f} | hold " + ' '.join(f"{a[1]:4.1f}A/{a[2]:4.1f}W" for a in h))
    k = Knee()
    print('\nSpring torque / gravity torque, N m')
    for b in (6, 15, 25, 33, 45, 58): print(b, round(k.torque(radians(2*b)), 3), round((3.2-.75)*g/2*.15*sin(radians(b)), 3), 'T', round(k.tension(radians(2*b)), 1), 'len', round(k.length(radians(2*b))*1e3, 1))
    print('\nPlanetary candidates at 20 A')
    for S, P, m, b in ((11, 22, 1, 12), (12, 21, 1, 12), (12, 24, 1, 12), (11, 25, 1, 12), (12, 30, .8, 12), (10, 23, 1, 12), (12, 36, .5, 10)):
        p = planetary(S, P, m, b)
        print(' '.join(f'{k}={v:.3g}' for k, v in p.items()))
    return out, rows


if __name__ == '__main__':
    main()
