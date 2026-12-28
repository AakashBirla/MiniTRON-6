"""Rigid-body statics and actuator model of MiniTRON-6 revision B. SI units, sagittal plane.

Joint space: hip h, knee k (negative when flexed), wheel w. Motor space: A = h, B = h + k, C = w.
"""
import json, sys
from math import pi, sin, cos, acos, atan2, sqrt, radians, degrees
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from common import cfg, G, GB, fk, splitmat, whole, pins, Ry, REAL, sides

A, B, RW = G['thigh'], G['shank'], G['wheel_radius']
MOT, DRV, BAT, SPR = cfg['motor'], cfg['drive'], cfg['battery'], cfg['knee_spring']
KT, RM, g = MOT['kt'], MOT['resistance'], 9.81
LINKS = splitmat(); MASS = sum(l['mass'] for l in LINKS.values())


def leg_fk(h, k): return np.array([-A*sin(h)-B*sin(h+k), -A*cos(h)-B*cos(h+k)])


def leg_ik(x, z):
    c = (x*x+z*z-A*A-B*B)/(2*A*B)
    if abs(c) > 1+1e-12: raise ValueError('outside reach')
    k = -acos(max(-1, min(1, c))); h = atan2(-x, -z)-atan2(B*sin(k), A+B*cos(k))
    return (h+pi) % (2*pi)-pi, k


def jac(h, k):
    x, z = leg_fk(h, k); return np.array([[z, -B*cos(h+k)], [-x, B*sin(h+k)]])


# ---- knee spring -----------------------------------------------------------------------
_lever = pins()[0]
def spring_len(K):
    e = Ry(-K)@_lever+[0, 0, -A]; return sqrt((e[0]-SPR['anchor_x'])**2+(e[2]+SPR['anchor_z'])**2)
_L0 = spring_len(radians(SPR['free_knee_deg']))
def spring_force(K): return max(0., SPR['preload_N']+SPR['rate_N_m']*(spring_len(K)-_L0))
def spring_torque(K, e=1e-6):
    """Knee extension torque (positive on the knee joint) at flexion K = |k|."""
    return spring_force(K)*(spring_len(K+e)-spring_len(K-e))/(2*e)


# ---- motor ------------------------------------------------------------------------------
def kt_eff(i): return KT*(1-MOT['saturation_at_20A']*(abs(i)/20)**2)
def torque(axis, i): d = DRV[axis]; return i*kt_eff(i)*d['ratio']*d['efficiency']
def current(axis, tau):
    d = DRV[axis]; i = abs(tau)/(KT*d['ratio']*d['efficiency'])
    for _ in range(8): i = abs(tau)/(kt_eff(i)*d['ratio']*d['efficiency'])
    return i
def imax(axis, w, V):
    """Current limit at joint-side motor speed w while motoring."""
    d = DRV[axis]; return max(0., min(d['peak_A'], (V-KT*abs(w)*d['ratio'])/RM))
def sag(P, V0=BAT['nominal_V']):
    det = V0*V0-4*BAT['resistance']*P
    return .5*(V0+sqrt(det)) if det > 0 else V0/2


# ---- statics ------------------------------------------------------------------------------
def frames(q, pitch=0.):
    """World frames with both wheel centres at x = 0, z = RW."""
    F = fk(q); R0 = Ry(pitch); w = F['left_wheel'][1]*[1, 0, 1]
    return {n: (R0@R, R0@(t-w)+[0, 0, RW]) for n, (R, t) in F.items()}


def com(q, pitch=0., links=REAL):
    F = frames(q, pitch); m = sum(LINKS[l]['mass'] for l in links)
    return m, sum(LINKS[l]['mass']*(F[l][0]@np.array(LINKS[l]['com'])+F[l][1]) for l in links)/m


def inertia(q, pitch=0.):
    F = frames(q, pitch); M, c = com(q, pitch); J = np.zeros((3, 3))
    for l in REAL:
        R, t = F[l]; d = R@np.array(LINKS[l]['com'])+t-c; m = LINKS[l]['mass']
        J += R@np.array(LINKS[l]['inertia'])@R.T+m*(d@d*np.eye(3)-np.outer(d, d))
    return J


def trim(q):
    """Body pitch that puts the whole-robot COM over the axle."""
    _, c = com(q); return atan2(-c[0], c[2]-RW)


def static(q, spring=True, accel=0.):
    """Per-leg joint and motor torques for quasi-static support, body trimmed. accel adds to gravity."""
    p = trim(q); F = frames(q, p); a = g+accel; M, _ = com(q, p); N = M*a/2; out = {}
    foot = np.array([0., 0., 0.])
    def about(o, subs):
        # torque about +Y the joint must apply to the distal chain
        t = -((foot-o)[2]*0-(foot-o)[0]*N)
        for l in subs:
            r = F[l][0]@np.array(LINKS[l]['com'])+F[l][1]-o; t += -(-r[0]*(-LINKS[l]['mass']*a))
        return t
    hip = about(F['left_thigh'][1], ['left_thigh', 'left_shank', 'left_wheel']); knee = about(F['left_shank'][1], ['left_shank', 'left_wheel'])
    s = spring_torque(-q[1]) if spring else 0.
    knee_m = knee-s
    out.update(pitch=p, N=N, hip=hip, knee=knee, spring=s, motor_B=knee_m, motor_A=hip-knee_m)
    out['i_A'], out['i_B'] = current('hip', out['motor_A']), current('knee', out['motor_B'])
    out['P_A'], out['P_B'] = out['i_A']**2*RM, out['i_B']**2*RM
    return out


def height(q): F = frames(q, 0.); return F['base_link'][1][2]+G['top']
