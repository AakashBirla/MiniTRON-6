"""Starting gains for mt6_balance.h from a planar wheeled-inverted-pendulum model of design.json.
Run: .venv/bin/python electronics/firmware/tools/lqr_gains.py"""
import sys
from math import atan2
from pathlib import Path
import numpy as np
from scipy.linalg import solve_discrete_are, expm
sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[3]; sys.path.insert(0, str(ROOT/'scripts'))
from common import cfg, G, fk, splitmat

g, r, DT = 9.81, G['wheel_radius'], 1/400
N, J = cfg['drive']['wheel']['ratio'], cfg['motor']['inertia']


def gains(pose):
    L = splitmat(); F = fk(pose); axle = F['left_wheel'][1]*[1, 0, 1]
    up = [n for n in L if 'wheel' not in n]; wh = [n for n in L if 'wheel' in n]
    m = sum(L[n]['mass'] for n in up); c = sum(L[n]['mass']*(F[n][0]@np.array(L[n]['com'])+F[n][1]) for n in up)/m
    l = np.hypot(*(c-axle)[[0, 2]]); I = 0.
    for n in up:
        R, t = F[n]; d = (R@np.array(L[n]['com'])+t-c)[[0, 2]]; I += (R@np.array(L[n]['inertia'])@R.T)[1, 1]+L[n]['mass']*d@d
    mw = sum(L[n]['mass'] for n in wh); Iw = sum(L[n]['inertia'][1][1] for n in wh)+2*J*N*N
    M = np.array([[m+mw+Iw/r/r, m*l], [m*l, I+m*l*l]]); Mi = np.linalg.inv(M)
    A = np.zeros((4, 4)); B = np.zeros((4, 1)); A[0, 1] = A[2, 3] = 1                  # x, v, pitch, rate
    A[[1, 3], 2] = Mi@[0, m*g*l]; B[[1, 3], 0] = Mi@[1/r, -1]
    E = expm(np.block([[A, B], [np.zeros((1, 5))]])*DT); Ad, Bd = E[:4, :4], E[:4, 4:]
    Q, Rr = np.diag([8., 12., 60., .6]), np.array([[6.]])
    P = solve_discrete_are(Ad, Bd, Q, Rr); K = np.linalg.solve(Rr+Bd.T@P@Bd, Bd.T@P@Ad)[0]
    poles = np.log(np.linalg.eigvals(Ad-Bd@K[None]))/DT
    return m, l, I, -K, poles, atan2((c-axle)[0], (c-axle)[2])


if __name__ == '__main__':
    for p in ('stand', 'crouch', 'extend'):
        m, l, I, K, s, lean = gains(p)
        print(f'{p:7s} mass on the axle {m:.2f} kg, height {l:.3f} m, inertia {I*1e3:.1f} g m2, mass ahead of the axle by {lean:+.3f} rad: '
              f'position {K[0]:.2f}  speed {K[1]:.2f}  pitch {K[2]:.2f}  pitch_rate {K[3]:.2f}  slowest pole {max(s.real):.1f} 1/s')
