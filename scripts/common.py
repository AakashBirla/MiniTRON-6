"""Frames and SI geometry shared by every exporter.

Rigid URDF links: base_link and left/right thigh, shank, wheel. Auxiliary frames follow the
real mechanism (cranks, pushrods, sun and planet gears) so drawings, renders and the viewer
move as the hardware does. Each auxiliary frame is lumped into one rigid link for the
reduced-coordinate model; see OWNER.
"""
import json
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
cfg = json.loads((ROOT/'design.json').read_text())
G = cfg['geometry']
GB = cfg['gearbox']
CAD = ROOT/'CAD'
MASS = ROOT/'engineering/mass_properties/links.json'
DESC = ROOT/'robot_description'
axes = ['hip', 'knee', 'wheel']
links = ['thigh', 'shank', 'wheel']
sides = {'left': 1, 'right': -1}
RATIO = 1+GB['ring']/GB['sun']
CENTRE = (GB['sun']+GB['planet'])*GB['module_mm']/2000
REAL = ['base_link']+[f'{s}_{l}' for s in sides for l in links]
# mechanism frame -> rigid link that carries its mass in the reduced model
_OWN = {'crank': 'base_link', 'bell': 'base_link', 'rod1': 'base_link', 'rod2': 'thigh',
        'hip_sun': 'base_link', 'knee_sun': 'base_link', 'wheel_sun': 'shank',
        'hip_planet': 'thigh', 'knee_planet': 'base_link', 'wheel_planet': 'wheel'}


def owner(frame):
    if frame in REAL: return frame
    side, rest = frame.split('_', 1)
    o = _OWN[rest.rstrip('0123456789') if 'planet' in rest else rest]
    return o if o == 'base_link' else f'{side}_{o}'


def joints():
    """parent, child, joint name, axis, origin in the parent frame. All axes are +Y."""
    for side, s in sides.items():
        last = 'base_link'
        for i, (axis, link) in enumerate(zip(axes, links)):
            a = side+'_'+link
            o = np.array([0, s*(G[axis+'_y']-(G[axes[i-1]+'_y'] if i else 0)), -G[links[i-1]] if i else 0])
            yield last, a, side+'_'+axis+'_joint', axis, o
            last = a


def Ry(q):
    c, s = np.cos(q), np.sin(q)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def pins():
    """Crank pin positions (x, z) in the shin-parallel crank frame at zero angle, metres.

    lever: square to the thigh when the knee is at -knee_square_deg, trailing side.
    drive: square to the hip-to-knee-motor line when the shin angle is shin_square_deg.
    """
    r = G['crank_radius']
    k0, s0 = np.radians(G['knee_square_deg']), np.radians(G['shin_square_deg'])
    lever = Ry(k0)@np.array([-r, 0, 0])
    drive = Ry(-s0)@np.array([0, 0, r])
    return lever, drive


def fk(pose='stand', grounded=False, aux=False):
    if isinstance(pose, str): pose = cfg['poses'][pose]
    P = {'base_link': (np.eye(3), np.zeros(3))}
    Q = {}
    for i, (a, b, j, axis, o) in enumerate(joints()):
        R, t = P[a]; q = pose[i % len(pose)]; Q[j] = q
        P[b] = (R@Ry(q), t+R@o)
    if aux:
        lever, drive = pins(); xk = np.array([G['knee_motor_x'], 0, 0])
        for side, s in sides.items():
            h, k, w = (Q[f'{side}_{a}_joint'] for a in axes)
            S = Ry(h+k)
            P[side+'_bell'] = (S, np.zeros(3)); P[side+'_crank'] = (S, xk.copy())
            P[side+'_rod1'] = (np.eye(3), S@drive); P[side+'_rod2'] = (Ry(h), S@lever)
            for axis, stator, phi in (('hip', 'base_link', h), ('knee', 'base_link', h+k), ('wheel', side+'_shank', w)):
                R, t = P[stator]
                c = (P[side+'_wheel'][1]*[1, 0, 1] if axis == 'wheel' else xk if axis == 'knee' else np.zeros(3))
                P[f'{side}_{axis}_sun'] = (R@Ry(RATIO*phi), c.copy())
                for n in range(GB['planets']):
                    a = 2*np.pi*n/GB['planets']
                    d = R@Ry(phi)@np.array([CENTRE*np.cos(a), 0, CENTRE*np.sin(a)])
                    P[f'{side}_{axis}_planet{n}'] = (R@Ry(phi*(1-GB['ring']/GB['planet'])), c+d)
    if grounded:
        h = G['wheel_radius']-min(P[s+'_wheel'][1][2] for s in sides)
        P = {k: (R, t+[0, 0, h]) for k, (R, t) in P.items()}
    return P


def dump(p, d):
    p.parent.mkdir(exist_ok=True, parents=True)
    p.write_text(json.dumps(d, indent=1, default=lambda a: a.tolist() if hasattr(a, 'tolist') else str(a))+'\n')


def model():
    """{'parts': {code: ...}, 'instances': [...]} written by generate_cad.py."""
    return json.loads((CAD/'assembly/parts.json').read_text())


def splitmat():
    return json.loads(MASS.read_text())


def whole(P=None):
    P = P or fk(grounded=True)
    M = splitmat(); m = sum(l['mass'] for l in M.values())
    return m, sum((P[n][0]@np.array(l['com'])+P[n][1])*l['mass'] for n, l in M.items())/m
