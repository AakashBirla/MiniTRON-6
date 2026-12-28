"""Two MuJoCo models from the same data: the reduced serial tree and the real closed-loop linkage.

reduced      hip and knee are independent hinges; motor torques map as tau_hip = A + B, tau_knee = B.
closed loop  motor A turns the thigh, motor B turns a crank; bell crank and two pushrods close through
             equality constraints exactly as in the hardware.
"""
from xml.etree import ElementTree as E
from geometry import *

FR = '{:.8g}'
def st(v): return ' '.join(FR.format(float(a)) for a in np.ravel(v))
def add(p, tag, **kw): return E.SubElement(p, tag, {k.rstrip('_'): (v if isinstance(v, str) else st(v)) for k, v in kw.items()})


def build(loop, diagonal=False):
    """diagonal=True puts the motor B rotor inertia and drag on the knee joint, as PhysX must."""
    M = json.loads(MASS.with_name('links_closed_loop.json').read_text()) if loop else splitmat()
    vis = json.loads((DESC/('config/visuals_closed_loop.json' if loop else 'config/visuals.json')).read_text())
    r = E.Element('mujoco', model='MiniTRON6'+('_closed_loop' if loop else '_reduced'))
    add(r, 'compiler', angle='radian', balanceinertia='true', meshdir='../meshes/visual', autolimits='true')
    o = add(r, 'option', timestep=.0005 if loop else .001, integrator='implicitfast', cone='elliptic')
    asset = add(r, 'asset'); w = add(r, 'worldbody')
    add(asset, 'texture', type='skybox', builtin='gradient', rgb1='.95 .96 .97', rgb2='.75 .8 .85', width='64', height='64')
    add(asset, 'material', name='floor', rgba='.86 .87 .88 1')
    add(w, 'light', pos='1 1 3', dir='-.3 -.3 -1'); add(w, 'geom', name='floor', type='plane', size='6 6 .1', material='floor', friction=[cfg['contact']['mu'], .005, .0001])
    mot = cfg['motor']; dr = cfg['drive']; lim = cfg['limits']
    S = fk('stand', True, True); nodes = {}
    def body(parent, name, pos):
        b = add(parent, 'body', name=name, pos=pos); d = M[name]; nodes[name] = b
        J = np.array(d['inertia'])
        add(b, 'inertial', pos=d['com'], mass=d['mass'], fullinertia=[J[0, 0], J[1, 1], J[2, 2], J[0, 1], J[0, 2], J[1, 2]])
        for n in vis[name]:
            add(asset, 'mesh', name=n, file=n+'.stl')
            add(b, 'geom', type='mesh', mesh=n, contype='0', conaffinity='0', group='2', rgba=[int(n[i:i+2], 16)/255 for i in range(len(n)-6, len(n), 2)]+[1])
        if name in REAL:
            for k, (kind, at, size) in enumerate(collision(name)):
                sz = np.array(size)/2 if kind == 'box' else [size[0], size[1]/2]
                add(b, 'geom', name=f'{name}_col{k}', type=kind, pos=at, size=sz, quat='1 0 0 0' if kind == 'box' else '.70710678 .70710678 0 0', group='3',
                    contype='1', conaffinity='2' if name != 'x' else '1', friction=[cfg['contact']['mu'], .005, .0001])
        return b
    base = body(w, 'base_link', S['base_link'][1]); base.set('childclass', 'robot')
    df = E.Element('default'); r.insert(2, df); dc = add(df, 'default', class_='robot'); add(dc, 'joint', limited='auto')
    w.find('geom').set('contype', '2'); w.find('geom').set('conaffinity', '1')
    base.insert(0, E.Element('freejoint', name='root')); add(base, 'site', name='imu', pos=G['imu'], size='.004')
    arm = {a: mot['inertia']*dr[a]['ratio']**2 for a in axes}
    lever, drive = pins(); L = G['thigh']
    for a, b, name, axis, off in joints():
        q0 = cfg['poses']['stand'][axes.index(axis)]
        n = body(nodes[a], b, off)
        # reduced model: the diagonal part of the coupled rotor inertia (exact coupling is only in the loop model)
        kw = dict(name=name, type='hinge', axis='0 1 0', damping=dr[axis]['damping'] if diagonal or axis != 'knee' else 1e-5,
                  frictionloss=dr[axis]['friction'] if diagonal or axis != 'knee' else 0., armature=arm[axis] if diagonal or axis != 'knee' else 0.)
        if lim[axis]: kw['range'] = lim[axis]
        n.insert(0, E.Element('joint', {k: v if isinstance(v, str) else st(v) for k, v in kw.items()}))
    eq = None
    if loop:
        eq = add(r, 'equality')
        for s, sg in sides.items():
            y = sg*(.0713-0)
            c = body(base, s+'_crank', [G['knee_motor_x'], 0, 0]); add(c, 'joint', name=s+'_crank_joint', type='hinge', axis='0 1 0', damping=dr['knee']['damping'], frictionloss=dr['knee']['friction'], armature=arm['knee'])
            b = body(base, s+'_bell', [0, 0, 0]); add(b, 'joint', name=s+'_bell_joint', type='hinge', axis='0 1 0', damping=1e-5)
            q = body(b, s+'_rod1', drive); add(q, 'joint', name=s+'_rod1_joint', type='hinge', axis='0 1 0', damping=1e-6)
            p = body(b, s+'_rod2', lever); add(p, 'joint', name=s+'_rod2_joint', type='hinge', axis='0 1 0', damping=1e-6)
            add(q, 'site', name=s+'_rod1_end', pos=[G['knee_motor_x'], y, 0], size='.003'); add(c, 'site', name=s+'_crank_pin', pos=[*drive[:1], y, drive[2]], size='.003')
            add(p, 'site', name=s+'_rod2_end', pos=[0, y, -L], size='.003'); add(nodes[s+'_shank'], 'site', name=s+'_lever_pin', pos=[lever[0], y-sg*G['knee_y'], lever[2]], size='.003')
            ref = dict(solref='.002 1', solimp='.98 .999 .0005')
            add(eq, 'connect', name=s+'_loop1', site1=s+'_rod1_end', site2=s+'_crank_pin', **ref)
            add(eq, 'connect', name=s+'_loop2', site1=s+'_rod2_end', site2=s+'_lever_pin', **ref)
    # knee spring: a real two-point spring in the loop model and in the reduced model alike
    ks = cfg['knee_spring']; t = add(r, 'tendon')
    l0 = spring_length(np.radians(ks['free_knee_deg'])) - ks['preload_N']/ks['rate_N_m']
    for s, sg in sides.items():
        add(nodes[s+'_thigh'], 'site', name=s+'_spring_top', pos=[ks['anchor_x'], sg*(.0553-G['hip_y']), -ks['anchor_z']], size='.002')
        add(nodes[s+'_shank'], 'site', name=s+'_spring_end', pos=[lever[0], sg*(.0553-G['knee_y']), lever[2]], size='.002')
        sp = add(t, 'spatial', name=s+'_knee_spring', stiffness=ks['rate_N_m'], springlength=[0, l0], width='.004', rgba='.6 .65 .7 1')
        add(sp, 'site', site=s+'_spring_top'); add(sp, 'site', site=s+'_spring_end')
    act = add(r, 'actuator')
    for s in sides:
        for axis in axes:
            j = f'{s}_{axis}_joint'; e = dr[axis]['effort']
            if axis == 'knee' and loop: j = s+'_crank_joint'
            if axis == 'knee' and not loop:
                # motor B acts on hip and knee together
                ex = {} if diagonal else dict(armature=arm['knee'], damping=dr['knee']['damping'], frictionloss=dr['knee']['friction'])
                f = add(t, 'fixed', name=s+'_shin_angle', **ex); add(f, 'joint', joint=s+'_hip_joint', coef='1'); add(f, 'joint', joint=s+'_knee_joint', coef='1')
                add(act, 'motor', name=f'{s}_knee_motor', tendon=s+'_shin_angle', ctrlrange=[-e, e])
            else: add(act, 'motor', name=f'{s}_{axis}_motor', joint=j, ctrlrange=[-e, e])
    sn = add(r, 'sensor'); add(sn, 'framequat', objtype='site', objname='imu'); add(sn, 'gyro', site='imu'); add(sn, 'accelerometer', site='imu')
    # standing keyframe; free bodies of the loop start in their closed positions
    h, k, _ = cfg['poses']['stand']; qv = [*S['base_link'][1], 1, 0, 0, 0]
    for s in sides:
        qv += [h, k, 0.]
    if loop:
        for s in sides: qv += [h+k, h+k, -(h+k), -k]
    key = add(r, 'keyframe'); add(key, 'key', name='stand', qpos=qv)
    E.indent(r); (DESC/'mjcf').mkdir(exist_ok=True)
    fn = DESC/'mjcf'/('MiniTRON6_closed_loop.xml' if loop else 'MiniTRON6_reduced_diagonal.xml' if diagonal else 'MiniTRON6_reduced.xml')
    fn.write_text('<!-- Generated by scripts/generate_mjcf.py -->\n'+E.tostring(r, encoding='unicode')+'\n'); return fn


def spring_length(K):
    """Anchor to lever pin distance at knee angle magnitude K (rad), metres."""
    lever, _ = pins(); e = Ry(-K)@lever+[0, 0, -G['thigh']]
    return float(np.hypot(e[0]-cfg['knee_spring']['anchor_x'], e[2]+cfg['knee_spring']['anchor_z']))


if __name__ == '__main__':
    import mujoco
    for l, dg in ((False, False), (False, True), (True, False)):
        f = build(l, dg); m = mujoco.MjModel.from_xml_path(str(f)); d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0); mujoco.mj_forward(m, d)
        print(f.name, 'bodies', m.nbody, 'dof', m.nv, 'mass', round(sum(m.body_mass), 4), 'constraint residual mm', round(1e3*float(np.abs(d.efc_pos[:m.neq*3]).max()), 6) if l else '-')
