"""Vertical-rail jump and drop tests in MuJoCo with the saturated drive model.

The torso is held upright by a stiff rail (x, pitch, roll, yaw locked), so this measures what the
legs, motors, battery and spring can deliver. It is NOT a free-standing jump: a real robot also has
to balance, and no policy exists yet. Contact, linkage coupling, bus sag, copper limits and the
torque constant droop are included. Gear backlash and housing flex are not.
"""
import json
from model import *
import mujoco

M = mujoco.MjModel.from_xml_path(str(ROOT/'robot_description/mjcf/MiniTRON6_reduced.xml')); M.opt.timestep = .0005
S = ('left', 'right'); IDS = {(s, a): M.actuator(f'{s}_{a}_motor').id for s in S for a in ('hip', 'knee', 'wheel')}
QA = {(s, a): M.jnt_qposadr[M.joint(f'{s}_{a}_joint').id] for s in S for a in ('hip', 'knee', 'wheel')}
VA = {(s, a): M.jnt_dofadr[M.joint(f'{s}_{a}_joint').id] for s in S for a in ('hip', 'knee', 'wheel')}
FLOOR = M.geom('floor').id; WH = [i for i in range(M.ngeom) if M.geom(i).name.endswith('wheel_col0')]


def sim(q0, control, T, V0=BAT['nominal_V'], R=RM, z0=None, Imax=None, spring=1., wrench=None):
    m = M; d = mujoco.MjData(m); st = m.tendon_stiffness.copy()
    if spring != 1: m.tendon_stiffness[:] = st*spring
    arm = m.dof_armature.copy(); m.dof_armature[[0, 1, 3, 4, 5]] = 1e5
    F = fk(q0); w = F['left_wheel'][1]
    d.qpos[:] = 0; d.qpos[0] = -w[0]; d.qpos[2] = RW-w[2]+(z0 or 0); d.qpos[3] = 1
    for s in S:
        for a, v in zip(('hip', 'knee', 'wheel'), q0): d.qpos[QA[s, a]] = v
    mujoco.mj_forward(m, d); V = V0; I = {k: 0. for k in IDS}; tr = []; f6 = np.zeros(6); heat = 0.; Emech = 0.
    tau_e = .003                                             # current loop and command delay, s
    for n in range(int(T/m.opt.timestep)):
        t = d.time; cmd = control(t, d); P = 0.
        for s in S:
            wh, wk, ww = (d.qvel[VA[s, a]] for a in ('hip', 'knee', 'wheel')); spd = {'hip': wh, 'knee': wh+wk, 'wheel': ww}
            for a in ('hip', 'knee', 'wheel'):
                lim = DRV[a]['peak_A'] if Imax is None else min(Imax, DRV[a]['peak_A'])
                ic = float(np.clip(cmd[s, a], -lim, lim)); I[s, a] += (ic-I[s, a])*(1-np.exp(-m.opt.timestep/tau_e)); i = I[s, a]
                emf = KT*spd[a]*DRV[a]['ratio']; room = (.95*V-np.sign(i)*emf)/R          # 95 % modulation
                i = float(np.clip(i, -max(0, room), max(0, room))); N_, eta = DRV[a]['ratio'], DRV[a]['efficiency']
                drv = i*kt_eff(i)*N_
                d.ctrl[IDS[s, a]] = drv*(eta if i*spd[a] >= 0 else 1/eta if abs(drv) < 3 else 1)
                P += i*emf+i*i*R; heat += i*i*R*m.opt.timestep; Emech += max(0, i*emf)*m.opt.timestep
        V = sag(max(0, P)+8, V0); mujoco.mj_step(m, d)
        if wrench is not None:                               # joint reactions on the left leg, about each joint, in the child frame
            mujoco.mj_rnePostConstraint(m, d); row = [d.time]
            for body in ('left_thigh', 'left_shank', 'left_wheel'):
                i_ = M.body(body).id; X = d.xmat[i_].reshape(3, 3); f_ = d.cfrc_int[i_]; o = d.subtree_com[m.body_rootid[i_]]
                row += list(X.T@f_[3:])+list(X.T@(f_[:3]+np.cross(o-d.xpos[i_], f_[3:])))
            wrench.append(row)
        fn = 0.
        for c in range(d.ncon):
            if d.contact[c].geom1 == FLOOR or d.contact[c].geom2 == FLOOR: mujoco.mj_contactForce(m, d, c, f6); fn += f6[0]
        tr.append([t, d.qpos[2], d.subtree_com[0][2], 0., fn, min(d.geom_xpos[i][2] for i in WH)-RW, d.qpos[QA['left', 'hip']], d.qpos[QA['left', 'knee']],
                   d.ctrl[IDS['left', 'hip']], d.ctrl[IDS['left', 'knee']], I['left', 'hip'], I['left', 'knee'], P, V, d.qvel[VA['left', 'hip']], d.qvel[VA['left', 'hip']]+d.qvel[VA['left', 'knee']]])
    m.tendon_stiffness[:] = st; m.dof_armature[:] = arm
    return np.array(tr), heat, Emech
COL = 't base_z com_z _ contact_N wheel_clear hip knee tauA tauB iA iB P V wA wB'.split()


def pd(d, target, kp=9., kd=.25, ff=(0., 0.)):
    """Motor-space PD in ampere on thigh angle A and shin angle B."""
    out = {}
    for s in S:
        h, k = d.qpos[QA[s, 'hip']], d.qpos[QA[s, 'knee']]; vh, vk = d.qvel[VA[s, 'hip']], d.qvel[VA[s, 'knee']]
        c = KT*DRV['hip']['ratio']*DRV['hip']['efficiency']
        out[s, 'hip'] = (kp*(target[0]-h)-kd*vh+ff[0])/c; out[s, 'knee'] = (kp*(target[0]+target[1]-h-k)-kd*(vh+vk)+ff[1])/c; out[s, 'wheel'] = -.4*d.qvel[VA[s, 'wheel']]
    return out


def jump(depth='crouch', stop=.30, **kw):
    """Settle in a crouch, full-current extension, tuck in flight, land with PD."""
    q0 = list(cfg['poses'][depth]) if isinstance(depth, str) else list(depth); st = {'phase': 0, 't0': None}
    ff = static(q0); land = [.55, -1.2]
    def control(t, d):
        h, k = d.qpos[QA['left', 'hip']], d.qpos[QA['left', 'knee']]
        if t < .25: return pd(d, q0, 14, .35, (ff['motor_A'], ff['motor_B']))
        if st['phase'] == 0:
            if k > -stop*2 or (t > .8): st['phase'] = 1; st['t0'] = t
            else:
                c = {}
                for s in S: c[s, 'hip'], c[s, 'knee'], c[s, 'wheel'] = -99., 99., 0.
                return c
        dt = t-st['t0']
        return pd(d, [.95, -1.9] if dt < .075 else land, 7 if dt < .075 else 6, .16 if dt < .075 else .22, (0, 0))
    tr, heat, E = sim(q0, control, .95, **kw); t = tr[:, 0]
    # longest contact-free interval after the push starts (a short contact flicker is not flight)
    air = np.r_[False, (tr[:, 4] < .5) & (t > .27), False]; edge = np.flatnonzero(np.diff(air.astype(int))); runs = edge.reshape(-1, 2)
    a, b = max(runs, key=lambda x: x[1]-x[0]) if len(runs) else (0, 0); b = min(b, len(t)-1)
    r = dict(took_off=bool((b-a)*M.opt.timestep > .03))
    if r['took_off']:
        vz = (tr[a+2, 2]-tr[a, 2])/(2*M.opt.timestep); r.update(takeoff_mps=vz, ballistic_rise_mm=1e3*vz*vz/2/g,
            push_s=t[a]-.25, flight_s=t[b]-t[a], com_rise_mm=1e3*(tr[a:b, 2].max()-tr[a, 2]), wheel_clearance_mm=1e3*tr[a:b, 5].max(), body_rise_mm=1e3*(tr[:, 1].max()-tr[a, 1]),
            landing_peak_N=tr[b:, 4].max(), landing_peak_A=float(np.abs(tr[b:, 10:12]).max()))
        push = (t >= .25) & (t <= t[a]); r.update(peak_bus_W=tr[push, 12].max(), min_bus_V=tr[push, 13].min(), peak_grf_N=tr[push, 4].max(), peak_motor_rad_s=np.abs(tr[push, 14:16]).max()*DRV['hip']['ratio'], peak_joint_A=float(np.abs(tr[push, 10:12]).max()))
    r['motor_heat_J_total'] = heat; return r, tr


def drop(h, kp=6., kd=.22, wrench=None):
    """Release from wheel height h (m) with legs at landing pose."""
    q0 = [.42, -.92, 0]; ff = static([.62, -1.33, 0])
    tr, heat, _ = sim(q0, lambda t, d: pd(d, [.55, -1.2], kp, kd, (ff['motor_A'], ff['motor_B'])), .6, z0=h, wrench=wrench)
    knee = -tr[:, 7]; low = G['wheel_radius']+(tr[:, 1]-tr[:, 5]).min()*0
    return dict(drop_mm=1e3*h, peak_contact_N=tr[:, 4].max(), peak_contact_bw=tr[:, 4].max()/(MASS*g), max_knee_flex_deg=degrees(knee.max()), peak_A=float(np.abs(tr[:, 10:12]).max()),
                peak_tau_motor=float(np.abs(tr[:, 8:10]).max()), body_min_z=tr[:, 1].min(), bottomed=bool(knee.max() > -cfg['limits']['knee'][0]-.03)), tr


def main():
    out = {'note': 'vertical rail simulation, no balance control, no hardware data', 'cases': {}}
    for name, kw in {'nominal: 15 A, 0.5 ohm, 14.8 V': {}, 'optimistic: 15 A, 0.25 ohm, 16.8 V': dict(R=.25, V0=16.8), 'pessimistic: 12 A, 0.5 ohm, 13.2 V': dict(Imax=12., V0=13.2),
                     'no knee spring': dict(spring=0.), 'reduced: 10 A': dict(Imax=10.)}.items():
        r, tr = jump(**kw); out['cases'][name] = r
        print(name, {k: (round(float(v), 3) if not isinstance(v, bool) else v) for k, v in r.items()})
        if name.startswith('nominal'): np.savetxt(ROOT/'engineering/dynamics/jump_nominal.csv', tr[::2], delimiter=',', header=','.join(COL), comments='', fmt='%.6g')
    out['drops'] = []; w = []; _, tr = drop(.10, wrench=w); w = np.array(w); np.savetxt(ROOT/'engineering/dynamics/drop_100mm.csv', tr[::2], delimiter=',', header=','.join(COL), comments='', fmt='%.6g')
    out['reactions_100mm'] = {}
    for n, k in enumerate(('hip', 'knee', 'axle')):
        F, M_ = w[:, 1+6*n:4+6*n], w[:, 4+6*n:7+6*n]; i = int((np.linalg.norm(F, axis=1)*.15+np.linalg.norm(M_, axis=1)).argmax())
        out['reactions_100mm'][k] = dict(t=w[i, 0], F=F[i].tolist(), M=M_[i].tolist(), F_max=float(np.linalg.norm(F, axis=1).max()), M_max=float(np.linalg.norm(M_, axis=1).max()), knee=float(tr[i, 7]))
    print(json.dumps(out['reactions_100mm']))
    for h in (.05, .10, .15, .20):
        r, tr = drop(h); out['drops'].append(r); print('drop', {k: (round(float(v), 3) if not isinstance(v, bool) else v) for k, v in r.items()})
    (ROOT/'engineering/dynamics/jump_results.json').write_text(json.dumps(out, indent=1, default=float)+'\n'); return out


if __name__ == '__main__': main()
