"""Compare the real closed-loop linkage with reduced serial models in MuJoCo.

Motor A turns the thigh, motor B turns the shin's absolute angle (parallelogram), so motor B's
rotor inertia and drag act on hip + knee, not on the knee joint. Variants tested against the loop:

  exact      drag and rotor inertia on the shin angle (fixed tendon)
  naive      both placed on the knee joint, the usual shortcut
  lab        what Isaac Lab runs: drag computed in motor space, armature (2J, J) on (hip, knee),
             off-diagonal rotor inertia applied as torque from the previous step's acceleration

Same motor torques, same start, no contact, no controller.
"""
import json, sys
from pathlib import Path
import numpy as np, mujoco
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from common import cfg
SIDES = ('left', 'right')
J = [f'{s}_{a}_joint' for s in SIDES for a in ('hip', 'knee', 'wheel')]
JR = cfg['motor']['inertia']*cfg['drive']['knee']['ratio']**2
FILE = {'loop': 'closed_loop', 'exact': 'reduced', 'naive': 'reduced_diagonal', 'lab': 'reduced_diagonal', 'lab_no_coupling': 'reduced_diagonal'}


def run(kind, torque, T=.25, pinned=True, dt=.0005):
    m = mujoco.MjModel.from_xml_path(str(ROOT/f'robot_description/mjcf/MiniTRON6_{FILE[kind]}.xml'))
    m.opt.timestep = dt; m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    lab = kind.startswith('lab')
    vad = np.array([m.jnt_dofadr[m.joint(j).id] for j in J]); adr = np.array([m.jnt_qposadr[m.joint(j).id] for j in J])
    if pinned: m.dof_armature[:6] = 1e6; m.body_gravcomp[m.body('base_link').id] = 1.
    if lab:
        for s in range(2):
            h, k = vad[3*s], vad[3*s+1]
            m.dof_armature[h] = 2*JR; m.dof_armature[k] = JR
            m.dof_damping[[h, k]] = 0; m.dof_frictionloss[[h, k]] = 0
    d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0)
    act = [m.actuator(f'{s}_{a}_motor').id for s in SIDES for a in ('hip', 'knee', 'wheel')]
    c, f = cfg['drive']['hip']['damping'], cfg['drive']['hip']['friction']
    out = []; res = 0.; acc = np.zeros(6)
    for k in range(int(round(T/dt))):
        d.ctrl[act] = torque(d.time)
        if lab:
            v = d.qvel[vad]; drag = np.zeros(6)
            for s in range(2):
                wa, wb = v[3*s], v[3*s]+v[3*s+1]
                ta, tb = -c*wa-f*np.tanh(wa*20), -c*wb-f*np.tanh(wb*20)
                cp = JR if kind == 'lab' else 0.
                drag[3*s] = ta+tb-cp*acc[3*s+1]; drag[3*s+1] = tb-cp*acc[3*s]
            d.qfrc_applied[vad] = drag
        mujoco.mj_step(m, d); acc = .5*acc+.5*d.qacc[vad]
        out.append(np.r_[d.time, d.qpos[adr], d.qvel[vad], d.qpos[:3]])
        if m.neq:
            res = max(res, *(np.linalg.norm(d.site_xpos[m.site(s+a).id]-d.site_xpos[m.site(s+b).id]) for s in SIDES for a, b in (('_rod1_end', '_crank_pin'), ('_rod2_end', '_lever_pin'))))
    return np.array(out), res


CASES = {
    'sine, base fixed': (lambda t: np.tile([-.35*np.sin(18*t), .35*np.sin(18*t)-.1, .02*np.sin(9*t)], 2), .20, True),
    'motor A pulse, base fixed': (lambda t: np.tile([.6*(t < .04), -.35, 0], 2), .10, True),
    'motor B pulse, base fixed': (lambda t: np.tile([0, -.8*(t < .04), 0], 2), .10, True),
    'antisymmetric, free fall': (lambda t: np.r_[.5*np.sin(25*t), -.4*np.sin(25*t)-.3, .1, -.5*np.sin(25*t), .4*np.sin(25*t)-.3, -.1], .16, False),
}


def main():
    rep = {}
    for name, (tau, T, pin) in CASES.items():
        a, r = run('loop', tau, T, pin); rep[name] = dict(duration_s=T, joint_travel_rad=float(np.ptp(a[:, 1:7], axis=0).max()), loop_closure_error_mm=1e3*r)
        for kind in ('exact', 'lab', 'lab_no_coupling', 'naive'):
            b, _ = run(kind, tau, T, pin); e = np.abs(a[:, 1:7]-b[:, 1:7])
            rep[name][kind] = dict(max_diff_rad=float(e.max()), percent_of_travel=float(100*e.max()/rep[name]['joint_travel_rad']))
        print(f"{name:28} travel {rep[name]['joint_travel_rad']:.2f} rad, loop error {1e3*r:.3f} mm | " + '  '.join(f"{k} {rep[name][k]['percent_of_travel']:.2f}%" for k in ('exact', 'lab', 'lab_no_coupling', 'naive')))
    (ROOT/'validation/linkage_equivalence.json').write_text(json.dumps(rep, indent=1)+'\n'); return rep


if __name__ == '__main__': main()
