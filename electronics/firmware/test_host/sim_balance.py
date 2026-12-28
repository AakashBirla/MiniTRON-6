"""Closed-loop check of the firmware balance code in MuJoCo. SIMULATION ONLY, no hardware data.
The reduced MJCF of the project is used read-only. Run: .venv/bin/python electronics/firmware/test_host/sim_balance.py"""
import ctypes, subprocess, sys, tempfile
from pathlib import Path
import numpy as np, mujoco
HERE = Path(__file__).resolve().parent; ROOT = HERE.parents[2]
so = Path(tempfile.mkdtemp())/'shim.so'
subprocess.check_call(['g++', '-std=c++11', '-O2', '-shared', '-fPIC', '-I', str(HERE.parent/'lib/mt6_common/src'), str(HERE/'sim_shim.cpp'), '-o', str(so)])
S = ctypes.CDLL(str(so)); F = ctypes.POINTER(ctypes.c_float); f = lambda a: a.ctypes.data_as(F)
S.shim_step.restype = S.shim_torque.restype = S.shim_spring.restype = ctypes.c_float
S.shim_step.argtypes = [F, F, F, F, F, ctypes.c_float, F]; S.shim_torque.argtypes = S.shim_spring.argtypes = [ctypes.c_float]
M = mujoco.MjModel.from_xml_path(str(ROOT/'robot_description/mjcf/MiniTRON6_reduced.xml')); M.opt.timestep = 2.5e-4
J = [f'{s}_{a}_joint' for s in ('left', 'right') for a in ('hip', 'knee', 'wheel')]
QA = [M.jnt_qposadr[M.joint(j).id] for j in J]; VA = [M.jnt_dofadr[M.joint(j).id] for j in J]
ACT = [M.actuator(n).id for n in ('left_hip_motor', 'left_knee_motor', 'right_hip_motor', 'right_knee_motor', 'left_wheel_motor', 'right_wheel_motor')]
BODY = M.body('base_link').id; RW = .0635; rng = np.random.default_rng(1)


def run(T, cmd, pitch0=0., push=None, pose=(.5, -1.15), noise=1.):
    d = mujoco.MjData(M); S.shim_reset(); d.qpos[3:7] = [np.cos(pitch0/2), 0, np.sin(pitch0/2), 0]
    for i in range(2): d.qpos[QA[3*i]], d.qpos[QA[3*i+1]] = pose
    mujoco.mj_forward(M, d); wb = M.body('left_wheel').id; d.qpos[2] += RW-d.xpos[wb][2]; d.qpos[0] -= d.xpos[wb][0]; mujoco.mj_forward(M, d)
    iq = np.zeros(6, np.float32); applied = np.zeros(6); cur = np.zeros(6); log = []; tick = round(1/400/M.opt.timestep); vprev = d.qvel[:3].copy()
    for n in range(int(T/M.opt.timestep)):
        if n % tick == 0:
            applied[:] = iq                                            # one tick between sensing and torque
            R = d.xmat[BODY].reshape(3, 3); a = R.T@((d.qvel[:3]-vprev)/(tick*M.opt.timestep)+[0, 0, 9.81])/9.81 if n else R.T@[0, 0, 1.]; vprev = d.qvel[:3].copy()
            w = d.qvel[3:6]+rng.normal(0, .01, 3)*noise; a = a+rng.normal(0, .02, 3)*noise
            q = np.array([d.qpos[i] for i in QA]); dq = np.array([d.qvel[i] for i in VA])
            c = np.array(cmd(d.time), np.float32)
            est = S.shim_step(f(np.float32(w)), f(np.float32(a)), f(np.float32(q)), f(np.float32(dq)), f(c), 1/400, f(iq))
            up = R[2, 2]; log.append([d.time, np.arctan2(R[0, 2], R[2, 2]) if up > 0 else 3, est, d.qpos[0], d.qvel[0], d.qvel[5], d.qpos[2], *cur])
        cur += (applied-cur)*(1-np.exp(-M.opt.timestep/.003))
        for k, i in enumerate(ACT): d.ctrl[i] = S.shim_torque(float(cur[k]))
        d.xfrc_applied[BODY, 0] = push[0] if push and push[1] < d.time < push[1]+push[2] else 0
        mujoco.mj_step(M, d)
        if d.xmat[BODY][8] < .5: return np.array(log), False
    return np.array(log), True


L = .2518   # standing hip-to-axle length
cases = {
    'stand 6 s, starts 3 deg forward': dict(T=6, cmd=lambda t: (0, 0, L), pitch0=np.radians(3)),
    'stand 6 s, starts 3 deg backward': dict(T=6, cmd=lambda t: (0, 0, L), pitch0=-np.radians(3)),
    'drive 0.4 m/s': dict(T=8, cmd=lambda t: (.4 if t > 1 else 0, 0, L)),
    'turn 1 rad/s': dict(T=6, cmd=lambda t: (0, 1. if t > 1 else 0, L)),
    'squat 0.25 to 0.18 m and back': dict(T=9, cmd=lambda t: (0, 0, L-.07*np.clip(min(t-1, 7-t)/1.5, 0, 1))),
    'push 10 N for 0.1 s': dict(T=6, cmd=lambda t: (0, 0, L), push=(10, 2, .1)),
}
if __name__ == '__main__':
    fine = True
    for n, k in cases.items():
        g, ok = run(**k); z = g[g[:, 0] > k['T']-1.5]; fine &= ok
        print(f'{n:34s} {"upright" if ok else "FELL at %.2f s" % g[-1, 0]:16s} max lean {np.degrees(np.abs(g[:, 1]).max()):5.1f} deg, end: lean {np.degrees(z[:, 1].mean()):+5.2f} deg, '
              f'speed {z[:, 4].mean():+.2f} m/s, yaw {z[:, 5].mean():+.2f} rad/s, drift {z[-1, 3]-g[0, 3]:+.2f} m, wheel peak {np.abs(g[:, 11:13]).max():.1f} A, leg rms B {np.sqrt((z[:, 8]**2).mean()):.1f} A')
    sys.exit(0 if fine else 1)
