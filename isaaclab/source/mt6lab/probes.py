"""Model probes and a hand-written balance controller. Nothing in this file learns.

probe(env)      nominal robot: properties read back from the simulator, motor directions, spring, drops,
                tyre friction and a comparison with the closed-loop MuJoCo linkage
balance(env)    LQR on the wheels plus a motor-space PD on the legs, through the full drive model
"""

import sys

import numpy as np
import torch

from .actuation import motor_speed
from .mdp import clearance, contact, hip_z, impact, motor, nonwheel_contact, pitch
from .spec import (
    ARMATURE,
    D,
    DT,
    G,
    GRAVITY,
    HIP,
    JOINT_EFFORT,
    JOINT_SPEED,
    JOINTS,
    KNEE,
    LIMITS,
    LINKS,
    MASS,
    MOTORS,
    NEUTRAL,
    PEAK,
    R,
    ROOT,
    ROTOR,
    STAND,
    STEP,
    TYPES,
    WHEEL,
)

for folder in ("scripts", "engineering"):
    if str(ROOT / folder) not in sys.path:
        sys.path.append(str(ROOT / folder))

# Leg PD per motor, N m/rad and N m s/rad. Landing uses the values of engineering/jump_sim.py. Standing needs
# soft gains: the loop runs at the policy rate, and stiff legs oscillate once commands arrive 10 ms late.
LANDING_GAINS, STANDING_GAINS = (9.0, 0.25), (3.0, 0.12)


def joints(env):
    data, axes = env.scene["robot"].data, motor(env).axes
    return data.joint_pos.torch[:, axes], data.joint_vel.torch[:, axes]


def place(env, z, pose=NEUTRAL, lean=None, velocity=(0.0, 0.0, 0.0)):
    """Write a state for all environments. z is the hip height above ground."""
    robot, m = env.scene["robot"], motor(env)
    n, dev = env.num_envs, env.device
    ids = torch.arange(n, dtype=torch.int32, device=dev)
    lean = torch.zeros(n, device=dev) if lean is None else lean
    root = torch.zeros(n, 7, device=dev)
    root[:, :3] = env.scene.env_origins
    root[:, 2] += z
    root[:, 4], root[:, 6] = (lean / 2).sin(), (lean / 2).cos()
    speed = torch.zeros(n, 6, device=dev)
    speed[:, :3] = torch.tensor(velocity, device=dev)
    q = torch.zeros(n, 6, device=dev)
    q[:, m.axes] = torch.tensor(pose, device=dev, dtype=torch.float32)
    robot.write_root_pose_to_sim_index(root_pose=root, env_ids=ids)
    robot.write_root_velocity_to_sim_index(root_velocity=speed, env_ids=ids)
    robot.write_joint_position_to_sim_index(position=q, env_ids=ids)
    robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(q), env_ids=ids)
    env.scene.reset(ids)
    m.drive.reset(slice(None))


def advance(env, motor_torque=None):
    """One physics step. Without a prescribed motor torque the drive model turns drive.command into one."""
    m, robot = motor(env), env.scene["robot"]
    q, qd = joints(env)
    tm = m.drive.electrical(motor_speed(qd)) if motor_torque is None else motor_torque
    tau = m.drive.transmission(tm, q, qd)
    apply(env, robot, tau)
    return tau


def apply(env, robot, tau):
    robot.set_joint_effort_target_index(target=tau, joint_ids=motor(env).axes)
    env.scene.write_data_to_sim()
    env.sim.step(render=False)
    env.scene.update(dt=DT)


def identity(env):
    """Everything the simulator holds against design.json and the CAD mass table."""
    robot, axes = env.scene["robot"], motor(env).axes
    data = robot.data
    assert robot.find_joints(JOINTS, preserve_order=True)[1] == JOINTS and robot.num_joints == 6
    assert sorted(robot.body_names) == sorted(LINKS)
    order = [robot.body_names.index(k) for k in LINKS]
    mass = data.body_mass.torch[0, order].cpu().numpy()
    com = data.body_com_pose_b.torch[0, order, :3].cpu().numpy()
    inertia = data.body_inertia.torch[0, order].reshape(-1, 3, 3).cpu().numpy()
    ref = list(LINKS.values())
    principal = [np.linalg.eigvalsh(x["inertia"]) for x in ref]
    error = dict(
        mass_kg=float(np.abs(mass - [x["mass"] for x in ref]).max()),
        com_m=float(np.abs(com - [x["com"] for x in ref]).max()),
        principal_inertia_relative=float(
            max(np.abs(np.linalg.eigvalsh(a) / b - 1).max() for a, b in zip(inertia, principal))
        ),
        armature_kg_m2=float(
            np.abs(data.joint_armature.torch[0, axes].cpu().numpy() - [ARMATURE[k] for k in TYPES]).max()
        ),
        effort_limit_Nm=float(
            np.abs(data.joint_effort_limits.torch[0, axes].cpu().numpy() - [JOINT_EFFORT[k] for k in TYPES]).max()
        ),
        speed_limit_rad_s=float(
            np.abs(data.joint_vel_limits.torch[0, axes].cpu().numpy() - [JOINT_SPEED[k] for k in TYPES]).max()
        ),
    )
    limits = data.joint_pos_limits.torch[0, axes].cpu().numpy()
    error["position_limit_rad"] = float(
        max(np.abs(limits[i] - LIMITS[k]).max() for i, k in enumerate(TYPES) if LIMITS[k])
    )
    assert error["mass_kg"] < 1e-5 and error["com_m"] < 1e-5, error
    assert error["principal_inertia_relative"] < 1e-3 and error["position_limit_rad"] < 1e-5, error
    assert error["armature_kg_m2"] < 1e-8 and error["effort_limit_Nm"] < 1e-5, error
    assert error["speed_limit_rad_s"] < 1e-3, error
    return dict(
        joints=JOINTS,
        bodies=list(LINKS),
        mass_kg=dict(zip(LINKS, mass.tolist())),
        total_kg=float(mass.sum()),
        cad_total_kg=MASS,
        armature=dict(zip(JOINTS, data.joint_armature.torch[0, axes].tolist())),
        max_error=error,
    )


def torque_passthrough(env):
    """The knee must receive its full commanded torque, above the drive effort limit too."""
    robot, gain = env.scene["robot"], []
    for scale in (0.0, 0.5, 3.0):
        place(env, 1.0)
        tau = torch.zeros(env.num_envs, 6, device=env.device)
        tau[:, KNEE] = scale * JOINT_EFFORT["knee"]
        apply(env, robot, tau)
        gain.append(joints(env)[1][:, KNEE].mean().item())
    ratio = (gain[2] - gain[0]) / (gain[1] - gain[0])
    assert abs(ratio / 6.0 - 1.0) < 0.05, ("simulator clamps the commanded torque", ratio)
    return dict(speed_ratio_at_3x_against_half_effort=ratio, expected=6.0)


def pulses(env):
    """One signed current pulse per motor in free fall, compared with the same fall without current."""
    m = motor(env)

    def run(index, sign):
        place(env, 1.0)
        m.drive.command.zero_()
        if index is not None:
            m.drive.command[:, index] = sign * 0.35
        for _ in range(8):
            advance(env)
        return joints(env)[1].mean(0)

    base, out = run(None, 0), {}
    for index, name in enumerate(MOTORS):
        row = {}
        for sign in (1, -1):
            joint = run(index, sign) - base
            own = motor_speed(joint[None])[0, index].item()
            assert sign * own > 0.1, (name, sign, own)
            row["+" if sign > 0 else "-"] = dict(
                motor_rad_s=own, joint_rad_s={j.split("_joint")[0]: joint[i].item() for i, j in enumerate(JOINTS)}
            )
        out[name] = row
    return out


def forward_roll(env):
    """Positive wheel current on the ground must move the wheels towards +x."""
    m, robot = motor(env), env.scene["robot"]
    place(env, STAND)
    q0 = torch.tensor(NEUTRAL, device=env.device)
    for _ in range(40):
        m.drive.command.copy_(legs(env, q0))
        m.drive.command[:, WHEEL] = 0.3
        advance(env)
    speed = robot.data.body_link_lin_vel_w.torch[:, m.wheels, 0].mean().item()
    assert speed > 0.05, speed
    return dict(wheel_axle_vx_m_s=speed)


def spring(env):
    """Motors off in free fall: only the spring can extend the knee."""
    from generate_mjcf import spring_length

    d, out = motor(env).drive, {}
    for name, scale in (("with_spring", 1.0), ("without_spring", 0.0)):
        place(env, 1.0)
        d.rate *= scale
        d.preload *= scale
        start = joints(env)[0][:, KNEE].mean().item()
        for i in range(20):
            advance(env, torch.zeros(env.num_envs, 6, device=env.device))
            if i == 0 and scale:
                applied = d.spring_torque.mean().item()
        out[name + "_knee_change_rad"] = joints(env)[0][:, KNEE].mean().item() - start
    k, e, s = -NEUTRAL[1], 1e-5, D["knee_spring"]
    force = s["preload_N"] + s["rate_N_m"] * (spring_length(k) - spring_length(np.radians(s["free_knee_deg"])))
    expected = force * (spring_length(k + e) - spring_length(k - e)) / (2 * e)
    out.update(torque_applied_Nm=applied, torque_expected_Nm=expected)
    assert abs(applied - expected) < 1e-3, out
    assert out["with_spring_knee_change_rad"] > 0.05 > abs(out["without_spring_knee_change_rad"]), out
    return out


def linkage(env):
    """Same motor torques in free fall as the closed-loop MuJoCo linkage of the engineering study.

    The torques balance the spring and shake both legs in opposition. No joint reaches a stop, because the two
    engines model stops differently.
    """
    from linkage_equivalence import run as reference

    duration = 0.2
    place(env, 1.0)
    advance(env, torch.zeros(env.num_envs, 6, device=env.device))
    hold = motor(env).drive.spring_torque.mean().item()

    def torque(t):
        s = np.sin(30.0 * t)
        return np.array([hold + 0.8 * s, -hold - 0.6 * s, 0.02, hold - 0.8 * s, -hold + 0.6 * s, -0.02])

    ref, _ = reference("loop", torque, duration, False)
    angles = ref[:, 1:7]
    shin = angles[:, HIP] + angles[:, KNEE]
    for value, name in ((angles[:, HIP], "hip"), (angles[:, KNEE], "knee"), (shin, "shin")):
        assert value.min() > LIMITS[name][0] and value.max() < LIMITS[name][1], name
    travel = np.ptp(angles[:, HIP + KNEE], axis=0).max()
    out = dict(reference="closed-loop MuJoCo linkage", duration_s=duration, leg_travel_rad=float(travel))
    for name in ("coupled", "without_coupling"):
        place(env, 1.0)
        rotor = motor(env).drive.rotor
        saved = rotor.clone()
        if name != "coupled":
            rotor[KNEE] = 0.0
        track = []
        for i in range(round(duration / DT)):
            tm = torch.tensor(torque(i * DT), device=env.device, dtype=torch.float32).repeat(env.num_envs, 1)
            advance(env, tm)
            track.append(joints(env)[0][0].cpu().numpy())
        rotor.copy_(saved)
        t = DT * np.arange(1, len(track) + 1)
        exact = np.column_stack([np.interp(t, ref[:, 0], a) for a in angles.T])
        error = np.abs(np.array(track) - exact).max()
        out[name] = dict(max_diff_rad=float(error), percent_of_travel=float(100 * error / travel))
    assert out["coupled"]["percent_of_travel"] < 6.0 < out["without_coupling"]["percent_of_travel"], out
    return out


def legs(env, target, gains=LANDING_GAINS, forward=None):
    """Normalized leg currents of a PD on the two motor angles."""
    q, qd = joints(env)
    a = gains[0] * (motor_speed(target.expand_as(q)) - motor_speed(q)) - gains[1] * motor_speed(qd)
    if forward is not None:
        a = a + forward
    a = a / (motor(env).drive.k * torch.tensor(PEAK, device=env.device))
    a[:, WHEEL] = 0.0
    return a.clamp(-1.0, 1.0)


def drops(env):
    """Release above the floor with held legs. Only the wheels may touch while the robot is upright."""
    m, out = motor(env), []
    soft = torch.tensor([0.55, -1.2, 0.0] * 2, device=env.device)  # landing pose of engineering/jump_sim.py
    for drop in (0.0, 0.05, 0.10, 0.15):
        place(env, STAND + drop)
        body = wheel = weights = low = sink = 0.0
        both = 0
        for i in range(140):  # 0.35 s, before an uncontrolled robot has tipped far
            if i % 4 == 0:
                m.drive.command.copy_(legs(env, soft))
            advance(env)
            if i % 4 == 3:
                weights = max(weights, impact(env).max().item())
            force = contact(env)
            body = max(body, nonwheel_contact(env).max().item())
            wheel = max(wheel, force.sum(1).max().item())
            both += int((force > 0.7).all())
            sink = max(sink, -clearance(env).min().item())
            low = max(low, -joints(env)[0][:, KNEE].min().item())
        lean = pitch(env).abs().max().item()
        out.append(
            dict(
                drop_m=drop,
                peak_wheel_force_N=wheel,
                peak_body_weights_10ms=weights,
                other_body_force_N=body,
                steps_with_both_wheels=both,
                wheel_penetration_m=sink,
                max_knee_flexion_rad=low,
                final_lean_rad=lean,
            )
        )
        assert body == 0.0 and both > 40 and sink < 0.002, out[-1]
    return out


def tyre(env):
    """Sideways slide: tangential over normal impulse must equal the design friction."""
    robot = env.scene["robot"]
    place(env, STAND, velocity=(0.0, 1.5, 0.0))
    m = motor(env)
    q0 = torch.tensor(NEUTRAL, device=env.device)
    mass = robot.data.body_mass.torch[..., None]

    def momentum():
        return (mass * robot.data.body_com_lin_vel_w.torch).sum(1)

    before = momentum().clone()
    steps = 8
    for _ in range(steps):
        m.drive.command.copy_(legs(env, q0))
        advance(env)
    change = momentum() - before
    normal = change[:, 2] + mass.sum((1, 2)) * GRAVITY * steps * DT
    mu = (-change[:, 1] / normal).mean().item()
    expected = 0.91 * D["contact"]["mu"]
    assert abs(mu - expected) < 0.05 * expected, (mu, expected)
    return dict(dynamic_mu_measured=mu, dynamic_mu_design=expected)


def inversion(env):
    """A flip task must accept an inverted robot in the air and reject it on the ground."""
    from .mdp import failure

    m, task = motor(env), env.cfg.task
    out = {}
    try:
        for name in ("FrontFlip", "BackFlip", "Balance"):
            env.cfg.task = name
            place(env, 1.0, lean=torch.full((env.num_envs,), np.pi, device=env.device))
            zero = torch.zeros(env.num_envs, 6, device=env.device)
            ended = False
            for _ in range(20):
                advance(env, zero)
                ended |= bool(failure(env).any())
            out[name] = "terminated" if ended else "kept"
        env.cfg.task = "FrontFlip"
        for _ in range(200):
            advance(env, zero)
            if nonwheel_contact(env).min() > 2.0:
                break
        out["FrontFlip on its back"] = "terminated" if bool(failure(env).all()) else "kept"
    finally:
        env.cfg.task = task
        m.reset()
    assert list(out.values()) == ["kept", "kept", "terminated", "terminated"], out
    return out


def wheel_lqr():
    """Discrete LQR for a wheeled inverted pendulum in the standing pose.

    State: axle position, body pitch and their rates. Input: torque per wheel motor. All parameters
    come from the CAD mass table and design.json.
    """
    from common import fk, whole

    pose = fk("stand")
    axle = pose["left_wheel"][1] * [1, 0, 1]
    upper = {k: v for k, v in LINKS.items() if not k.endswith("wheel")}
    mb = sum(v["mass"] for v in upper.values())
    points = {k: pose[k][0] @ np.array(v["com"]) + pose[k][1] - axle for k, v in upper.items()}
    com = sum(upper[k]["mass"] * p for k, p in points.items()) / mb
    inertia = sum(
        (pose[k][0] @ np.array(v["inertia"]) @ pose[k][0].T)[1, 1]
        + v["mass"] * ((points[k] - com)[[0, 2]] ** 2).sum()
        for k, v in upper.items()
    )
    length = np.hypot(com[0], com[2])
    wheel, rotor = LINKS["left_wheel"], ROTOR[2]
    rolling = MASS - mb + 2 * (wheel["inertia"][1][1] + rotor) / R**2
    mm = np.array(
        [[mb + rolling, mb * length - 2 * rotor / R], [mb * length - 2 * rotor / R, inertia + mb * length**2 + 2 * rotor]]
    )
    a, b = np.zeros((4, 4)), np.zeros((4, 1))
    a[:2, 2:] = np.eye(2)
    a[2:, 1] = np.linalg.solve(mm, [0.0, mb * GRAVITY * length])
    b[2:, 0] = np.linalg.solve(mm, [2.0 / R, -2.0])
    steps = 50  # exact enough zero-order hold
    f, g = np.eye(4), np.zeros((4, 1))
    for _ in range(steps):
        g = g + (a @ g + b) * STEP / steps
        f = f + a @ f * STEP / steps
    q, r = np.diag([4.0, 20.0, 1.0, 0.5]), np.array([[30.0]])
    p = q.copy()
    for _ in range(4000):
        k = np.linalg.solve(r + g.T @ p @ g, g.T @ p @ f)
        p = q + f.T @ p @ (f - g @ k)
    poles = np.abs(np.linalg.eigvals(f - g @ k))
    assert poles.max() < 1.0, poles
    whole_mass, centre = whole(pose)
    trim = np.arctan2(-(centre - axle)[0], (centre - axle)[2])
    return k[0], float(trim), dict(gain=k[0].tolist(), pendulum_m=float(length), slowest_pole=float(poles.max()))


class Balancer:
    """Wheel LQR, heading hold and leg PD. Reads the true simulator state, writes normalized currents."""

    def __init__(self, env):
        from model import static

        self.env = env
        self.gain, self.trim, self.info = wheel_lqr()
        hold = static(D["poses"]["stand"])
        one = [hold["motor_A"], hold["motor_B"], 0.0]
        self.forward = torch.tensor(one * 2, device=env.device, dtype=torch.float32)
        self.pose = torch.tensor(NEUTRAL, device=env.device)
        self.scale = motor(env).drive.k[2] * PEAK[2]

    def action(self):
        env, m = self.env, motor(self.env)
        data = env.scene["robot"].data
        out = legs(env, self.pose, STANDING_GAINS, self.forward)
        quat = data.root_quat_w.torch
        heading = 2.0 * torch.atan2(quat[:, 2], quat[:, 3])
        axle = data.body_pos_w.torch[:, m.wheels].mean(1) - env.scene.env_origins
        speed = data.body_link_lin_vel_w.torch[:, m.wheels].mean(1)
        c, s = heading.cos(), heading.sin()
        along = (axle[:, 0] * c + axle[:, 1] * s).clamp(-0.3, 0.3)
        state = torch.stack(
            (
                along,
                pitch(env) - self.trim,
                speed[:, 0] * c + speed[:, 1] * s,
                data.root_ang_vel_b.torch[:, 1],
            ),
            dim=1,
        )
        torque = -(state @ torch.tensor(self.gain, device=env.device, dtype=torch.float32))
        yaw = 0.15 * torch.atan2(s, c) + 0.03 * data.root_ang_vel_b.torch[:, 2]
        out[:, 2] = ((torque + yaw) / self.scale).clamp(-1.0, 1.0)
        out[:, 5] = ((torque - yaw) / self.scale).clamp(-1.0, 1.0)
        return out


def balance(env, seconds):
    """Hold the standing pose through env.step. Reports the time to the first fall of every robot."""
    m, control = motor(env), Balancer(env)
    env.reset()
    steps = round(seconds / STEP)
    delay = m.drive.action_delay[:, 0].clone()
    alive = torch.ones(env.num_envs, dtype=torch.bool, device=env.device)
    lasted = torch.zeros(env.num_envs, device=env.device)
    lean = drift = body = volts = 0.0
    amps, square, pushes = torch.zeros(6, device=env.device), torch.zeros(6, device=env.device), 0.0
    for i in range(steps):
        pushes = max(pushes, m.push_count.max().item())
        _, _, fell, _, _ = env.step(control.action())
        alive &= ~fell
        lasted[alive] = (i + 1) * STEP
        if not alive.any():
            break
        data = env.scene["robot"].data
        lean = max(lean, pitch(env)[alive].abs().max().item())
        offset = data.root_pos_w.torch[:, :2] - env.scene.env_origins[:, :2]
        drift = max(drift, offset[alive].norm(dim=1).max().item())
        body = max(body, nonwheel_contact(env)[alive].max().item())
        volts = max(volts, (m.drive.voc - m.drive.voltage)[alive].max().item())
        amps = torch.maximum(amps, m.drive.current[alive].abs().max(0).values)
        square += m.drive.current[alive].square().mean(0) / steps
    return dict(
        learned=False,
        controller=control.info,
        target_s=seconds,
        robots=env.num_envs,
        still_standing=int(alive.sum()),
        seconds_upright=lasted.tolist(),
        max_lean_rad=lean,
        max_drift_m=drift,
        other_body_force_N=body,
        max_bus_sag_V=volts,
        pushes_per_robot=pushes,
        peak_current_A=dict(zip(MOTORS, amps.tolist())),
        rms_current_A=dict(zip(MOTORS, square.sqrt().tolist())),
        final_hip_height_m=hip_z(env)[alive].tolist(),
        nominal=env.cfg.nominal,
        level=env.cfg.start_level,
        push_scale=env.cfg.push_scale,
        action_delay_s=(delay * STEP).tolist(),
    )


def lean_recovery(env):
    """Largest initial lean the hand-written controller brings back, nominal robot, 3 s."""
    m, control = motor(env), Balancer(env)
    n = env.num_envs
    results = {}
    for start in (0.2, 0.4, 0.5, 0.6, 0.7, 0.8):
        lean = torch.linspace(-1.0, 1.0, 2, device=env.device).sign().repeat((n + 1) // 2)[:n] * start
        a, b, _ = NEUTRAL[:3]
        z = R + G["thigh"] * (a + lean).cos() + G["shank"] * (a + b + lean).cos()
        place(env, z, lean=lean)
        m.drive.command.zero_()
        for i in range(round(3.0 / DT)):
            if i % 4 == 0:
                m.drive.command.copy_(control.action())
            advance(env)
        ok = (pitch(env).abs() < 0.1) & ((hip_z(env) - STAND).abs() < 0.03)
        results[f"{start:.1f}"] = dict(back=ok[lean < 0].all().item(), forward=ok[lean > 0].all().item())
    return results


def scripted_jump(env):
    """Open-loop jump through env.step: crouch, full leg current, soft landing legs. Not a learned policy.

    It drives the launch, flight, touchdown and impact bookkeeping that the aerial rewards depend on.
    """
    m, task = motor(env), env.cfg.task
    n = env.num_envs
    pose = {k: torch.tensor(D["poses"][k] * 2, device=env.device) for k in ("stand", "crouch")}
    soft = torch.tensor([0.55, -1.2, 0.0] * 2, device=env.device)  # landing pose of engineering/jump_sim.py
    released = torch.zeros(n, dtype=torch.bool, device=env.device)
    alive = torch.ones(n, dtype=torch.bool, device=env.device)
    keep = {k: torch.zeros(n, device=env.device) for k in ("launched", "landed", "air_time", "peak", "impact")}
    reward = torch.zeros(3, device=env.device)  # before launch, in flight, after landing
    try:
        env.cfg.task = "Jump"
        control = Balancer(env)
        env.reset()
        for i in range(round(1.6 / STEP)):
            t = i * STEP
            down = min(max((t - 0.05) / 0.35, 0.0), 1.0)
            control.pose = pose["stand"] + down * (pose["crouch"] - pose["stand"])
            action = control.action()
            if t >= 0.6:
                released |= joints(env)[0][:, KNEE].mean(1) > -0.6  # stroke end of the engineering study
                push = ~released
                action[push] = torch.tensor([-1.0, 1.0, 0.0] * 2, device=env.device)
                land = legs(env, soft)
                land[:, WHEEL] = action[:, WHEEL] * (contact(env) > 0.7)
                action[released] = land[released]
            _, value, fell, late, _ = env.step(action)
            alive &= ~(fell | late)
            for k in keep:
                keep[k] = torch.where(alive, getattr(m, k), keep[k])
            phase = 0 if not m.launched[0] else 1 if not m.landed[0] else 2
            reward[phase] += value[0]
    finally:
        env.cfg.task = task
        m.reset()
    out = {k: v.tolist() for k, v in keep.items()}
    out.update(still_upright_at_1_6_s=int(alive.sum()), reward_by_phase=reward.tolist())
    assert keep["launched"].all() and keep["landed"].all(), out
    # Flight time and rise must agree with a ballistic arc. Folding legs prolong the flight, never shorten it.
    ballistic = GRAVITY * keep["air_time"].square() / 8.0
    assert (keep["peak"] > 0.01).all() and (keep["peak"] < 1.3 * ballistic + 0.01).all(), out
    return out


def probe(env):
    env.reset()
    out = dict(task=env.cfg.task, envs=env.num_envs, device=env.device, nominal=env.cfg.nominal)
    with torch.no_grad():
        for test in (identity, torque_passthrough, pulses, forward_roll, spring, linkage, drops, tyre, inversion, lean_recovery, scripted_jump):
            try:
                out[test.__name__] = dict(passed=True, result=test(env))
            except AssertionError as failure:
                out[test.__name__] = dict(passed=False, result=repr(failure))
            print(test.__name__, json_short(out[test.__name__]), flush=True)
    return out


def json_short(entry):
    text = str(entry)
    return text if len(text) < 1500 else text[:1500] + " ..."
