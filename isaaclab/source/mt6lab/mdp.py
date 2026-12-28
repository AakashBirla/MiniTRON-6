"""Manager terms. The policy sees noisy virtual hardware, the critic also sees physics state."""

import math

import torch
from isaaclab.managers import CommandTerm

from .actuation import gather_delay
from .spec import (
    AIR,
    B,
    COLLAPSE,
    D,
    DR,
    DROP,
    FLIPS,
    G,
    HIGH,
    HIP,
    HOP,
    IMPACT_LIMIT,
    JUMP,
    KNEE,
    LIMITS,
    LOW,
    NEUTRAL,
    RECOVER,
    STAND,
    STEP,
    TASKS,
    WEIGHT,
)

TOUCH = 0.7  # N, wheel contact threshold, about 2 percent of the robot's weight
CROUCH = D["poses"]["crouch"][1]  # knee angle


def motor(env):
    return env.action_manager.get_term("currents")


def seconds(env):
    return env.episode_length_buf * STEP


def contact(env):
    return torch.cat(
        [env.scene[s].data.net_normal_forces_w.torch.norm(dim=-1) for s in ("left_contact", "right_contact")],
        dim=1,
    )


def nonwheel_contact(env):
    return (
        torch.cat(
            [
                env.scene[k].data.net_normal_forces_w.torch.norm(dim=-1)
                for k in ("torso_contact", "thigh_contact", "shank_contact")
            ],
            dim=1,
        )
        .max(1)
        .values
    )


def hip_z(env):
    return env.scene["robot"].data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]


def clearance(env):
    pos = env.scene["robot"].data.body_pos_w.torch
    return pos[:, motor(env).wheels, 2] - env.scene.env_origins[:, 2:3] - env.cfg.radius


def com_z(env):
    """Whole-robot centre of mass height above the environment origin."""
    data = env.scene["robot"].data
    m = data.body_mass.torch
    z = data.body_com_pos_w.torch[..., 2]
    return (m * z).sum(1) / m.sum(1) - env.scene.env_origins[:, 2]


def impact(env):
    """Contact force of both wheels averaged over the policy step, in body weights.

    A single-step contact impulse depends on the physics step. This average does not.
    """
    force = [
        env.scene[k].data.net_normal_forces_w_history.torch.norm(dim=-1).flatten(1).mean(1)
        for k in ("left_contact", "right_contact")
    ]
    return (force[0] + force[1]) / WEIGHT


def pitch(env):
    """Forward torso pitch, wrapped to +-pi."""
    g = env.scene["robot"].data.projected_gravity_b.torch
    return torch.atan2(g[:, 0], -g[:, 2])


def target(env):
    return env.command_manager.get_command("goal")


class Goal(CommandTerm):
    """Command vector in SI. The jump direction sign is the requested pitch rotation."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.value = torch.zeros(self.num_envs, 4, device=self.device)
        self.value[:, 2] = STAND
        self.metrics["vx_absolute_error"] = torch.zeros(self.num_envs, device=self.device)

    @property
    def command(self):
        return self.value

    def _resample_command(self, env_ids):
        task = self._env.cfg.task
        opt = TASKS[task]
        level = motor(self._env).level[env_ids]
        span = 0.25 + 0.75 * level
        c = torch.rand_like(self.value[env_ids])
        c[:, 0] = (
            ((2.0 * c[:, 0] - 1.0) if task not in ("Walk", "RoughTerrain") else (0.6 + 0.4 * c[:, 0]))
            * span
            * opt.speed
        )
        c[:, 1] = (2.0 * c[:, 1] - 1.0) * span * opt.yaw
        # Height covers the crouched to the extended pose, other tasks hold the standing height.
        c[:, 2] = STAND + (LOW + (HIGH - LOW) * c[:, 2] - STAND) * span * (task == "Height")
        if task in FLIPS:
            c[:, 3] = FLIPS[task] * JUMP[1]
        elif task == "Jump":
            c[:, 3] = HOP + level * (JUMP[0] + (JUMP[1] - JUMP[0]) * c[:, 3] - HOP)
        else:
            c[:, 3] = 0.0
        self.value[env_ids] = c

    def _update_metrics(self):
        v = self._env.scene["robot"].data.root_lin_vel_b.torch[:, 0]
        self.metrics["vx_absolute_error"] += (self.value[:, 0] - v).abs() / self._env.max_episode_length

    def _update_command(self):
        # Setpoints are held until resampling. The gait clock is computed separately.
        return self.value


def reset_pose(env, env_ids):
    """Compute exact FK for a pitch-perturbed, symmetric starting configuration."""
    robot, m = env.scene["robot"], motor(env)
    ids = env_ids
    level = m.level[ids]
    task = env.cfg.task
    scale = 0.25 + 0.75 * level

    def rand():
        return 2.0 * torch.rand_like(level) - 1.0

    lean = rand() * TASKS[task].tilt * scale
    if task == "Recovery":
        lean = lean.sign() * (RECOVER + lean.abs())
    q = robot.data.default_joint_pos.torch[ids].clone()
    dq = robot.data.default_joint_vel.torch[ids].clone()
    bend = rand() * 0.02 * scale
    a = (NEUTRAL[0] + bend).clamp(*D["limits"]["hip"])
    b = (NEUTRAL[1] - 2 * bend).clamp(*D["limits"]["knee"])
    q[:, m.axes] = torch.stack([a, b, torch.zeros_like(a)] * 2, dim=1)
    root = robot.data.default_root_pose.torch[ids].clone()
    if task == "RoughTerrain":
        # Columns are sorted by relief. The tile origin is its highest central point.
        ground = env.scene.terrain
        rows, cols = ground.terrain_origins.shape[:2]
        col = (level * (cols - 1)).round().long()
        ground.env_origins[ids] = ground.terrain_origins[torch.randint_like(col, rows), col]
    root[:, :3] = env.scene.env_origins[ids]
    z = G["thigh"] * (a + lean).cos() + G["shank"] * (a + b + lean).cos() + env.cfg.radius
    if task == "Landing":
        z += DROP[0] + (DROP[1] - DROP[0]) * level + rand() * 0.005
    root[:, 2] += z + 0.002
    root[:, 3:] = torch.stack([lean * 0.0, (lean / 2).sin(), lean * 0.0, (lean / 2).cos()], dim=1)
    v = robot.data.default_root_vel.torch[ids].clone()
    v[:, 0] = 0.035 * scale * rand()
    v[:, 4] = 0.12 * scale * rand()
    robot.write_root_pose_to_sim_index(root_pose=root, env_ids=ids)
    robot.write_root_velocity_to_sim_index(root_velocity=v, env_ids=ids)
    robot.write_joint_position_to_sim_index(position=q, env_ids=ids)
    robot.write_joint_velocity_to_sim_index(velocity=dq, env_ids=ids)


def disturb(env, env_ids):
    m, robot = motor(env), env.scene["robot"]
    scale = TASKS[env.cfg.task].push * env.cfg.push_scale * m.level[env_ids]
    vel = robot.data.root_vel_w.torch[env_ids].clone()
    u = torch.rand_like(scale) * 2 - 1
    vel[:, 0] += scale * u
    vel[:, 4] += 1.5 * scale * u
    robot.write_root_velocity_to_sim_index(root_velocity=vel, env_ids=env_ids)
    m.push_count[env_ids] += (scale > 0).float()


def gait(env):
    return 2.0 * math.pi * 1.35 * seconds(env)


def observations(env):
    m, data = motor(env), env.scene["robot"].data
    d = m.drive

    def noisy(x, kind):
        return x + torch.randn_like(x) * DR[kind]

    rate = noisy(env.scene["imu"].data.ang_vel_b.torch, "gyro_sigma")
    g = noisy(data.projected_gravity_b.torch, "gravity_sigma")
    leg = (data.joint_pos.torch[:, m.axes] - d.neutral)[:, [0, 1, 3, 4]]
    speed = data.joint_vel.torch[:, m.axes]
    c = target(env).clone()
    c[:, 2] = (c[:, 2] - STAND) / 0.1
    c[:, 3] /= 0.2
    phase = gait(env)
    clock = torch.stack((phase.sin(), phase.cos(), seconds(env) / env.cfg.episode_length_s), dim=1)
    obs = torch.cat(
        (
            rate / 5.0,
            g,
            noisy(leg, "position_sigma"),
            noisy(speed, "velocity_sigma") / d.speed,
            m.raw_actions,
            c,
            clock,
        ),
        dim=1,
    )
    delayed = gather_delay(d.sensors, d.obs_delay, obs)
    m.policy.copy_(torch.where(env.episode_length_buf[:, None] == 0, obs, delayed).clamp(-10.0, 10.0))
    return m.policy.clone()


def privileged(env):
    m = motor(env)
    data = env.scene["robot"].data
    v = data.root_lin_vel_b.torch
    extra = torch.stack(
        (
            (hip_z(env) - STAND) / 0.1,
            m.drive.voltage[:, 0] / B["nominal_V"],
            m.rotation / math.tau,
            m.air_time,
            m.peak / 0.1,
            m.level,
        ),
        dim=1,
    )
    return torch.cat((m.policy, v, contact(env) / 40.0, clearance(env) / 0.1, extra), dim=1).clamp(
        -10.0, 10.0
    )


def state(env):
    data = env.scene["robot"].data
    angular = data.root_ang_vel_b.torch
    linear = data.root_lin_vel_b.torch
    return data, angular, linear, -data.projected_gravity_b.torch[:, 2], hip_z(env)


def failure(env):
    """First termination term. Advance flight/landing state once, before scoring."""
    task, m, t = env.cfg.task, motor(env), seconds(env)
    data, w, v, up, z = state(env)
    f, h = contact(env), clearance(env)
    any_wheel, both = (f > TOUCH).any(1), (f > TOUCH).all(1)
    body = nonwheel_contact(env)
    airborne = (~any_wheel) & (h.min(1).values > 0.002) & (body < TOUCH)
    bad = (body > 2.0) | (v.norm(dim=1) > 8.0) | (w.norm(dim=1) > 55.0)
    bad |= (z < COLLAPSE) & ~airborne
    stable = (up > 0.975) & both & (w[:, :2].norm(dim=1) < 0.7)
    err = (target(env)[:, 0] - v[:, 0]).abs()
    yaw_err = (target(env)[:, 1] - w[:, 2]).abs()
    height_err = (target(env)[:, 2] - z).abs()
    m.error += err
    ok = (up > 0.96) & (err < 0.115) & (yaw_err < 0.35) & (height_err < 0.023)
    # A nearly stationary agent cannot pass a nonzero movement request.
    if task in {"Walk", "Roll", "Turn", "RoughTerrain"}:
        ok &= err < 0.018 + 0.45 * target(env)[:, 0].abs()
    if task == "Turn":
        ok &= yaw_err < 0.055 + 0.4 * target(env)[:, 1].abs()
    if task == "Height":
        ok &= height_err < 0.006 + 0.3 * (STAND - target(env)[:, 2]).abs()
    if task == "Walk":
        left = (h[:, 0] > 0.008) & (f[:, 1] > TOUCH) & (f[:, 0] < 0.5)
        right = (h[:, 1] > 0.008) & (f[:, 0] > TOUCH) & (f[:, 1] < 0.5)
        m.first_lift += left.float()
        m.second_lift += right.float()
        ok &= any_wheel
    else:
        ok &= both
    m.tracked += ok.float()
    m.stable.copy_(torch.where(stable & (err < 0.12), m.stable + STEP, 0.0))
    if task in AIR:
        flight(env, airborne, any_wheel)
        if task in FLIPS:
            # Inversion is legal whenever nothing touches the ground, so it never ends a flight.
            bad |= (up < 0.3) & ~airborne
            bad |= data.projected_gravity_b.torch[:, 1].abs() > 0.65  # sideways roll
        else:
            bad |= up < 0.56
    elif task == "Recovery":
        # Starts reach 90 percent of the steady lean limit. Nothing brings the robot back from 60 degrees.
        bad |= (up < 0.5) | ((t > 2.0) & (up < 0.9))
    else:
        bad |= up < 0.74
    return bad


def flight(env, airborne, any_wheel):
    """Phase bookkeeping of one jump: launch, flight, touchdown. Runs once per policy step."""
    task, m, t = env.cfg.task, motor(env), seconds(env)
    data = env.scene["robot"].data
    com = com_z(env)
    launch = (m.launched == 0) & airborne
    if task == "Landing":
        launch &= t <= 0.04
    else:
        launch &= (t > 0.08) & (t < 1.25) & (data.root_lin_vel_w.torch[:, 2] > 0.12)
    m.launched[launch] = 1.0
    # Takeoff happened between the last step with contact and this one. The midpoint halves the error.
    m.launch_com.copy_(torch.where(launch, 0.5 * (com + m.ground_com), m.launch_com))
    m.ground_com.copy_(torch.where(any_wheel | (m.ground_com == 0.0), com, m.ground_com))
    # The flip angle starts from the torso pitch at takeoff and stays unwrapped, also after touchdown.
    m.rotation.copy_(torch.where(launch, pitch(env), m.rotation))
    m.rotation += data.root_ang_vel_b.torch[:, 1] * STEP * ((m.launched > 0.0) & ~launch)
    active = (m.launched > 0.0) & (m.landed == 0.0)
    flying = active & airborne
    m.air_time += flying * STEP
    # Rise of the whole-robot centre of mass after takeoff. Tucking the legs cannot earn it.
    m.peak.copy_(torch.where(flying, torch.maximum(m.peak, com - m.launch_com), m.peak))
    touchdown = active & any_wheel
    m.landed[touchdown] = 1.0
    m.flight_bonus.copy_(launch.float())
    m.touchdown_bonus.copy_(touchdown.float())
    m.impact.copy_(torch.maximum(impact(env) * m.landed, m.impact))


def tracking(env):
    _, w, v, up, _ = state(env)
    c = target(env)
    e = ((c[:, 0] - v[:, 0]) / 0.22).square() + ((c[:, 1] - w[:, 2]) / 0.48).square()
    balance = torch.exp(-9.0 * (1.0 - up).clamp_min(0.0) - 4.0 * v[:, 1].square())
    active = (contact(env) > TOUCH).any(1)
    return torch.exp(-e) * balance * active


def preparation(env):
    """Crouch, then push. Shared by the jump and the flips. Zero after the launch window closes."""
    t, z = seconds(env), hip_z(env)
    vz = env.scene["robot"].data.root_lin_vel_w.torch[:, 2]
    deep = LOW + 0.15 * (STAND - LOW)
    crouch = torch.exp(-((z - deep) / (0.5 * (STAND - LOW))).square())
    push = (t >= 0.35) & (t < 1.25)
    return 0.2 * crouch * (t < 0.45) + 0.7 * vz.clamp(0.0, 1.5) * push, push


def settle(env):
    _, w, v, up, _ = state(env)
    return torch.exp(-8.0 * (1.0 - up).clamp_min(0.0) - 0.15 * w.square().sum(1) - 2.0 * v.square().sum(1))


def aerial(env):
    """Bounded one-flight trajectory shaping. Recovery rewards require a real landing."""
    task, m = env.cfg.task, motor(env)
    if task in FLIPS:
        return somersault(env)
    up = state(env)[3]
    pre = m.launched == 0.0
    flying = (m.launched > 0.0) & (m.landed == 0.0)
    if task == "Landing":
        load, rise = 0.0, torch.ones_like(up)
    else:
        load = preparation(env)[0]
        rise = (m.peak / target(env)[:, 3].clamp_min(0.01)).clamp(0.0, 1.0)
    level = (0.5 + 0.5 * up).clamp(0.0, 1.0)
    softness = torch.exp(-(m.impact / IMPACT_LIMIT).square())
    recovery = (0.25 + 0.75 * rise) * (0.5 + 0.5 * softness) * settle(env)
    return (
        pre * load
        + flying * (0.4 * rise + 0.6 * level)
        + m.landed * recovery
        + 4.0 * m.flight_bonus
        + 6.0 * m.touchdown_bonus * softness * rise
    )


def somersault(env):
    """Flip reward by phase. Simulation research: see RESEARCH in spec.py.

    crouch    as for a jump
    push      vertical speed plus pitch rate in the flip direction
    tuck      15 to 65 percent of the turn: progress plus folded legs, inversion is expected here
    open      after 65 percent: progress plus legs near the landing pose
    settle    upright and quiet, scaled by how close the total turn is to 360 degrees
    """
    m, sign = motor(env), FLIPS[env.cfg.task]
    data, w, _, _, _ = state(env)
    pre = m.launched == 0.0
    flying = (m.launched > 0.0) & (m.landed == 0.0)
    load, push = preparation(env)
    load = load + 0.5 * (sign * w[:, 1] / 10.0).clamp(0.0, 1.0) * push
    turn = (sign * m.rotation / math.tau).clamp(-0.25, 1.25)
    knee = data.joint_pos.torch[:, m.axes][:, KNEE].mean(1)
    folded = torch.exp(-((knee - CROUCH) / 0.6).square())
    opened = torch.exp(-((knee - NEUTRAL[1]) / 0.6).square())
    shape = torch.where(turn < 0.65, folded * (turn > 0.15), opened)
    straight = torch.exp(-0.03 * (w[:, 0].square() + w[:, 2].square()))
    air = (0.7 * turn.clamp(0.0, 1.0) + 0.3 * shape) * straight
    correct = torch.exp(-((turn - 1.0) * math.tau / 0.5).square())
    softness = torch.exp(-(m.impact / IMPACT_LIMIT).square())
    recovery = (0.1 + 0.9 * correct) * (0.5 + 0.5 * softness) * settle(env)
    return (
        pre * load
        + flying * air
        + m.landed * recovery
        + 4.0 * m.flight_bonus
        + 8.0 * m.touchdown_bonus * softness * correct
    )


def specialty(env):
    task = env.cfg.task
    if task in AIR:
        return aerial(env)
    data, w, v, up, z = state(env)
    k = torch.exp(-((z - target(env)[:, 2]) / 0.025).square())
    if task == "Walk":
        phase = gait(env)
        ref = torch.stack((phase.sin(), -phase.sin()), dim=1).clamp_min(0.0)
        swing = torch.exp(-((clearance(env) - 0.017 * ref) / 0.008).square())
        feet = ((contact(env) > TOUCH) == (ref < 0.18)).float()
        return 0.5 * (swing + feet).mean(1) * k
    if task == "Recovery":
        return k * up.clamp_min(0.0) * torch.exp(-0.2 * w[:, 1].square())
    if task == "Turn":
        return torch.exp(-((target(env)[:, 1] - w[:, 2]) / 0.3).square()) * k
    if task == "Balance":
        distance = data.root_pos_w.torch[:, :2] - env.scene.env_origins[:, :2]
        return k * torch.exp(-10.0 * distance.square().sum(1))
    if task == "RoughTerrain":
        return torch.exp(-0.25 * w[:, :2].square().sum(1)) * k
    if task == "Roll":
        return torch.exp(-10.0 * v[:, 1].square()) * k
    return k


def losses(env):
    m, d = motor(env), env.scene["robot"].data
    change = (m.raw_actions - env.action_manager.prev_action.clamp(-1.0, 1.0)).square().mean(1)
    # Mechanical power of the motors. Spring and rotor coupling torques are not motor work.
    power = (m.drive.motor_rate * m.drive.motor_torque).abs().mean(1)
    bounds = d.soft_joint_pos_limits.torch[:, m.axes]
    q = d.joint_pos.torch[:, m.axes]
    stop = ((q < bounds[..., 0]) | (q > bounds[..., 1])).float().sum(1)
    shin = q[:, HIP] + q[:, KNEE]
    lo, hi = LIMITS["shin"]
    margin = 0.02 * (hi - lo)  # same 0.96 soft factor as the joints
    stop = stop + ((shin < lo + margin) | (shin > hi - margin)).float().sum(1)
    body_v = d.body_link_lin_vel_w.torch[:, m.wheels]
    body_w = d.body_link_ang_vel_w.torch[:, m.wheels]
    slip = torch.stack(
        (body_v[..., 0] - env.cfg.radius * body_w[..., 1], body_v[..., 1] + env.cfg.radius * body_w[..., 0]),
        dim=-1,
    )
    slip = (slip.norm(dim=2).clamp_max(1.0) * (contact(env) > TOUCH)).mean(1)
    return 0.07 * change + 0.008 * power + 0.1 * stop + 0.18 * slip + 0.04 * m.raw_actions.square().mean(1)


def progress(env, env_ids):
    """Promotion requires a survived episode and task-specific evidence. No random phase starts."""
    m, task, ids = motor(env), env.cfg.task, env_ids
    steps = env.episode_length_buf[ids].float()
    success = (steps >= env.max_episode_length) & ~env.termination_manager.terminated[ids]
    if task in AIR:
        success &= (m.launched[ids] > 0.0) & (m.landed[ids] > 0.0) & (m.stable[ids] > 0.4)
        success &= m.impact[ids] < IMPACT_LIMIT
        if task == "Jump":
            success &= m.peak[ids] >= target(env)[ids, 3].abs() * 0.9
        if task in FLIPS:
            success &= (FLIPS[task] * m.rotation[ids] - math.tau).abs() < 0.43
    elif task == "Recovery":
        success &= m.stable[ids] > 0.5
    else:
        success &= m.tracked[ids] > steps * 0.65
        if task == "Walk":
            success &= (m.first_lift[ids] > steps * 0.08) & (m.second_lift[ids] > steps * 0.08)
        if task == "Balance":
            xy = env.scene["robot"].data.root_pos_w.torch[ids, :2] - env.scene.env_origins[ids, :2]
            success &= (xy.norm(dim=1) < 0.2) & ((m.level[ids] == 0.0) | (m.push_count[ids] > 0.0))
    m.last_score[ids] = success.float()
    m.last_height[ids] = m.peak[ids]
    m.last_rotation[ids] = m.rotation[ids]
    m.last_impact[ids] = m.impact[ids]
    m.last_error[ids] = m.error[ids] / steps.clamp_min(1.0)
    if not env.cfg.lock_level:
        change = torch.where(success, 0.08, -0.025) * (steps > 0.0)
        m.level[ids] = (m.level[ids] + change).clamp(0.0, env.cfg.level_cap)
    return {
        "level": m.level[ids].mean(),
        "success": success.float().mean(),
        "vx_mae": m.last_error[ids].mean(),
        "peak_m": m.last_height[ids].mean(),
        "rotation_rad": m.last_rotation[ids].mean(),
        "landing_body_weights": m.last_impact[ids].mean(),
    }
