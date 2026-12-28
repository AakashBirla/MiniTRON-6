"""Manager terms. The policy sees noisy virtual hardware, the critic also sees physics state."""

import math

import torch
from isaaclab.managers import CommandTerm

from .actuation import gather_delay
from .spec import AIR, B, D, DR, FLIPS, G, LOW, NEUTRAL, STAND, STEP, TASKS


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
        c[:, 2] = STAND - (STAND - LOW) * c[:, 2] * span * (task == "Height")
        if task in FLIPS:
            c[:, 3] = FLIPS[task] * (0.05 + 0.15 * level)
        elif task == "Jump":
            c[:, 3] = 0.015 + 0.035 * level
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

    pitch = rand() * TASKS[task].tilt * scale
    if task == "Recovery":
        pitch = pitch.sign() * (0.16 + pitch.abs())
    q = robot.data.default_joint_pos.torch[ids].clone()
    dq = robot.data.default_joint_vel.torch[ids].clone()
    bend = rand() * 0.02 * scale
    a = (NEUTRAL[0] + bend).clamp(*D["limits"]["hip"])
    b = (NEUTRAL[1] - 2 * bend).clamp(*D["limits"]["knee"])
    q[:, m.axes] = torch.stack([a, b, torch.zeros_like(a)] * 2, dim=1)
    root = robot.data.default_root_pose.torch[ids].clone()
    root[:, :3] = env.scene.env_origins[ids]
    z = G["thigh"] * (a + pitch).cos() + G["shank"] * (a + b + pitch).cos() + env.cfg.radius
    if task == "Landing":
        z += 0.02 + 0.06 * level + rand() * 0.005
    if task == "RoughTerrain":
        z += DR["terrain_relief_m"]
    if task == "Recovery":
        z = z.clamp_min(0.18)  # small free drop for steep tilt, no ground punch-through
    root[:, 2] += z + 0.002
    root[:, 3:] = torch.stack([pitch * 0.0, (pitch / 2).sin(), pitch * 0.0, (pitch / 2).cos()], dim=1)
    v = robot.data.default_root_vel.torch[ids].clone()
    v[:, 0] = 0.035 * scale * rand()
    v[:, 4] = 0.12 * scale * rand()
    robot.write_root_pose_to_sim_index(root_pose=root, env_ids=ids)
    robot.write_root_velocity_to_sim_index(root_velocity=v, env_ids=ids)
    robot.write_joint_position_to_sim_index(position=q, env_ids=ids)
    robot.write_joint_velocity_to_sim_index(velocity=dq, env_ids=ids)


def disturb(env, env_ids):
    m, robot = motor(env), env.scene["robot"]
    scale = TASKS[env.cfg.task].push * m.level[env_ids]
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
    any_wheel, both = (f > 0.7).any(1), (f > 0.7).all(1)
    bad = (z < 0.11) | (nonwheel_contact(env) > 2.0) | (v.norm(dim=1) > 8.0) | (w.norm(dim=1) > 55.0)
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
        left = (h[:, 0] > 0.008) & (f[:, 1] > 0.7) & (f[:, 0] < 0.5)
        right = (h[:, 1] > 0.008) & (f[:, 0] > 0.7) & (f[:, 1] < 0.5)
        m.first_lift += left.float()
        m.second_lift += right.float()
        ok &= any_wheel
    else:
        ok &= both
    m.tracked += ok.float()
    m.stable.copy_(torch.where(stable & (err < 0.12), m.stable + STEP, 0.0))
    if task in AIR:
        airborne = (~any_wheel) & (h.min(1).values > 0.002)
        launch = (m.launched == 0) & airborne
        if task == "Landing":
            launch &= t <= 0.04
        else:
            launch &= (t > 0.08) & (t < 1.25) & (data.root_lin_vel_w.torch[:, 2] > 0.12)
        m.launched[launch] = 1.0
        active = (m.launched > 0.0) & (m.landed == 0.0)
        flying = active & airborne
        m.air_time += flying * STEP
        m.rotation += w[:, 1] * STEP * flying
        # Both wheel clearance and root rise must be earned. Tucking alone is insufficient.
        rise = torch.minimum(h.min(1).values, z - STAND)
        m.peak.copy_(torch.where(flying, torch.maximum(m.peak, rise), m.peak))
        touchdown = active & any_wheel
        m.landed[touchdown] = 1.0
        m.flight_bonus.copy_(launch.float())
        m.touchdown_bonus.copy_(touchdown.float())
        peak = (
            torch.stack(
                [
                    env.scene[k].data.net_normal_forces_w_history.torch.norm(dim=-1)
                    for k in ("left_contact", "right_contact")
                ],
                dim=-1,
            )
            .flatten(1)
            .max(1)
            .values
        )
        m.impact.copy_(torch.maximum(peak * m.landed, m.impact))
        if task in FLIPS:
            # Inversion is legal only while airborne. Track directed, unwrapped pitch.
            bad |= (up < 0.3) & ~(active & ~any_wheel)
            bad |= data.projected_gravity_b.torch[:, 1].abs() > 0.65
        else:
            bad |= up < 0.56
    elif task == "Recovery":
        bad |= (up < 0.20) | ((t > 2.0) & (up < 0.78))
    else:
        bad |= up < 0.74
    return bad


def tracking(env):
    _, w, v, up, _ = state(env)
    c = target(env)
    e = ((c[:, 0] - v[:, 0]) / 0.22).square() + ((c[:, 1] - w[:, 2]) / 0.48).square()
    balance = torch.exp(-9.0 * (1.0 - up).clamp_min(0.0) - 4.0 * v[:, 1].square())
    active = (contact(env) > 0.7).any(1)
    return torch.exp(-e) * balance * active


def aerial(env):
    """Bounded one-flight trajectory shaping. Recovery rewards require a real landing."""
    task, m, t = env.cfg.task, motor(env), seconds(env)
    data, w, v, up, z = state(env)
    goal = target(env)[:, 3].abs().clamp_min(0.01)
    pre = m.launched == 0.0
    flying = (m.launched > 0.0) & (m.landed == 0.0)
    rise = (m.peak / goal).clamp(0.0, 1.0)
    correct = torch.ones_like(up)
    motion = (0.5 + 0.5 * up).clamp(0.0, 1.0)
    if task in FLIPS:
        angle = FLIPS[task] * m.rotation
        correct = torch.exp(-((angle - math.tau) / 0.5).square())
        motion = (angle / math.tau).clamp(0.0, 1.0) * torch.exp(-0.03 * w[:, 0].square())
    if task == "Landing":
        rise = torch.ones_like(rise)
    vz = data.root_lin_vel_w.torch[:, 2]
    crouch = torch.exp(-((z - (STAND - 0.04)) / 0.035).square())
    load = 0.2 * crouch * (t < 0.45) + 0.7 * vz.clamp(0.0, 1.0) * (t >= 0.35) * (t < 1.25)
    flight = 0.4 * rise + 0.6 * motion
    softness = torch.exp(-(m.impact / 175.0).square())
    settle = torch.exp(-8.0 * (1.0 - up).clamp_min(0.0) - 0.15 * w.square().sum(1) - 2.0 * v.square().sum(1))
    recovery = (0.25 + 0.75 * correct * rise) * (0.5 + 0.5 * softness) * settle
    return (
        pre * load
        + flying * flight
        + m.landed * recovery
        + 4.0 * m.flight_bonus
        + 6.0 * m.touchdown_bonus * softness * correct * rise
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
        feet = ((contact(env) > 0.7) == (ref < 0.18)).float()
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
    speed = d.joint_vel.torch[:, m.axes]
    power = (speed * m.processed_actions).abs().mean(1)
    bounds = d.soft_joint_pos_limits.torch[:, m.axes]
    q = d.joint_pos.torch[:, m.axes]
    stop = ((q < bounds[..., 0]) | (q > bounds[..., 1])).float().sum(1)
    body_v = d.body_link_lin_vel_w.torch[:, m.wheels]
    body_w = d.body_link_ang_vel_w.torch[:, m.wheels]
    slip = torch.stack(
        (body_v[..., 0] - env.cfg.radius * body_w[..., 1], body_v[..., 1] + env.cfg.radius * body_w[..., 0]),
        dim=-1,
    )
    slip = (slip.norm(dim=2).clamp_max(1.0) * (contact(env) > 0.7)).mean(1)
    return 0.07 * change + 0.008 * power + 0.1 * stop + 0.18 * slip + 0.04 * m.raw_actions.square().mean(1)


def progress(env, env_ids):
    """Promotion requires a survived episode and task-specific evidence. No random phase starts."""
    m, task, ids = motor(env), env.cfg.task, env_ids
    steps = env.episode_length_buf[ids].float()
    success = (steps >= env.max_episode_length) & ~env.termination_manager.terminated[ids]
    if task in AIR:
        success &= (m.launched[ids] > 0.0) & (m.landed[ids] > 0.0) & (m.stable[ids] > 0.4)
        success &= m.impact[ids] < 170.0
        if task != "Landing":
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
        m.level[ids] = (m.level[ids] + change).clamp(0.0, 1.0)
    return {
        "level": m.level[ids].mean(),
        "success": success.float().mean(),
        "vx_mae": m.last_error[ids].mean(),
        "peak_m": m.last_height[ids].mean(),
        "rotation_rad": m.last_rotation[ids].mean(),
        "landing_N": m.last_impact[ids].mean(),
    }
