"""Current-command action with a six-axis, batched, four-quadrant drive approximation."""

import torch
from isaaclab.envs.mdp.actions.joint_actions import JointEffortAction

from .spec import ACTOR, B, D, DR, DT, EFFORT, JOINTS, M, NEUTRAL, RATIO, SPEED, TYPES


def gather_delay(line, delay, signal):
    """Each column of an environment can have its own integer transport delay."""
    line[1:] = line[:-1].clone()
    line[0].copy_(signal)
    return line.gather(0, delay.expand_as(signal).unsqueeze(0))[0]


class Drive:
    def __init__(self, count, device):
        self.device = device
        self.n = count

        def constant(values):
            return torch.tensor(values, device=device, dtype=torch.float32)

        self.ratio = constant(RATIO)
        self.speed = constant(SPEED)
        self.effort = constant(EFFORT)
        self.neutral = constant(NEUTRAL)
        self.eta = constant([D["drive"][k]["efficiency"] for k in TYPES])
        self.viscous = constant([D["drive"][k]["damping"] for k in TYPES])
        self.coulomb = constant([D["drive"][k]["friction"] for k in TYPES])
        self.k = self.ratio * self.eta * M["kt"]
        self.heat_full = max(0.0, (M["peak_A"] ** 2 - M["continuous_A"] ** 2) * M["peak_s"])
        for key in (
            "command",
            "current",
            "heat",
            "gain",
            "response",
            "friction",
            "damping",
            "lash",
            "flank",
            "takeup",
            "torque",
        ):
            setattr(self, key, torch.zeros(count, 6, device=device))
        self.action_delay = torch.zeros(count, 1, dtype=torch.long, device=device)
        self.obs_delay = torch.zeros_like(self.action_delay)
        self.voc = torch.zeros(count, 1, device=device)
        self.voltage = torch.zeros_like(self.voc)
        self.history = torch.zeros(1 + DR["action_delay_ticks"], count, 6, device=device)
        self.sensors = torch.zeros(1 + DR["observation_delay_ticks"], count, ACTOR, device=device)
        self.reset(slice(None))

    def reset(self, ids):
        for x in (self.command, self.current, self.heat, self.flank, self.takeup, self.torque):
            x[ids] = 0.0
        self.history[:, ids] = 0.0
        self.sensors[:, ids] = 0.0
        for x, field in (
            (self.gain, "motor_gain"),
            (self.response, "response_s"),
            (self.friction, "friction_scale"),
            (self.damping, "damping_scale"),
            (self.lash, "lash_rad"),
        ):
            x[ids] = torch.empty_like(x[ids]).uniform_(*DR[field])
        self.voc[ids] = torch.empty_like(self.voc[ids]).uniform_(B["min_V"], B["max_V"])
        self.voltage[ids] = self.voc[ids]
        self.action_delay[ids] = torch.randint_like(self.action_delay[ids], len(self.history))
        self.obs_delay[ids] = torch.randint_like(self.obs_delay[ids], len(self.sensors))

    def process(self, action):
        self.command.copy_(gather_delay(self.history, self.action_delay, action.clamp(-1.0, 1.0)))

    def tick(self, speed):
        # Back EMF has opposite sign when braking. A DC-link dump path is assumed.
        sf = self.current
        sf.add_((self.command * M["peak_A"] - sf) * (1 - torch.exp(-DT / self.response)))
        emf = speed * self.ratio * M["kt"]
        copper = M["resistance"] * sf.square()
        power = (sf * emf + copper).clamp_min(0).sum(1, keepdim=True)
        bus_i = power / (0.89 * self.voltage.clamp_min(1.0))
        self.voltage = (self.voc - B["resistance"] * bus_i).clamp_min(0.0)
        # I^2 t reservoir. At the peak duration, fold back to continuous current.
        lim = (M["continuous_A"] ** 2 + (self.heat_full - self.heat).clamp_min(0) / DT).sqrt()
        lim = lim.clamp_max(M["peak_A"])
        volts = (0.9 * self.voltage - sf.sign() * emf).clamp_min(0.0)
        lim = torch.minimum(lim, volts / M["resistance"])
        headroom = ((self.speed - speed.abs()) / (0.1 * self.speed)).clamp(0.0, 1.0)
        lim = lim * torch.where((speed * sf) > 0.0, headroom, 1.0)
        sf.copy_(torch.clamp(sf, -lim, lim))
        self.heat.add_(DT * (sf.square() - M["continuous_A"] ** 2)).clamp_(0.0, self.heat_full)
        # Approximate belt or gearbox play by unloading during flank reversal. The
        # take-up speed is a bounded estimator, not a second simulated rotor DOF.
        direction = torch.where(sf.abs() > 0.03, sf.sign(), self.flank)
        reverse = (direction * self.flank) < 0
        self.takeup.copy_(torch.where(reverse, self.lash, self.takeup))
        self.flank.copy_(direction)
        self.takeup.sub_(DT * (0.1 + 2.0 * sf.abs() / M["peak_A"])).clamp_min_(0.0)
        drive = sf * self.k * self.gain * (self.takeup == 0.0)
        drag = self.damping * self.viscous * speed + self.friction * self.coulomb * torch.tanh(speed * 10.0)
        self.torque.copy_(torch.clamp(drive - drag, -self.effort, self.effort))
        return self.torque


class SixCurrents(JointEffortAction):
    """Execute at the physics rate. The policy produces normalized Iq at 1/STEP."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        assert self._joint_names == JOINTS, self._joint_names
        self.drive = Drive(env.num_envs, self.device)
        self.wheels = self._asset.find_bodies(["left_wheel", "right_wheel"], preserve_order=True)[0]
        self.level = torch.full((env.num_envs,), env.cfg.start_level, device=self.device)
        self.policy = torch.zeros(env.num_envs, ACTOR, device=self.device)
        self.last_score = torch.zeros(env.num_envs, device=self.device)
        self.last_height = self.last_score.clone()
        self.last_rotation = self.last_score.clone()
        self.last_impact = self.last_score.clone()
        self.last_error = self.last_score.clone()
        self.axes = self._joint_ids
        self.phase_fields = (
            "launched",
            "air_time",
            "landed",
            "rotation",
            "peak",
            "impact",
            "tracked",
            "stable",
            "first_lift",
            "second_lift",
            "error",
            "push_count",
            "flight_bonus",
            "touchdown_bonus",
        )
        for field in self.phase_fields:
            setattr(self, field, torch.zeros(env.num_envs, device=self.device))

    def reset(self, env_ids=None):
        ids = slice(None) if env_ids is None else env_ids
        super().reset(ids)
        self.drive.reset(ids)
        self._processed_actions[ids] = 0.0
        for field in self.phase_fields:
            getattr(self, field)[ids] = 0.0

    def process_actions(self, actions):
        self._raw_actions.copy_(actions.clamp(-1.0, 1.0))
        self.drive.process(self._raw_actions)

    def apply_actions(self):
        speed = self._asset.data.joint_vel.torch[:, self.axes]
        self._processed_actions.copy_(self.drive.tick(speed))
        super().apply_actions()
