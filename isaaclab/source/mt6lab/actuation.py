"""Current-command action with a six-axis, batched, four-quadrant drive model in motor space.

Each leg has motor A on the thigh, motor B on the shin's absolute angle and motor C on the wheel. Current,
back EMF, copper limits, gear friction and backlash belong to the motors. The transmission then maps motor
torque to joint torque and adds the three passive effects a serial articulation cannot represent itself:
the off-diagonal rotor inertia, the knee spring and the end stop of the shin linkage.
Reference: engineering/linkage_equivalence.py, variant "lab".
"""

import torch
from isaaclab.envs.mdp.actions.joint_actions import JointEffortAction

from .spec import (
    ACTOR,
    AUX_W,
    B,
    D,
    DR,
    DT,
    EFFORT,
    G,
    HIP,
    JOINT_SPEED,
    JOINTS,
    KNEE,
    LASH,
    LIMITS,
    LINKS,
    M,
    MODULATION,
    NEUTRAL,
    PEAK,
    RATIO,
    ROTOR,
    SPEED,
    SPRING,
    SPRING_FREE,
    TYPES,
    spring_geometry,
)


def shin_inertia():
    """Pitch inertia of shin plus wheel about their common centre of mass."""
    a, b = LINKS["left_shank"], LINKS["left_wheel"]
    x, z = a["com"][0], a["com"][2] + G["shank"]
    reduced = a["mass"] * b["mass"] / (a["mass"] + b["mass"])
    return a["inertia"][1][1] + reduced * (x * x + z * z)


# The reference halves the weight of old accelerations every 0.5 ms. Same time constant at this step.
FILTER = 1.0 - 0.5 ** (DT / 0.0005)
# Shin end stop as a spring and damper (damping = stiffness * DT) that would stop a free shin and wheel within
# one step. The mass it meets in the robot is larger, so the explicit update stays stable and the stop gives a little.
STOP_STIFFNESS = (ROTOR[1] + shin_inertia()) / DT**2
# Coulomb friction is f * tanh(w * sharpness). The legs use the reference value. A free wheel is light, so its
# slope is limited to what removes the wheel's speed in one step at the highest friction draw.
_wheel = ROTOR[2] + LINKS["left_wheel"]["inertia"][1][1]
SHARPNESS = [20.0, 20.0, _wheel / (DR["friction_scale"][1] * D["drive"]["wheel"]["friction"] * DT)] * 2


def gather_delay(line, delay, signal):
    """Each column of an environment can have its own integer transport delay."""
    line[1:] = line[:-1].clone()
    line[0].copy_(signal)
    return line.gather(0, delay.expand_as(signal).unsqueeze(0))[0]


def motor_speed(joint_speed):
    """(hip, knee, wheel) joint rates to (A, B, C) motor rates. Also valid for angles."""
    w = joint_speed.clone()
    w[:, KNEE] += joint_speed[:, HIP]
    return w


def joint_torque(motor_torque):
    """Transpose of motor_speed: motor B pushes on the hip and the knee joint."""
    tau = motor_torque.clone()
    tau[:, HIP] += motor_torque[:, KNEE]
    return tau


class Drive:
    def __init__(self, count, device, nominal=False, delay=None):
        self.device = device
        self.n = count
        self.nominal = nominal
        self.delay = delay  # fixed action delay in policy steps, for tests

        def constant(values):
            return torch.tensor(values, device=device, dtype=torch.float32)

        self.ratio = constant(RATIO)
        self.speed = constant(SPEED)
        self.effort = constant(EFFORT)
        self.peak = constant(PEAK)
        self.rotor = constant(ROTOR)
        self.neutral = constant(NEUTRAL)
        self.eta = constant([D["drive"][k]["efficiency"] for k in TYPES])
        self.viscous = constant([D["drive"][k]["damping"] for k in TYPES])
        self.coulomb = constant([D["drive"][k]["friction"] for k in TYPES])
        self.sharpness = constant(SHARPNESS)
        self.k = self.ratio * self.eta * M["kt"]
        self.acc_limit = constant([JOINT_SPEED[k] / DT for k in TYPES])  # full speed lost in one step
        self.heat_full = max(0.0, (max(PEAK) ** 2 - M["continuous_A"] ** 2) * M["peak_s"])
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
            "closing",
            "speed_before",
            "acc",
            "motor_torque",
            "drag",
            "motor_rate",
            "torque",
        ):
            setattr(self, key, torch.zeros(count, 6, device=device))
        for key in ("rate", "preload"):  # knee springs, left and right
            setattr(self, key, torch.zeros(count, 2, device=device))
        self.spring_torque = torch.zeros(count, 2, device=device)
        self.stop_torque = torch.zeros(count, 2, device=device)
        self.fresh = torch.ones(count, 1, dtype=torch.bool, device=device)
        self.action_delay = torch.zeros(count, 1, dtype=torch.long, device=device)
        self.obs_delay = torch.zeros_like(self.action_delay)
        self.voc = torch.zeros(count, 1, device=device)
        self.voltage = torch.zeros_like(self.voc)
        self.battery_resistance = torch.zeros_like(self.voc)
        self.resistance = torch.zeros_like(self.voc)
        ticks = DR["action_delay_ticks"] if delay is None else delay
        self.history = torch.zeros(1 + ticks, count, 6, device=device)
        self.sensors = torch.zeros(1 + DR["observation_delay_ticks"], count, ACTOR, device=device)
        self.reset(slice(None))

    def reset(self, ids):
        for x in (
            self.command,
            self.current,
            self.heat,
            self.flank,
            self.takeup,
            self.closing,
            self.acc,
            self.motor_torque,
            self.drag,
            self.motor_rate,
            self.torque,
            self.spring_torque,
            self.stop_torque,
        ):
            x[ids] = 0.0
        self.fresh[ids] = True
        self.history[:, ids] = 0.0
        self.sensors[:, ids] = 0.0
        # Field, nominal value, uniform range.
        for x, value, limits in (
            (self.gain, 1.0, DR["motor_gain"]),
            (self.response, DR["response_s"][0], DR["response_s"]),
            (self.friction, 1.0, DR["friction_scale"]),
            (self.damping, 1.0, DR["damping_scale"]),
            (self.lash, 0.0, [LASH * s for s in DR["lash_scale"]]),
            (self.rate, SPRING["rate_N_m"], [SPRING["rate_N_m"] * s for s in DR["spring_rate_scale"]]),
            (self.preload, SPRING["preload_N"], [SPRING["preload_N"] * s for s in DR["spring_preload_scale"]]),
            (self.resistance, M["resistance"], [M["resistance"] * s for s in DR["motor_resistance_scale"]]),
            (self.voc, B["nominal_V"], [B["min_V"], B["max_V"]]),
            (
                self.battery_resistance,
                B["resistance"],
                [B["resistance"] * s for s in DR["battery_resistance_scale"]],
            ),
        ):
            x[ids] = value if self.nominal else torch.empty_like(x[ids]).uniform_(*limits)
        self.voltage[ids] = self.voc[ids]
        if self.nominal:
            self.action_delay[ids] = self.obs_delay[ids] = 0
        else:
            self.action_delay[ids] = torch.randint_like(self.action_delay[ids], len(self.history))
            self.obs_delay[ids] = torch.randint_like(self.obs_delay[ids], len(self.sensors))
        if self.delay is not None:
            self.action_delay[ids] = self.delay

    def process(self, action):
        self.command.copy_(gather_delay(self.history, self.action_delay, action.clamp(-1.0, 1.0)))

    def electrical(self, speed):
        """Advance the current loops one physics step. speed: motor rates at the gearbox output."""
        # Back EMF has opposite sign when braking. A DC-link dump path is assumed.
        sf = self.current
        sf.add_((self.command * self.peak - sf) * (1 - torch.exp(-DT / self.response)))
        emf = speed * self.ratio * M["kt"]
        # Bus voltage under the total electrical load: V^2 - Voc V + R P = 0.
        power = (sf * emf + self.resistance * sf.square()).clamp_min(0).sum(1, keepdim=True) + AUX_W
        root = (self.voc.square() - 4.0 * self.battery_resistance * power).clamp_min(0.0).sqrt()
        self.voltage = 0.5 * (self.voc + root)
        # I^2 t reservoir. At the peak duration, fold back to continuous current.
        lim = (M["continuous_A"] ** 2 + (self.heat_full - self.heat).clamp_min(0) / DT).sqrt()
        lim = torch.minimum(lim, self.peak)
        volts = (MODULATION * self.voltage - sf.sign() * emf).clamp_min(0.0)
        lim = torch.minimum(lim, volts / self.resistance)
        headroom = ((self.speed - speed.abs()) / (0.1 * self.speed)).clamp(0.0, 1.0)
        lim = lim * torch.where((speed * sf) > 0.0, headroom, 1.0)
        sf.copy_(torch.clamp(sf, -lim, lim))
        self.heat.add_(DT * (sf.square() - M["continuous_A"] ** 2)).clamp_(0.0, self.heat_full)
        # Iron saturation lowers the torque constant at high current.
        droop = 1.0 - M["saturation_at_20A"] * (sf / 20.0).square()
        drive = torch.clamp(sf * self.k * droop * self.gain, -self.effort, self.effort)
        # Backlash: after a torque reversal the unloaded rotor crosses the play before torque returns.
        direction = torch.where(sf.abs() > 0.03, sf.sign(), self.flank)
        reverse = (direction * self.flank) < 0
        self.takeup.copy_(torch.where(reverse, self.lash, self.takeup))
        self.closing.copy_(torch.where(reverse, 0.0, self.closing + DT * drive.abs() / self.rotor))
        self.flank.copy_(direction)
        engaged = self.takeup == 0.0
        self.takeup.sub_(DT * self.closing).clamp_min_(0.0)
        return drive * engaged

    def transmission(self, motor_torque, position, speed):
        """Motor torque to the joint torque the articulation must receive."""
        rate = motor_speed(speed)
        # Gear friction acts on the motor side, so motor B's drag follows hip + knee.
        coulomb = self.friction * self.coulomb * torch.tanh(rate * self.sharpness)
        self.drag.copy_(self.damping * self.viscous * rate + coulomb)
        self.motor_rate.copy_(rate)
        self.motor_torque.copy_(motor_torque)
        net = motor_torque - self.drag
        # Shin end stop, which the simulator cannot express as a single-joint limit.
        # It acts on the angle the shin would reach in this step. Waiting until the limit is passed would let a
        # fast shin travel a full step beyond it. The force always points back inside: a stop never pulls.
        ahead = position[:, HIP] + position[:, KNEE] + DT * rate[:, KNEE]
        lo, hi = LIMITS["shin"]
        self.stop_torque.copy_(-STOP_STIFFNESS * (ahead - ahead.clamp(lo, hi)))
        net[:, KNEE] += self.stop_torque
        tau = joint_torque(net)
        # Off-diagonal rotor inertia of motor B, from the filtered acceleration of the previous step.
        self.speed_before.copy_(torch.where(self.fresh, speed, self.speed_before))
        acc = ((speed - self.speed_before) / DT).clamp(-self.acc_limit, self.acc_limit)
        self.acc.lerp_(acc, FILTER)
        self.speed_before.copy_(speed)
        self.fresh[:] = False
        inertia = self.rotor[KNEE]
        tau[:, HIP] -= inertia * self.acc[:, KNEE]
        tau[:, KNEE] -= inertia * self.acc[:, HIP]
        # Knee spring: internal to the leg, positive (extension) torque on the knee joint only.
        length, arm = spring_geometry(-position[:, KNEE], torch.cos, torch.sin, torch.sqrt)
        self.spring_torque.copy_((self.preload + self.rate * (length - SPRING_FREE)).clamp_min(0.0) * arm)
        tau[:, KNEE] += self.spring_torque
        self.torque.copy_(tau)
        return self.torque

    def tick(self, position, speed):
        return self.transmission(self.electrical(motor_speed(speed)), position, speed)


class SixCurrents(JointEffortAction):
    """Execute at the physics rate. The policy produces normalized motor current at 1/STEP."""

    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        assert self._joint_names == JOINTS, self._joint_names
        self.drive = Drive(env.num_envs, self.device, env.cfg.nominal, env.cfg.action_delay)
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
            "ground_com",
            "launch_com",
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
        data = self._asset.data
        q, qd = data.joint_pos.torch[:, self.axes], data.joint_vel.torch[:, self.axes]
        self._processed_actions.copy_(self.drive.tick(q, qd))
        super().apply_actions()
