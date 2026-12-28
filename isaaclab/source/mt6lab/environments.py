"""Isaac Lab 3.0 manager configurations for OVPhysX and Isaac Sim PhysX.

FrontFlip and BackFlip carry research = True. They exist for simulation studies. The drive limits in
design.json give about 0.2 s of flight (engineering/dynamics/jump_results.json), so the budget hardware is not expected to complete a flip.
"""

import random
from pathlib import Path

import isaaclab.envs.mdp as common
import isaaclab.sim as sim
import isaaclab.terrains as terrain
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.managers import (
    CommandTermCfg,
    CurriculumTermCfg,
    EventTermCfg,
    ObservationGroupCfg,
    ObservationTermCfg,
    RewardTermCfg,
    SceneEntityCfg,
    TerminationTermCfg,
)
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg, ImuCfg
from isaaclab.utils import configclass
from isaaclab.visualizers import VisualizerCfg
from isaaclab_ov.physics import OvPhysxCfg
from isaaclab_physx.physics import PhysxCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg, PhysxRigidBodyCfg
from isaaclab_physx.sim.spawners.materials import PhysxRigidBodyMaterialCfg

from . import mdp
from .actuation import SixCurrents
from .spec import (
    AIR,
    ARMATURE,
    D,
    DR,
    DT,
    G,
    JOINT_EFFORT,
    JOINT_SPEED,
    JOINTS,
    NEUTRAL,
    R,
    RESEARCH,
    STAGES,
    STAND,
    TASKS,
    USD,
)


def robot_cfg():
    motors = {}
    for axis in D["drive"]:
        # Zero implicit PD and friction. Drive.tick computes every joint torque once per physics step,
        # with drag in motor space. The effort limit covers the motors only: the simulator applies the
        # commanded torque as it is, including the spring, the end stop and the rotor coupling.
        motors[axis] = ImplicitActuatorCfg(
            joint_names_expr=[f".*_{axis}_joint"],
            joint_effort_limit=JOINT_EFFORT[axis],
            joint_velocity_limit=JOINT_SPEED[axis],
            stiffness=0.0,
            damping=0.0,
            friction=0.0,
            dynamic_friction=0.0,
            viscous_friction=0.0,
            armature=ARMATURE[axis],
        )
    return ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim.UsdFileCfg(
            usd_path=str(USD),
            activate_contact_sensors=True,
            articulation_props=[
                PhysxArticulationCfg(
                    enabled_self_collisions=False,  # as in the USD: legal poses cannot touch themselves
                    solver_position_iteration_count=12,
                    solver_velocity_iteration_count=4,
                )
            ],
            rigid_props=[PhysxRigidBodyCfg(max_depenetration_velocity=1.5, enable_gyroscopic_forces=True)],
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, STAND + 0.002), joint_pos=dict(zip(JOINTS, NEUTRAL))
        ),
        actuators=motors,
        soft_joint_pos_limit_factor=0.96,
    )


def surface(rough, seed):
    """The floor multiplies by 1, so each robot's randomized wheel material is the contact pair's value."""
    material = PhysxRigidBodyMaterialCfg(
        static_friction=1.0,
        dynamic_friction=1.0,
        restitution=1.0,
        friction_combine_mode="multiply",
        restitution_combine_mode="multiply",
    )
    if not rough:
        return AssetBaseCfg(
            prim_path="/World/Ground",
            collision_group=-1,
            spawn=sim.GroundPlaneCfg(
                usd_path=str(Path(__file__).with_name("flat.usda")), physics_material=material, color=None
            ),
        )
    relief = DR["terrain_relief_m"]
    return terrain.TerrainImporterCfg(
        prim_path="/World/Terrain",
        terrain_type="generator",
        physics_material=material,
        terrain_generator=terrain.TerrainGeneratorCfg(
            seed=seed,
            size=(5.0, 5.0),
            num_rows=2,
            num_cols=4,
            border_width=2.0,
            horizontal_scale=0.05,
            vertical_scale=0.001,
            use_cache=False,
            curriculum=True,  # one column per relief step, mdp.reset_pose picks the column by level
            sub_terrains={
                f"relief_{part}": terrain.HfRandomUniformTerrainCfg(
                    proportion=0.25,
                    noise_range=(-relief * part / 4, relief * part / 4),
                    noise_step=0.001,
                    downsampled_scale=0.1,
                    border_width=0.15,
                )
                for part in (1, 2, 3, 4)
            },
        ),
    )


def sensor(body):
    return ContactSensorCfg(
        prim_path="{ENV_REGEX_NS}/Robot/" + body,
        update_period=0.0,
        history_length=D["simulation"]["decimation"],
        force_threshold=0.7,
    )


@configclass
class Scene(InteractiveSceneCfg):
    floor = surface(False, 42)
    robot = robot_cfg()
    imu = ImuCfg(
        prim_path="{ENV_REGEX_NS}/Robot/base_link",
        offset=ImuCfg.OffsetCfg(pos=tuple(G["imu"])),
        update_period=0.0,
    )
    left_contact = sensor("left_wheel")
    right_contact = sensor("right_wheel")
    torso_contact = sensor("base_link")
    thigh_contact = sensor(".*_thigh")
    shank_contact = sensor(".*_shank")
    light = AssetBaseCfg(prim_path="/World/Light", spawn=sim.DomeLightCfg(intensity=1700.0))


@configclass
class Actions:
    currents = common.JointEffortActionCfg(
        class_type=SixCurrents, asset_name="robot", joint_names=JOINTS, preserve_order=True
    )


@configclass
class Actor(ObservationGroupCfg):
    sensor_packet = ObservationTermCfg(func=mdp.observations)


@configclass
class Critic(ObservationGroupCfg):
    oracle_packet = ObservationTermCfg(func=mdp.privileged)


@configclass
class Observations:
    policy = Actor()
    critic = Critic()


@configclass
class Commands:
    goal = CommandTermCfg(class_type=mdp.Goal, resampling_time_range=(2.5, 4.0))


def mass(names, limits):
    return EventTermCfg(
        func=common.randomize_rigid_body_mass,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=names),
            "mass_distribution_params": tuple(limits),
            "operation": "scale",
            "recompute_inertia": True,
        },
    )


def shift(names, limit):
    return EventTermCfg(
        func=common.randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot", body_names=names),
            "com_range": {k: (-limit, limit) for k in "xyz"},
        },
    )


LEGS = [".*_thigh", ".*_shank", ".*_wheel"]


@configclass
class Events:
    body = mass(["base_link"], DR["body_mass_scale"])
    legs = mass(LEGS, DR["link_mass_scale"])
    body_com = shift(["base_link"], DR["body_com_shift_m"])
    legs_com = shift(LEGS, DR["link_com_shift_m"])
    tyre = EventTermCfg(
        func=common.randomize_rigid_body_material,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "static_friction_range": tuple(DR["floor_mu"]),
            "dynamic_friction_range": tuple(0.91 * x for x in DR["floor_mu"]),
            "restitution_range": tuple(DR["floor_restitution"]),
            "num_buckets": 256,
            "make_consistent": True,
        },
    )
    pose = EventTermCfg(func=mdp.reset_pose, mode="reset")
    impulse = EventTermCfg(func=mdp.disturb, mode="interval", interval_range_s=tuple(DR["push_interval_s"]))


@configclass
class Rewards:
    tracking = RewardTermCfg(func=mdp.tracking, weight=2.0)
    objective = RewardTermCfg(func=mdp.specialty, weight=1.0)
    wear = RewardTermCfg(func=mdp.losses, weight=-1.0)
    failure = RewardTermCfg(func=common.is_terminated, weight=-70.0)


@configclass
class Ends:
    fall = TerminationTermCfg(func=mdp.failure)
    timeout = TerminationTermCfg(func=common.time_out, time_out=True)


@configclass
class Curriculum:
    proficiency = CurriculumTermCfg(func=mdp.progress)


@configclass
class Base(ManagerBasedRLEnvCfg):
    task: str = "Balance"
    radius: float = R
    research: bool = False  # simulation research only, not expected on the budget hardware
    nominal: bool = False  # no randomization, delay or backlash. For probes and controller checks.
    action_delay: int | None = None  # fixed action delay in policy steps, for tests
    start_level: float = 0.0
    level_cap: float = 1.0
    push_scale: float = 1.0
    lock_level: bool = False
    scene = Scene(num_envs=64, env_spacing=4.0, clone_in_fabric=False)
    actions = Actions()
    commands = Commands()
    observations = Observations()
    events = Events()
    rewards = Rewards()
    terminations = Ends()
    curriculum = Curriculum()

    def __post_init__(self):
        t = TASKS[self.task]
        self.decimation = D["simulation"]["decimation"]
        self.episode_length_s = float(t.seconds)
        self.sim.dt = DT
        self.sim.render_interval = self.decimation
        self.sim.physics = OvPhysxCfg()
        self.sim.default_visualizer_cfg = VisualizerCfg(eye=(1.2, 1.2, 0.9), lookat=(0.0, 0.0, 0.24))
        self.rewards.tracking.weight = float(t.tracking)
        self.rewards.objective.weight = float(t.special)
        if self.task in AIR:
            self.events.impulse = None
            self.commands.goal.resampling_time_range = (8.0, 9.0)
        if self.task == "RoughTerrain":
            self.scene.floor = surface(True, 42)


def select(task_name):
    @configclass
    class Selected(Base):
        task: str = task_name
        research: bool = task_name in RESEARCH

    Selected.__name__ = Selected.__qualname__ = task_name + "Cfg"
    return Selected


for task in TASKS:
    globals()[task + "Cfg"] = select(task)


def configure(cfg, args, folder):
    """The wheel radius is one draw per run, in a referenced layer so the original asset stays unchanged."""
    cfg.sim.device = args.device
    cfg.seed = args.seed
    cfg.scene.num_envs = args.num_envs
    cfg.start_level = float(args.level)
    cfg.lock_level = args.lock_level
    cfg.action_delay = getattr(args, "action_delay", None)
    if args.stage:
        stage = STAGES[args.stage]
        cfg.level_cap, cfg.push_scale = stage.cap, stage.push
    if args.backend == "isaacsim":
        cfg.sim.physics = PhysxCfg()
    rng = random.Random(args.seed)
    if cfg.task == "RoughTerrain":
        cfg.scene.floor = surface(True, args.seed)
    if getattr(args, "nominal", False):
        cfg.nominal = True
        events = cfg.events
        events.body = events.legs = events.body_com = events.legs_com = events.impulse = None
        contact = D["contact"]
        events.tyre.params.update(
            static_friction_range=(contact["mu"],) * 2,
            dynamic_friction_range=(0.91 * contact["mu"],) * 2,
            restitution_range=(contact["restitution"],) * 2,
        )
        return
    delta = DR["wheel_radius_offset_m"]
    cfg.radius = R + rng.uniform(-delta, delta)
    cfg.scene.robot.init_state.pos = (0.0, 0.0, STAND + 0.002 + cfg.radius - R)
    overlay = Path(folder) / "wheel_tolerance.usda"
    overlay.write_text(
        '#usda 1.0\n(\n    defaultPrim = "Robot"\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n'
        'def Xform "Robot" (prepend references = @'
        + str(USD)
        + "@</Robot>)\n{\n"
        + "".join(
            f'    over "{s}_wheel"\n    {{\n        over "collision"\n        {{\n'
            f"            double radius = {cfg.radius:.12g}\n        }}\n    }}\n"
            for s in ("left", "right")
        )
        + "}\n"
    )
    cfg.scene.robot.spawn.usd_path = str(overlay)
