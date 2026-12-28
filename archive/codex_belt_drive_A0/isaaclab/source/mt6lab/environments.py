"""Isaac Lab 3.0 manager configurations for OVPhysX and Isaac Sim PhysX."""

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

from . import mdp
from .actuation import SixCurrents
from .spec import AIR, D, DR, DT, G, JOINTS, M, NEUTRAL, R, STAND, TASKS, USD


def robot_cfg():
    motors = {}
    for axis, drive in D["drive"].items():
        # Zero implicit PD. All drag is in Drive.tick in SI, once per physics substep.
        motors[axis] = ImplicitActuatorCfg(
            joint_names_expr=[f".*_{axis}_joint"],
            joint_effort_limit=float(drive["effort"]),
            joint_velocity_limit=float(drive["speed"]),
            stiffness=0.0,
            damping=0.0,
            friction=0.0,
            dynamic_friction=0.0,
            viscous_friction=0.0,
            armature=M["inertia"] * drive["ratio"] ** 2,
        )
    return ArticulationCfg(
        prim_path="{ENV_REGEX_NS}/Robot",
        spawn=sim.UsdFileCfg(
            usd_path=str(USD),
            activate_contact_sensors=True,
            articulation_props=[
                PhysxArticulationCfg(
                    enabled_self_collisions=True,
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


def surface(rough, seed, mu, restitution):
    material = sim.RigidBodyMaterialCfg(
        static_friction=mu, dynamic_friction=0.91 * mu, restitution=restitution
    )
    if not rough:
        return AssetBaseCfg(
            prim_path="/World/Ground",
            collision_group=-1,
            spawn=sim.GroundPlaneCfg(
                usd_path=str(Path(__file__).with_name("flat.usda")), physics_material=material, color=None
            ),
        )
    return terrain.TerrainImporterCfg(
        prim_path="/World/Terrain",
        terrain_type="generator",
        physics_material=material,
        terrain_generator=terrain.TerrainGeneratorCfg(
            seed=seed,
            size=(5.0, 5.0),
            num_rows=2,
            num_cols=2,
            border_width=2.0,
            horizontal_scale=0.05,
            vertical_scale=0.001,
            use_cache=False,
            sub_terrains={
                "patches": terrain.HfRandomUniformTerrainCfg(
                    proportion=1.0,
                    noise_range=(-relief, relief),
                    noise_step=0.002,
                    downsampled_scale=0.12,
                    border_width=0.15,
                )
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
    floor = surface(False, 42, D["contact"]["mu"], D["contact"]["restitution"])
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


@configclass
class Events:
    body = mass(["base_link"], DR["body_mass_scale"])
    legs = mass([".*_thigh", ".*_shank", ".*_wheel"], DR["link_mass_scale"])
    com = EventTermCfg(
        func=common.randomize_rigid_body_com,
        mode="startup",
        params={
            "asset_cfg": SceneEntityCfg("robot"),
            "com_range": {k: (-DR["com_shift_m"], DR["com_shift_m"]) for k in "xyz"},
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
    start_level: float = 0.0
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
            self.scene.floor = surface(True, 42, D["contact"]["mu"], D["contact"]["restitution"])


def select(task_name):
    @configclass
    class Selected(Base):
        task: str = task_name

    Selected.__name__ = Selected.__qualname__ = task_name + "Cfg"
    return Selected


for task in TASKS:
    globals()[task + "Cfg"] = select(task)


def configure(cfg, args, folder):
    """Batch-level draws use a referenced layer so the original asset stays unchanged."""
    cfg.sim.device = args.device
    cfg.seed = args.seed
    cfg.scene.num_envs = args.num_envs
    cfg.start_level = float(args.level)
    cfg.lock_level = args.lock_level
    if args.backend == "isaacsim":
        cfg.sim.physics = PhysxCfg()
    rng = random.Random(args.seed)
    cfg.scene.floor = surface(
        cfg.task == "RoughTerrain",
        args.seed,
        rng.uniform(*DR["floor_mu"]),
        rng.uniform(*DR["floor_restitution"]),
    )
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
