"""Simulation, validation, checkpoint evaluation and opt-in training entry points."""

import argparse
import json
import tempfile
import time
from datetime import datetime
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.utils import instantiate

from .spec import (
    ACTOR,
    CRITIC,
    D,
    EFFORT,
    HIP,
    JOINTS,
    JOINT_SPEED,
    KNEE,
    LIMITS,
    MOTORS,
    NEUTRAL,
    PEAK,
    RESEARCH,
    SPEED,
    STAGES,
    STEP,
    TASKS,
    TYPES,
    USD,
    WHEEL,
    ident,
)


def arguments(mode):
    p = argparse.ArgumentParser(description=f"MiniTRON-6 / {mode}")
    p.add_argument("--task", choices=[ident(t) for t in TASKS])
    p.add_argument("--stage", type=int, choices=STAGES, help="Curriculum stage: sets task, level, cap and push")
    p.add_argument("--num_envs", type=int, default={"preview": 1, "train": 256}.get(mode, 4))
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--level", type=float, help="Start difficulty in [0, 1]")
    p.add_argument("--lock_level", action="store_true", default=mode == "play")
    p.add_argument("--backend", choices=["ovphysx", "isaacsim"], default="ovphysx")
    if mode in ("play", "export", "train"):
        p.add_argument("--checkpoint", type=Path, required=mode == "play")
    if mode == "export":
        p.add_argument("--untrained", action="store_true", help="Export a randomly initialised network")
    if mode == "train":
        p.add_argument("--iterations", type=int)
        p.add_argument("--resume", action="store_true", help="Also reload optimizer and iteration count")
        p.add_argument("--start_training", action="store_true", required=True)
    if mode == "check":
        p.add_argument("--probe", action="store_true", help="Nominal model probes instead of task rollouts")
        p.add_argument("--action_delay", type=int, choices=range(6), help="Fixed action delay in policy steps")
        p.add_argument("--balance", type=float, metavar="SECONDS", help="Run the hand-written balance controller")
        p.add_argument(
            "--probe_onnx", action="store_true", help="Check an untrained network in temporary storage"
        )
    if mode in ("preview", "check"):
        p.add_argument("--nominal", action="store_true", help="No randomization, delay or backlash")
    if mode in ("preview", "play", "check"):
        p.add_argument("--steps", type=int, default={"preview": 1000, "check": 200, "play": 3000}[mode])
    if mode == "export":
        p.add_argument("--output", type=Path, default=Path("exported"))
    add_launcher_args(p)
    args = p.parse_args()
    stage = STAGES.get(args.stage)
    if stage:
        choices = [ident(t) for t in stage.tasks]
        if args.task and args.task not in choices:
            p.error(f"Stage {args.stage} ({stage.name}) uses {choices}")
        args.task = args.task or choices[0]
    args.task = args.task or ident("Balance")
    if args.level is None:
        args.level = (stage.cap if stage else 1.0) if mode == "play" else (stage.level if stage else 0.0)
    if getattr(args, "probe", False):
        args.nominal = True
    if not 0 <= args.level <= 1 or args.num_envs <= 0:
        p.error("Level must be in [0,1] and num_envs positive")
    if getattr(args, "resume", False) and not args.checkpoint:
        p.error("--resume requires --checkpoint")
    if mode == "export" and bool(args.checkpoint) == args.untrained:
        p.error("Give either --checkpoint or --untrained")
    if getattr(args, "checkpoint", None) and not args.checkpoint.is_file():
        p.error("Checkpoint does not exist")
    if args.device is None:
        args.device = "cuda:0"
    return args


def host_memory():
    """Isaac Lab asks for page-locked CPU buffers, which Warp can only get from a working NVIDIA driver.

    Without one, use ordinary host memory. This changes copy speed, not results.
    """
    import warp as wp

    wp.init()
    if not wp.is_cuda_available():
        cpu = wp.get_device("cpu")
        cpu.pinned_allocator = cpu.default_allocator


def runner_for(env, args, run_dir=None):
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
    from isaaclab_rl.rsl_rl.utils import (
        check_rsl_rl_version,
        create_rsl_rl_runner,
        handle_deprecated_rsl_rl_cfg,
    )
    from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry

    agent = load_cfg_from_registry(args.task, "rsl_rl_cfg_entry_point")
    agent = handle_deprecated_rsl_rl_cfg(agent, check_rsl_rl_version())
    agent.device, agent.seed = env.device, args.seed
    wrapper = RslRlVecEnvWrapper(env, clip_actions=agent.clip_actions)
    runner = create_rsl_rl_runner(wrapper, agent, log_dir=run_dir)
    if getattr(args, "checkpoint", None):
        cfg = None if getattr(args, "resume", False) else {"actor": True, "critic": True}
        runner.load(str(args.checkpoint), load_cfg=cfg, map_location=env.device)
    return wrapper, runner, agent


def iterations_of(checkpoint):
    """Learning iterations stored in a checkpoint. A file saved before any learning counts as untrained."""
    import torch

    return int(torch.load(checkpoint, map_location="cpu", weights_only=False)["iter"]) if checkpoint else 0


def export(runner, wrapper, directory, iterations=0):
    import numpy as np
    import onnx
    from onnx.reference import ReferenceEvaluator
    import torch

    dest = Path(directory)
    dest.mkdir(exist_ok=True, parents=True)
    policy = runner.get_inference_policy(device=wrapper.unwrapped.device)
    obs = wrapper.get_observations()[:1]
    # One real observation plus 63 random ones over the clipped input range.
    samples = [obs["policy"].clone()]
    samples += [(20.0 * torch.rand_like(samples[0]) - 10.0) for _ in range(63)]
    expected = []
    with torch.no_grad():
        for sample in samples:
            obs["policy"] = sample
            expected.append(policy(obs).detach().cpu().numpy())
    runner.export_policy_to_onnx(path=str(dest), filename="policy.onnx")
    graph = onnx.load(dest / "policy.onnx")
    onnx.checker.check_model(graph)
    name, model = graph.graph.input[0].name, ReferenceEvaluator(graph)
    prediction = [model.run(None, {name: sample.cpu().numpy()})[0] for sample in samples]
    np.testing.assert_allclose(prediction, expected, atol=2e-5, rtol=2e-4)
    metadata = dict(
        task=wrapper.unwrapped.cfg.task,
        design=D["revision"],
        trained=iterations > 0,
        learning_iterations=iterations,
        simulation_research_only=wrapper.unwrapped.cfg.task in RESEARCH,
        joint_order=JOINTS,
        action_order=MOTORS,
        action_note="motor currents. Motor A turns the thigh, motor B the shin's absolute angle, C the wheel",
        measurement_note="hip = A, knee = B - A, for angles and rates",
        input_shape=[1, ACTOR],
        output_shape=[1, 6],
        rate_hz=1.0 / STEP,
        speed_scaling=SPEED,
        neutral_pose=NEUTRAL,
        output_peak_A=PEAK,
        motor_effort_ceiling_Nm=EFFORT,
        clip=[-1.0, 1.0],
        learned_normalization=False,
    )
    (dest / "mapping.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return float(np.max(np.abs(np.array(prediction) - np.array(expected))))


def check(env, args, temp):
    """Zero and random actions with value, shape, limit and contact checks. No learning."""
    import torch
    from .mdp import clearance, contact, motor

    robot, m = env.scene["robot"], motor(env)
    n, d = env.num_envs, m.drive
    assert not robot.is_fixed_base and robot.num_joints == 6
    assert robot.num_bodies == 7 and robot.find_joints(JOINTS, preserve_order=True)[1] == JOINTS
    assert env.action_space.shape == (n, 6)
    assert args.steps >= 20, "At least 20 steps per action regime"
    out = dict(
        task=args.task,
        research_only=env.cfg.research,
        envs=n,
        backend=args.backend,
        device=env.device,
        seed=args.seed,
        level=args.level,
        policy=ACTOR,
        critic=CRITIC,
        actions=6,
        steps_per_regime=args.steps,
        radius=env.cfg.radius,
    )
    span = torch.tensor([LIMITS["hip"], LIMITS["knee"], LIMITS["shin"]], device=env.device)
    top = torch.tensor([JOINT_SPEED[k] for k in TYPES], device=env.device)
    with torch.no_grad():
        for regime in ("zero", "random"):
            obs, _ = env.reset()
            assert obs["policy"].shape == (n, ACTOR) and obs["critic"].shape == (n, CRITIC)
            peaks = torch.zeros(2, device=env.device)
            over = torch.zeros(3, device=env.device)
            falls, timeouts, rsum, gyro, min_gap, rate = 0, 0, 0.0, 0.0, 1.0, 0.0
            shin_over, overspeed = [], 0
            for _ in range(args.steps):
                a = torch.zeros_like(m.raw_actions)
                if regime == "random":
                    a.uniform_(-1.0, 1.0)
                obs, reward, term, timeout, _ = env.step(a)
                w = env.scene["imu"].data.ang_vel_b.torch
                forces = contact(env)
                q, qd = robot.data.joint_pos.torch[:, m.axes], robot.data.joint_vel.torch[:, m.axes]
                values = (
                    obs["policy"],
                    obs["critic"],
                    reward,
                    d.torque,
                    d.current,
                    d.voltage,
                    w,
                    env.scene["imu"].data.lin_acc_b.torch,
                    forces,
                    q,
                    qd,
                    robot.data.root_pose_w.torch,
                )
                assert all(torch.isfinite(x).all() for x in values), "Non-finite sensor or simulator value"
                assert obs["policy"].shape == (n, ACTOR) and obs["critic"].shape == (n, CRITIC)
                assert reward.shape == (n,) and term.shape == timeout.shape == (n,)
                assert (d.motor_torque.abs() <= d.effort + 1.0e-5).all()
                assert (d.current.abs() <= d.peak + 1.0e-5).all()
                # Hip and knee must stay inside the motor speed. A wheel that lands under a swinging leg is spun up
                # to rolling speed by the ground, which no motor can prevent. That is counted and must stay rare.
                fast = qd.abs() > 1.01 * top
                assert not fast[:, HIP + KNEE].any(), ("joint speed", qd.abs().max(0).values)
                overspeed += int(fast[:, WHEEL].sum())
                angles = torch.stack((q[:, HIP], q[:, KNEE], q[:, HIP] + q[:, KNEE]))
                excess = torch.maximum(span[:, 0, None, None] - angles, angles - span[:, 1, None, None])
                over = torch.maximum(over, excess.amax((1, 2)))
                shin_over.append(excess[2].clamp_min(0.0).flatten())
                peaks = torch.maximum(peaks, forces.max(0).values)
                min_gap = min(min_gap, float(clearance(env).min()))
                falls += int(term.sum())
                timeouts += int((timeout & ~term).sum())
                rsum += float(reward.mean())
                gyro = max(gyro, float(w.abs().max()))
                rate = max(rate, float(qd.abs().max()))
            assert (peaks > 0.7).all() and gyro > 1.0e-5, (args.task, peaks, gyro)
            assert (over[:2] < 0.01).all(), ("hip or knee beyond its stop", over)
            # The shin stop is a spring in software. Hard crash landings push single samples further into it, so the
            # limit applies to the 99.9th percentile. The wide limit on the peak only catches a stop that fails.
            shin_p999 = float(torch.quantile(torch.cat(shin_over), 0.999))
            assert shin_p999 < 0.10 and over[2] < 0.20, ("shin beyond its stop", shin_p999, over)
            assert overspeed <= 0.001 * 2 * n * args.steps, ("wheel above motor speed too often", overspeed)
            out[regime] = dict(
                min_axle_minus_radius_m=min_gap,
                peak_contact_N=peaks.tolist(),
                gyro_peak_rad_s=gyro,
                joint_speed_peak_rad_s=rate,
                beyond_limit_rad=dict(zip(("hip", "knee", "shin"), over.tolist())),
                shin_beyond_limit_p999_rad=shin_p999,
                wheel_overspeed_samples=overspeed,
                wheel_samples=2 * n * args.steps,
                falls=falls,
                timeouts=timeouts,
                mean_reward_per_tick=rsum / args.steps,
            )
    if args.probe_onnx:
        wrapper, runner, _ = runner_for(env, args)
        out["untrained_onnx_max_error"] = export(runner, wrapper, temp)
    print("MT6_CHECK " + json.dumps(out, sort_keys=True))


def evaluate(env, wrapper, runner, args):
    import torch
    from .mdp import motor

    m = motor(env)
    policy = runner.get_inference_policy(device=env.device)
    obs = wrapper.get_observations()
    fields = ("last_score", "last_error", "last_height", "last_rotation", "last_impact")
    metrics = []
    with torch.inference_mode():
        for _ in range(args.steps):
            if not env.sim.is_running():
                break
            obs, reward, done, _ = wrapper.step(policy(obs))
            policy.reset(done)
            assert torch.isfinite(reward).all()
            if done.any():
                metrics.append(torch.stack([getattr(m, f)[done.bool()] for f in fields], dim=1))
    if not metrics:
        raise RuntimeError("No finished episodes. Increase --steps.")
    values = torch.cat(metrics)
    keys = ("success_rate", "forward_MAE_m_s", "peak_m", "rotation_rad", "landing_body_weights")
    print(json.dumps({"episodes": len(values), **dict(zip(keys, values.mean(0).tolist()))}, indent=2))


def preview(env, args):
    import torch
    from .mdp import hip_z

    with torch.inference_mode():
        env.reset()
        for i in range(args.steps):
            if not env.sim.is_running():
                break
            start = time.perf_counter()
            env.step(torch.zeros_like(env.action_manager.action))
            if i % 50 == 0:
                print(f"t={i * STEP:.2f} s, first hip z={float(hip_z(env)[0]):.4f} m")
            if args.visualizer:
                time.sleep(max(0.0, STEP - (time.perf_counter() - start)))


def run(mode):
    args = arguments(mode)
    if not USD.is_file():
        raise FileNotFoundError(USD)
    from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry
    from .environments import configure

    host_memory()
    if args.task in map(ident, RESEARCH):
        print(f"{args.task} is a simulation research task. The budget hardware is not expected to do it.")

    cfg = load_cfg_from_registry(args.task, "env_cfg_entry_point")
    with tempfile.TemporaryDirectory(prefix="mt6-") as folder:
        configure(cfg, args, folder)
        if getattr(args, "balance", None):
            cfg.episode_length_s = args.balance + 1.0  # no timeout during the test
        cfg.validate()
        with launch_simulation(cfg, args):
            env = instantiate(cfg)
            try:
                if mode == "preview":
                    return preview(env, args)
                if mode == "check" and args.probe:
                    from .probes import probe

                    return print("MT6_PROBE " + json.dumps(probe(env)))
                if mode == "check" and args.balance:
                    from .probes import balance

                    return print("MT6_BALANCE " + json.dumps(balance(env, args.balance)))
                if mode == "check":
                    return check(env, args, folder)
                log_dir = None
                if mode == "train":
                    path = Path("logs") / args.task / datetime.now().strftime("%Y%m%d-%H%M%S")
                    path.mkdir(parents=True)
                    log_dir = str(path.resolve())
                    (path / "run.json").write_text(json.dumps(vars(args), indent=2, default=str))
                    (path / "design.json").write_text(json.dumps(D, indent=2))
                wrapper, runner, ppo = runner_for(env, args, log_dir)
                if mode == "train" and args.start_training:
                    runner.learn(
                        num_learning_iterations=args.iterations or ppo.max_iterations,
                        init_at_random_ep_len=False,
                    )
                elif mode == "play":
                    evaluate(env, wrapper, runner, args)
                elif mode == "export":
                    iterations = iterations_of(args.checkpoint)
                    error = export(runner, wrapper, args.output, iterations)
                    kind = f"trained ({iterations} iterations)" if iterations else "UNTRAINED"
                    print(f"Exported {kind} network to {args.output}, max ONNX error {error:.2e}")
            finally:
                env.close()
