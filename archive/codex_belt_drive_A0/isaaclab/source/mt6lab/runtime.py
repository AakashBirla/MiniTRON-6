"""Simulation, validation, checkpoint evaluation and opt-in training entry points."""

import argparse
import json
import tempfile
import time
from datetime import datetime
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.utils import instantiate

from .spec import ACTOR, CRITIC, D, EFFORT, JOINTS, M, NEUTRAL, SPEED, STEP, TASKS, USD, ident


def arguments(mode):
    p = argparse.ArgumentParser(description=f"MiniTRON-6 / {mode}")
    p.add_argument("--task", choices=[ident(t) for t in TASKS], default=ident("Balance"))
    p.add_argument("--num_envs", type=int, default={"preview": 1, "train": 256}.get(mode, 4))
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--level", type=float, default=1.0 if mode == "play" else 0.0)
    p.add_argument("--lock_level", action="store_true", default=mode == "play")
    p.add_argument("--backend", choices=["ovphysx", "isaacsim"], default="ovphysx")
    if mode in ("play", "export", "train"):
        p.add_argument("--checkpoint", type=Path, required=mode != "train")
    if mode == "train":
        p.add_argument("--iterations", type=int)
        p.add_argument("--resume", action="store_true", help="Also reload optimizer and iteration count")
        p.add_argument("--start_training", action="store_true", required=True)
    if mode == "check":
        p.add_argument("--probe_axes", action="store_true", help="Apply signed pulse pairs in free fall")
        p.add_argument(
            "--probe_onnx", action="store_true", help="Check an untrained network in temporary storage"
        )
    if mode in ("preview", "play", "check"):
        p.add_argument("--steps", type=int, default={"preview": 1000, "check": 96, "play": 3000}[mode])
    if mode == "export":
        p.add_argument("--output", type=Path, default=Path("exported"))
    add_launcher_args(p)
    args = p.parse_args()
    if not 0 <= args.level <= 1 or args.num_envs <= 0:
        p.error("Level must be in [0,1] and num_envs positive")
    if getattr(args, "resume", False) and not args.checkpoint:
        p.error("--resume requires --checkpoint")
    if getattr(args, "checkpoint", None) and not args.checkpoint.is_file():
        p.error("Checkpoint does not exist")
    if args.device is None:
        args.device = "cuda:0"
    return args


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


def export(runner, wrapper, directory):
    import numpy as np
    import onnx
    from onnx.reference import ReferenceEvaluator
    import torch

    dest = Path(directory)
    dest.mkdir(exist_ok=True, parents=True)
    policy = runner.get_inference_policy(device=wrapper.unwrapped.device)
    obs = wrapper.get_observations()[:1]
    with torch.no_grad():
        expected = policy(obs).detach().cpu().numpy()
    runner.export_policy_to_onnx(path=str(dest), filename="policy.onnx")
    graph = onnx.load(dest / "policy.onnx")
    onnx.checker.check_model(graph)
    inputs = {graph.graph.input[0].name: obs["policy"].cpu().numpy()}
    prediction = ReferenceEvaluator(graph).run(None, inputs)[0]
    np.testing.assert_allclose(prediction, expected, atol=2e-5, rtol=2e-4)
    metadata = dict(
        task=wrapper.unwrapped.cfg.task,
        design=D["revision"],
        joint_order=JOINTS,
        input_shape=[1, ACTOR],
        output_shape=[1, 6],
        rate_hz=1.0 / STEP,
        speed_scaling=SPEED,
        neutral_pose=NEUTRAL,
        output_peak_A=M["peak_A"],
        effort_ceiling_Nm=EFFORT,
        clip=[-1.0, 1.0],
        learned_normalization=False,
    )
    (dest / "mapping.json").write_text(json.dumps(metadata, indent=2) + "\n")
    return float(np.max(np.abs(prediction - expected)))


def pulse_axes(env):
    """Pulse one axis at a time, lifted clear of the ground. Test direction against the named joint."""
    import torch
    from .mdp import motor

    robot, m = env.scene["robot"], motor(env)
    out = {}
    ids = torch.arange(env.num_envs, dtype=torch.int32, device=env.device)
    for axis, name in enumerate(JOINTS):
        signs = []
        for sign in (-1.0, 1.0):
            env.reset()
            pose = robot.data.default_root_pose.torch.clone()
            pose[:, :3] += env.scene.env_origins
            pose[:, 2] += 0.18
            robot.write_root_pose_to_sim_index(root_pose=pose, env_ids=ids)
            robot.write_root_velocity_to_sim_index(
                root_velocity=robot.data.default_root_vel.torch.clone(), env_ids=ids
            )
            robot.write_joint_position_to_sim_index(
                position=robot.data.default_joint_pos.torch.clone(), env_ids=ids
            )
            robot.write_joint_velocity_to_sim_index(
                velocity=robot.data.default_joint_vel.torch.clone(), env_ids=ids
            )
            m.drive.action_delay.zero_()
            cmd = torch.zeros_like(m.raw_actions)
            cmd[:, axis] = sign * 0.35
            for _ in range(2):
                _, _, terminated, _, _ = env.step(cmd)
                assert not terminated.any(), (name, "unexpected reset")
            qd = robot.data.joint_vel.torch[:, m.axes[axis]]
            assert (sign * qd > 0.001).all(), (name, sign, qd)
            signs.append(float(qd.mean()))
        out[name] = signs
    return out


def check(env, args, temp):
    import torch
    from .mdp import clearance, contact, motor

    robot, m = env.scene["robot"], motor(env)
    n = env.num_envs
    assert not robot.is_fixed_base and robot.num_joints == 6
    assert robot.num_bodies == 7 and robot.find_joints(JOINTS, preserve_order=True)[1] == JOINTS
    assert env.action_space.shape == (n, 6)
    assert args.steps >= 20, "At least 20 steps per action regime"
    out = dict(
        task=args.task,
        envs=n,
        backend=args.backend,
        device=env.device,
        seed=args.seed,
        policy=ACTOR,
        critic=CRITIC,
        actions=6,
        steps_per_regime=args.steps,
        radius=env.cfg.radius,
    )
    with torch.no_grad():
        for regime in ("zero", "random"):
            obs, _ = env.reset()
            assert obs["policy"].shape == (n, ACTOR) and obs["critic"].shape == (n, CRITIC)
            peaks = torch.zeros(2, device=env.device)
            resets, rsum, gyro, min_gap = 0, 0.0, 0.0, 1.0
            for _ in range(args.steps):
                a = torch.zeros_like(m.raw_actions)
                if regime == "random":
                    a.uniform_(-1.0, 1.0)
                obs, reward, term, timeout, _ = env.step(a)
                w = env.scene["imu"].data.ang_vel_b.torch
                forces = contact(env)
                values = (
                    obs["policy"],
                    obs["critic"],
                    reward,
                    m.drive.torque,
                    m.drive.current,
                    w,
                    env.scene["imu"].data.lin_acc_b.torch,
                    forces,
                    robot.data.joint_pos.torch,
                    robot.data.joint_vel.torch,
                    robot.data.root_pose_w.torch,
                )
                assert all(torch.isfinite(x).all() for x in values), "Non-finite sensor or simulator value"
                assert reward.shape == (n,) and term.shape == timeout.shape == (n,)
                assert (m.drive.torque.abs() <= m.drive.effort + 1.0e-5).all()
                assert m.drive.current.abs().max() <= M["peak_A"] + 1.0e-5
                peaks = torch.maximum(peaks, forces.max(0).values)
                min_gap = min(min_gap, float(clearance(env).min()))
                resets += int((term | timeout).sum())
                rsum += float(reward.mean())
                gyro = max(gyro, float(w.abs().max()))
            assert (peaks > 0.7).all() and gyro > 1.0e-5, (args.task, peaks, gyro)
            if env.cfg.task not in ("RoughTerrain", "Landing", "Recovery"):
                # Approximate center height minus radius. Includes camber effects during falls.
                assert min_gap > -0.009, ("excessive wheel sink", min_gap)
            out[regime] = dict(
                min_axle_minus_radius_m=min_gap,
                peak_contact_N=peaks.tolist(),
                gyro_peak_rad_s=gyro,
                resets=resets,
                mean_reward_per_tick=rsum / args.steps,
            )
        if args.probe_axes:
            out["signed_pulses_rad_s"] = pulse_axes(env)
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
    keys = ("success_rate", "forward_MAE_m_s", "peak_m", "rotation_rad", "landing_N")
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

    cfg = load_cfg_from_registry(args.task, "env_cfg_entry_point")
    with tempfile.TemporaryDirectory(prefix="mt6-") as folder:
        configure(cfg, args, folder)
        cfg.validate()
        with launch_simulation(cfg, args):
            env = instantiate(cfg)
            try:
                if mode == "preview":
                    return preview(env, args)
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
                    print("Max ONNX error", export(runner, wrapper, args.output))
            finally:
                env.close()
