"""List Gymnasium registrations. --validate also resolves Isaac Lab environment and PPO configs."""

import argparse
import gymnasium as gym
from mt6lab import TASKS, ident

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--validate", action="store_true")
args = parser.parse_args()
if args.validate:
    from isaaclab_tasks.utils.parse_cfg import load_cfg_from_registry
    from isaaclab_rl.rsl_rl.utils import check_rsl_rl_version, handle_deprecated_rsl_rl_cfg
for task, t in TASKS.items():
    spec = gym.spec(ident(task))
    assert spec.entry_point == "isaaclab.envs:ManagerBasedRLEnv"
    if args.validate:
        env = load_cfg_from_registry(spec.id, "env_cfg_entry_point")
        agent = load_cfg_from_registry(spec.id, "rsl_rl_cfg_entry_point")
        env.validate()
        agent = handle_deprecated_rsl_rl_cfg(agent, check_rsl_rl_version())
        # Legacy runner fields are intentionally unset by the 5.x adapter.
        agent.actor.validate()
        agent.critic.validate()
        agent.algorithm.validate()
        assert env.task == task and agent.max_iterations == t.iterations
        assert env.rewards.objective.weight == t.special
    print(f"{spec.id:<31} {t.seconds:4.1f} s  {t.horizon} steps per rollout")
print(f"{len(TASKS)} registered tasks")
