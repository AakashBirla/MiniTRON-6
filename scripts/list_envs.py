"""List Gymnasium registrations and the curriculum. --validate also resolves environment and PPO configs."""

import argparse
import gymnasium as gym
from mt6lab import TASKS, ident
from mt6lab.spec import OPTIONAL, RESEARCH, STAGES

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
        assert env.research == (task in RESEARCH)
    note = "  [simulation research, not expected on the budget hardware]" if task in RESEARCH else ""
    print(f"{spec.id:<31} {t.seconds:4.1f} s  {t.horizon} steps per rollout{note}")
print("\nCurriculum")
for number, s in STAGES.items():
    extra = f", pushes x{s.push:g}" if s.push != 1 else ""
    start = f", start from stage {s.warm}" if s.warm else ""
    print(f"{number:>2} {s.name:<27} {' or '.join(map(ident, s.tasks))}, level {s.level:g} to {s.cap:g}{extra}{start}")
for task, stage in OPTIONAL.items():
    print(f" + optional after stage {stage:<5} {ident(task)}")
print(f"\n{len(TASKS)} registered tasks")
