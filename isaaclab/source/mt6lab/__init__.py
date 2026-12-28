"""Register lazily so the list script does not initialize a GPU or simulator."""

import gymnasium as gym
from .spec import TASKS, ident

for name in TASKS:
    gym.register(
        id=ident(name),
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"mt6lab.environments:{name}Cfg",
            "rsl_rl_cfg_entry_point": f"mt6lab.agents:{name}PPO",
            "default_agent": "rsl_rl",
        },
    )
