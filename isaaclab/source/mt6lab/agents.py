"""RSL-RL 5.5.1 configuration. Both critics and policies use fixed physical scaling."""

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg

from .spec import TASKS


def runner(task):
    t = TASKS[task]

    @configclass
    class PPO(RslRlOnPolicyRunnerCfg):
        num_steps_per_env = t.horizon
        max_iterations = t.iterations
        save_interval = 100
        init_at_random_ep_len = False
        experiment_name = f"mt6_{task.lower()}"
        obs_groups = {"actor": ["policy"], "critic": ["critic"]}
        clip_actions = 1.0
        actor = RslRlMLPModelCfg(
            hidden_dims=[128, 96, 64],
            activation="elu",
            obs_normalization=False,
            distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=0.32),
        )
        critic = RslRlMLPModelCfg(hidden_dims=[192, 128, 64], activation="elu", obs_normalization=False)
        algorithm = RslRlPpoAlgorithmCfg(
            value_loss_coef=1.0,
            use_clipped_value_loss=True,
            clip_param=0.2,
            entropy_coef=t.entropy,
            num_learning_epochs=4,
            num_mini_batches=4,
            learning_rate=3.0e-4,
            schedule="adaptive",
            gamma=0.995,
            lam=0.95,
            desired_kl=0.01,
            max_grad_norm=1.0,
        )

    PPO.__name__ = PPO.__qualname__ = f"{task}PPO"
    return PPO


for task in TASKS:
    globals()[f"{task}PPO"] = runner(task)
