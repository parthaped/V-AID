"""PPO (rsl_rl) settings for the MEVIUS2 tasks, after Isaac Lab 3's Go2 config, with MEVIUS2's network
sizes (256-128-64 ELU) and entropy 0.003."""
from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg


@configclass
class Mevius2RoughPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 3000
    save_interval = 100
    experiment_name = "mevius2_rough"
    obs_groups = {"actor": ["policy"], "critic": ["policy"]}
    clip_actions = 10.0  # raw policy outputs (x0.2 rad); legged_gym clipped at 100, which let the 16 Nov imitation run diverge
    actor = RslRlMLPModelCfg(
        hidden_dims=[256, 128, 64],
        activation="elu",
        obs_normalization=False,
        distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0),
    )
    critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation="elu", obs_normalization=False)
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.003,
        num_learning_epochs=5,
        num_mini_batches=4,
        learning_rate=1.0e-3,
        schedule="adaptive",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.01,
        max_grad_norm=1.0,
    )


@configclass
class Mevius2FlatPPORunnerCfg(Mevius2RoughPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()
        self.max_iterations = 1500
        self.experiment_name = "mevius2_flat"


@configclass
class ChaseFlatPPORunnerCfg(Mevius2FlatPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()
        self.experiment_name = "chase_flat"


@configclass
class ChaseRoughPPORunnerCfg(Mevius2RoughPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()
        self.experiment_name = "chase_rough"
