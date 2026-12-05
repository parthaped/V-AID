"""PPO settings for the capstan dog: the MEVIUS2 flat-ground settings under another experiment name."""
from isaaclab.utils import configclass
from isaaclab_tasks.contrib.mevius2.agents.rsl_rl_ppo_cfg import Mevius2FlatPPORunnerCfg


@configclass
class CapstanFlatPPORunnerCfg(Mevius2FlatPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()
        self.experiment_name = "capstan_flat"


@configclass
class CapstanRealPPORunnerCfg(CapstanFlatPPORunnerCfg):
    """The real-world tasks: the actor sees what the robot's sensors give, the critic also the true velocity and drive."""
    def __post_init__(self):
        super().__post_init__()
        self.obs_groups = {"actor": ["policy"], "critic": ["policy", "privileged"]}
        self.max_iterations = 2000
