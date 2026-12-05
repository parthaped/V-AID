"""V-AID (MEVIUS2-based) locomotion tasks for Isaac Lab 3 on the Newton (MJWarp) backend.

Installed into Isaac Lab as isaaclab_tasks/contrib/mevius2 by amarel/setup.sbatch, so the stock
CLI finds them:   uv run isaaclab list_envs --keyword Mevius2
                                  uv run isaaclab list_envs --keyword Chase
"""
import gymnasium as gym

for _id, _mod, _cfg, _runner in (
    ("Mevius2-Velocity-Flat-v0", "flat_env_cfg", "Mevius2FlatEnvCfg", "Mevius2FlatPPORunnerCfg"),
    ("Mevius2-Velocity-Flat-Play-v0", "flat_env_cfg", "Mevius2FlatEnvCfg_PLAY", "Mevius2FlatPPORunnerCfg"),
    ("Mevius2-Velocity-Rough-v0", "rough_env_cfg", "Mevius2RoughEnvCfg", "Mevius2RoughPPORunnerCfg"),
    ("Mevius2-Velocity-Rough-Play-v0", "rough_env_cfg", "Mevius2RoughEnvCfg_PLAY", "Mevius2RoughPPORunnerCfg"),
    ("Mevius2-Imitate-v0", "imitate_env_cfg", "Mevius2ImitateEnvCfg", "Mevius2FlatPPORunnerCfg"),
    ("Mevius2-Imitate-Play-v0", "imitate_env_cfg", "Mevius2ImitateEnvCfg_PLAY", "Mevius2FlatPPORunnerCfg"),
    # the robot we are building (chase_env_cfg.py): phase 1 = eight joints with abduction locked, phase 2 = twelve
    ("Chase-P1-Flat-v0", "chase_env_cfg", "ChaseP1FlatEnvCfg", "ChaseFlatPPORunnerCfg"),
    ("Chase-P1-Flat-Play-v0", "chase_env_cfg", "ChaseP1FlatEnvCfg_PLAY", "ChaseFlatPPORunnerCfg"),
    ("Chase-P2-Flat-v0", "chase_env_cfg", "ChaseP2FlatEnvCfg", "ChaseFlatPPORunnerCfg"),
    ("Chase-P2-Flat-Play-v0", "chase_env_cfg", "ChaseP2FlatEnvCfg_PLAY", "ChaseFlatPPORunnerCfg"),
    ("Chase-P2-Rough-v0", "chase_env_cfg", "ChaseP2RoughEnvCfg", "ChaseRoughPPORunnerCfg"),
    ("Chase-P2-Rough-Play-v0", "chase_env_cfg", "ChaseP2RoughEnvCfg_PLAY", "ChaseRoughPPORunnerCfg"),
    # the same tasks with the masses and speed limits of the actuator as drawn (revision A)
    ("Chase-P1-RevA-Flat-v0", "chase_env_cfg", "ChaseP1RevAFlatEnvCfg", "ChaseFlatPPORunnerCfg"),
    ("Chase-P1-RevA-Flat-Play-v0", "chase_env_cfg", "ChaseP1RevAFlatEnvCfg_PLAY", "ChaseFlatPPORunnerCfg"),
    ("Chase-P2-RevA-Flat-v0", "chase_env_cfg", "ChaseP2RevAFlatEnvCfg", "ChaseFlatPPORunnerCfg"),
    ("Chase-P2-RevA-Flat-Play-v0", "chase_env_cfg", "ChaseP2RevAFlatEnvCfg_PLAY", "ChaseFlatPPORunnerCfg"),
    ("Chase-P2-RevA-Rough-v0", "chase_env_cfg", "ChaseP2RevARoughEnvCfg", "ChaseRoughPPORunnerCfg"),
    ("Chase-P2-RevA-Rough-Play-v0", "chase_env_cfg", "ChaseP2RevARoughEnvCfg_PLAY", "ChaseRoughPPORunnerCfg"),
):
    gym.register(
        id=_id,
        entry_point="isaaclab.envs:ManagerBasedRLEnv",
        disable_env_checker=True,
        kwargs={
            "env_cfg_entry_point": f"{__name__}.{_mod}:{_cfg}",
            "rsl_rl_cfg_entry_point": f"{__name__}.agents.rsl_rl_ppo_cfg:{_runner}",
        },
    )
