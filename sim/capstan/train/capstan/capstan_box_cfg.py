"""A fallback for the smoke test only: the capstan dog with Isaac Lab's stock DC-motor model on every joint.

It ignores that the knee motor turns hip + knee, so it is NOT the robot. It exists to tell apart, in one job, a
problem with the model or the task from a problem with the coupled actuator (capstan_actuator.py).
"""
from isaaclab.actuators import DCMotorCfg
from isaaclab.utils import configclass, replace

from .capstan_asset import CAPSTAN_CFG, MODEL, STALL_OVER_PEAK
from .capstan_env_cfg import CapstanFlatEnvCfg

_BOX = replace(CAPSTAN_CFG, actuators={
    k: DCMotorCfg(joint_names_expr=[f".*_{k}_joint"], actuator_effort_limit=MODEL["peak_Nm"][k], saturation_effort=STALL_OVER_PEAK * MODEL["peak_Nm"][k],
                  actuator_velocity_limit=MODEL["no_load_rad_s"][k], stiffness=MODEL["kp"], damping=MODEL["kd"], friction=0.0)
    for k in ("collar", "hip", "knee")})


@configclass
class CapstanBoxFlatEnvCfg(CapstanFlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = replace(_BOX, prim_path="{ENV_REGEX_NS}/Robot")
        self.sim.use_newton_actuators = True
