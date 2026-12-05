"""Isaac Lab 3 articulation config for the MEVIUS2-based V-AID quadruped on the Newton backend.

The robot comes from MEVIUS2's MuJoCo model (mjcf/mevius2.xml, JSK, MIT), converted to USD by Isaac
Lab's kit-less converter in amarel/setup.sbatch (usd/mevius2/mevius2.usda). Gains and default pose
follow MEVIUS2's own controller (kp 50, kd 2, collar 0 / hip 0.7 / knee -1.2); the torque limit is
MEVIUS2's RobStride03 (60 N·m) unless VAID_TORQUE_LIMIT says otherwise (25 for the V-AID joints).
"""
import os
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab_newton.sim.schemas import NewtonArticulationCfg

USD_DIR = Path(os.environ.get("MEVIUS2_USD_DIR", str(Path(__file__).resolve().parent / "usd")))
TORQUE_LIMIT = float(os.environ.get("VAID_TORQUE_LIMIT", "60.0"))
VELOCITY_LIMIT = float(os.environ.get("VAID_VELOCITY_LIMIT", "18.85"))
STAND_HEIGHT = 0.41


def usd_path(name: str = "mevius2") -> str:
    """The kit-less MJCF converter writes usd/<name>/<name>.usda."""
    return str(USD_DIR / name / f"{name}.usda")


MEVIUS2_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=usd_path(),
        activate_contact_sensors=True,
        articulation_props=NewtonArticulationCfg(self_collision_enabled=False),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, STAND_HEIGHT + 0.03),
        joint_pos={".*_collar_joint": 0.0, ".*_hip_joint": 0.7, ".*_knee_joint": -1.2},
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.95,
    actuators={
        "legs": DCMotorCfg(
            joint_names_expr=[".*_collar_joint", ".*_hip_joint", ".*_knee_joint"],
            actuator_effort_limit=TORQUE_LIMIT,
            saturation_effort=TORQUE_LIMIT,
            actuator_velocity_limit=VELOCITY_LIMIT,
            stiffness=50.0,
            damping=2.0,
            friction=0.0,
        ),
    },
)
"""MEVIUS2 with MEVIUS2's controller gains, DC-motor model (torque saturates with speed)."""
