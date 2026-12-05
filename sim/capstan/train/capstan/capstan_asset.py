"""Isaac Lab 3 articulation config for the capstan dog (fifth draft) on the Newton backend.

The tree is capstan/mjcf/capstan_dog.xml, written from the MuJoCo twin by sim/capstan/train/make_capstan_mjcf.py and
converted to USD by amarel/setup.sbatch. The numbers a plain tree cannot hold are in capstan/model.json and are used
by the actuator model (capstan_actuator.py). Everything here is an estimate: nothing has been built or measured.
"""
import json
import os
from pathlib import Path

import isaaclab.sim as sim_utils
from isaaclab.assets import ArticulationCfg
from isaaclab_newton.sim.schemas import NewtonArticulationCfg

from .capstan_actuator import CapstanLegsCfg

HERE = Path(__file__).resolve().parent
MODEL = json.loads((HERE / "model.json").read_text(encoding="utf-8"))
USD_DIR = Path(os.environ.get("MEVIUS2_USD_DIR", str(HERE / "usd")))
COLLAR, HIP, KNEE = MODEL["walk_pose_rad"]
# The speed at which a motor still gives its whole peak torque is not known for the hand-rewound motor (its winding
# resistance is not measured). Assumed: the whole peak up to half the no-load speed, then a straight line to nothing
# at the no-load speed, which is the DC-motor line with a stall torque of twice the peak.
STALL_OVER_PEAK = 2.0

CAPSTAN_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=str(USD_DIR / MODEL.get("asset", "capstan_dog") / (MODEL.get("asset", "capstan_dog") + ".usda")),   # the draft, or a trial's own tree
        activate_contact_sensors=True,
        articulation_props=NewtonArticulationCfg(self_collision_enabled=False),
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        pos=(0.0, 0.0, MODEL["walk_height_m"] + 0.03),
        joint_pos={".*_collar_joint": COLLAR, ".*_hip_joint": HIP, ".*_knee_joint": KNEE},
        joint_vel={".*": 0.0},
    ),
    soft_joint_pos_limit_factor=0.95,
    actuators={
        "legs": CapstanLegsCfg(
            joint_names_expr=[".*_collar_joint", ".*_hip_joint", ".*_knee_joint"],
            stiffness=MODEL["kp"],
            damping=MODEL["kd"],
            peak=MODEL["peak_Nm"],
            stall={k: STALL_OVER_PEAK * v for k, v in MODEL["peak_Nm"].items()},
            no_load=MODEL["no_load_rad_s"],
            continuous={k: 0.45 * 0.95 * v for k, v in MODEL["ratio"].items()},   # 0.45 N.m at the motor is a guess
            knee_spring_stiffness=MODEL["knee_spring"]["stiffness_Nm_per_rad"],
            knee_spring_ref=MODEL["knee_spring"]["springref_rad"],
            shank_range=tuple(MODEL["shank_range_rad"]),
        ),
    },
)
"""Twelve rope-drive joints, arm stowed on the deck: 17.1 kg."""
