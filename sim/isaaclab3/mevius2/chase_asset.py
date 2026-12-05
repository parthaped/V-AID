"""Isaac Lab 3 articulation configs for the robot we are building (CHASE), phase 1 and phase 2.

Geometry, body names and joint names are MEVIUS2's, so everything in rough_env_cfg.py that addresses bodies
still applies. Masses, rotor inertia and joint ranges come from mjcf/chase_p1.xml and chase_p2.xml, which
sim/isaaclab3/make_chase_mjcf.py writes from the mass estimate in docs/requirements.md; amarel/setup.sbatch
converts them to usd/chase_p1 and usd/chase_p2.

Actuators are the built joint as estimated before the December bench test: an 8308-class 90 KV outrunner at
24 V through a printed planetary, 8:1 at the hips and 12:1 at the knee.
    peak torque (PR-3)        hip abduction 15, hip pitch 15, knee 25 N.m
    stall torque              about 2.7 N.m at the motor (25 A) x ratio: 22 and 33 N.m
    no-load speed             90 KV x 24 V = 226 rad/s at the motor: 28 and 19 rad/s at the output
The DC-motor model lowers the available torque linearly from the stall torque to zero at the no-load speed and
clips it at the peak. Replace these three rows with measured values when the first joint has been tested.

Phase 1: the hip-abduction ("collar") joints are locked by printed brackets. The model keeps the joints so the
articulation is unchanged, limits them to +-0.02 rad and holds them at zero with a stiff spring; the policy
neither sees nor commands them (chase_env_cfg.py).
"""
import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab_newton.sim.schemas import NewtonArticulationCfg

from .mevius2_asset import STAND_HEIGHT, usd_path

KP, KD = 50.0, 2.0
PEAK = {"collar": 15.0, "hip": 15.0, "knee": 25.0}
STALL = {"collar": 22.0, "hip": 22.0, "knee": 33.0}
NO_LOAD = {"collar": 28.0, "hip": 28.0, "knee": 19.0}
MOVING_JOINTS_P1 = [".*_hip_joint", ".*_knee_joint"]
COLLAR_JOINTS = [".*_collar_joint"]


# Revision A of the actuator as drawn (cad/chase_actuator.py). The motor model in sim/actuator/motor_check.py, with
# 90 percent of the bus voltage usable and an assumed inductance, runs out of voltage at about 24.6 rad/s (hip) and
# 16.3 rad/s (knee), so these replace 28 and 19 until test T3 of the build guide gives measured no-load speeds.
NO_LOAD_REVA = {"collar": 24.0, "hip": 24.0, "knee": 16.0}


def _motor(kind: str, stiffness: float = KP, damping: float = KD, no_load: dict | None = None) -> DCMotorCfg:
    return DCMotorCfg(
        joint_names_expr=[f".*_{kind}_joint"],
        actuator_effort_limit=PEAK[kind],
        saturation_effort=STALL[kind],
        actuator_velocity_limit=(no_load or NO_LOAD)[kind],
        stiffness=stiffness,
        damping=damping,
        friction=0.0,
    )


def _robot(name: str, actuators: dict) -> ArticulationCfg:
    return ArticulationCfg(
        spawn=sim_utils.UsdFileCfg(
            usd_path=usd_path(name),
            activate_contact_sensors=True,
            articulation_props=NewtonArticulationCfg(self_collision_enabled=False),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, STAND_HEIGHT + 0.03),
            joint_pos={".*_collar_joint": 0.0, ".*_hip_joint": 0.7, ".*_knee_joint": -1.2},
            joint_vel={".*": 0.0},
        ),
        soft_joint_pos_limit_factor=0.95,
        actuators=actuators,
    )


CHASE_P2_CFG = _robot("chase_p2", {"collar": _motor("collar"), "hip": _motor("hip"), "knee": _motor("knee")})
"""Twelve built joints, battery on board, arm stowed on the cover boss: 17.9 kg."""

CHASE_P1_CFG = _robot(
    "chase_p1",
    {
        # a bracket, not a motor: stiff, well damped, and strong enough that only the +-0.02 rad stop limits it
        "collar": DCMotorCfg(
            joint_names_expr=COLLAR_JOINTS,
            actuator_effort_limit=60.0,
            saturation_effort=60.0,
            actuator_velocity_limit=100.0,
            stiffness=400.0,
            damping=10.0,
            friction=0.0,
        ),
        "hip": _motor("hip"),
        "knee": _motor("knee"),
    },
)
"""Eight built joints, abduction locked, no battery (tether), arm stowed on the cover boss: 14.6 kg."""

_LOCK = DCMotorCfg(joint_names_expr=COLLAR_JOINTS, actuator_effort_limit=60.0, saturation_effort=60.0, actuator_velocity_limit=100.0,
                   stiffness=400.0, damping=10.0, friction=0.0)

CHASE_P2_REVA_CFG = _robot("chase_p2_reva", {k: _motor(k, no_load=NO_LOAD_REVA) for k in ("collar", "hip", "knee")})
"""Twelve joints with the masses of the actuator as drawn (0.87 kg hip unit, 1.08 kg knee unit): 21.7 kg."""

CHASE_P1_REVA_CFG = _robot("chase_p1_reva", {"collar": _LOCK, "hip": _motor("hip", no_load=NO_LOAD_REVA), "knee": _motor("knee", no_load=NO_LOAD_REVA)})
"""Eight joints with the masses of the actuator as drawn, abduction locked, on a tether: 17.5 kg."""
