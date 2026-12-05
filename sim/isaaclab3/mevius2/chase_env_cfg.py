"""Velocity tasks for the robot we are building (CHASE): phase 1 on flat ground, phase 2 on flat and rough ground.

They reuse the MEVIUS2 task configs (same bodies, sensors, terrain and reward set) and change what the build
changes: the robot model and its actuators (chase_asset.py), and

  phase 1   eight moving joints. The four hip-abduction ("collar") joints are locked, so the policy has 8 actions
            and observes 8 joint positions and 8 joint velocities: 36 observations in the order
            base linear velocity 3, base angular velocity 3, projected gravity 3, command 3, joint positions 8,
            joint velocities 8, previous actions 8. Joint order: BL hip, BL knee, BR hip, BR knee, FL hip,
            FL knee, FR hip, FR knee (the articulation's alphabetical order without the collar joints).
            No sideways command: a robot without abduction cannot sidestep.
  phase 2   twelve joints, as the MEVIUS2 tasks, plus a penalty on holding the collar joints away from neutral.
            The 19 Nov rough-terrain policies stood with three collar joints about 16 degrees off neutral because
            nothing in the reward discouraged it; this term is the fix. Its weight is a first value: check the
            held collar angles of the trained policy with sim/mujoco/play_chase.py and adjust.
"""
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass, replace
from isaaclab_tasks.core.velocity import mdp

from .chase_asset import CHASE_P1_CFG, CHASE_P1_REVA_CFG, CHASE_P2_CFG, CHASE_P2_REVA_CFG, COLLAR_JOINTS, MOVING_JOINTS_P1
from .flat_env_cfg import Mevius2FlatEnvCfg
from .rough_env_cfg import Mevius2Rewards, Mevius2RoughEnvCfg

COLLAR_DEVIATION_WEIGHT = -0.2


@configclass
class ChaseRewards(Mevius2Rewards):
    # sum over the four collar joints of |angle - neutral|, rad. Zero weight unless a task turns it on.
    collar_deviation_l1 = RewTerm(func=mdp.joint_deviation_l1, weight=0.0,
                                  params={"asset_cfg": SceneEntityCfg("robot", joint_names=COLLAR_JOINTS)})


def _play(cfg, num_envs=16):
    cfg.play_mode()
    cfg.scene.num_envs = num_envs
    cfg.scene.env_spacing = 2.5
    cfg.observations.policy.enable_corruption = False
    cfg.events.base_external_force_torque = None
    cfg.events.push_robot = None


# ------------------------------------------------------------------ phase 1: eight joints, flat ground
@configclass
class ChaseP1FlatEnvCfg(Mevius2FlatEnvCfg):
    rewards: ChaseRewards = ChaseRewards()

    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = replace(CHASE_P1_CFG, prim_path="{ENV_REGEX_NS}/Robot")
        # the locked joints sit on their stops, which costs a few more constraint rows
        self.sim.physics.newton_mjwarp.solver_cfg.njmax = 200
        # the policy drives and reads only the eight moving joints
        self.actions.joint_pos.joint_names = MOVING_JOINTS_P1
        self.observations.policy.joint_pos.params = {"asset_cfg": SceneEntityCfg("robot", joint_names=MOVING_JOINTS_P1)}
        self.observations.policy.joint_vel.params = {"asset_cfg": SceneEntityCfg("robot", joint_names=MOVING_JOINTS_P1)}
        # indoor speeds, no sidestep; turning comes from stride length left against right
        self.commands.base_velocity.ranges.lin_vel_x = (-0.3, 0.8)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (-0.8, 0.8)
        # stand still on a zero command in one episode in ten: the robot waits and docks a lot
        self.commands.base_velocity.rel_standing_envs = 0.1


@configclass
class ChaseP1FlatEnvCfg_PLAY(ChaseP1FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _play(self)
        self.commands.base_velocity.ranges.lin_vel_x = (0.5, 0.5)
        self.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)
        self.commands.base_velocity.ranges.heading = (0.0, 0.0)


# ------------------------------------------------------------------ phase 2: twelve joints
@configclass
class ChaseP2FlatEnvCfg(Mevius2FlatEnvCfg):
    rewards: ChaseRewards = ChaseRewards()

    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = replace(CHASE_P2_CFG, prim_path="{ENV_REGEX_NS}/Robot")
        self.rewards.collar_deviation_l1.weight = COLLAR_DEVIATION_WEIGHT
        self.commands.base_velocity.ranges.lin_vel_x = (-0.5, 1.0)
        self.commands.base_velocity.ranges.lin_vel_y = (-0.4, 0.4)
        self.commands.base_velocity.ranges.ang_vel_z = (-1.0, 1.0)
        self.commands.base_velocity.rel_standing_envs = 0.1


@configclass
class ChaseP2FlatEnvCfg_PLAY(ChaseP2FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _play(self)
        self.commands.base_velocity.ranges.lin_vel_x = (0.6, 0.6)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)
        self.commands.base_velocity.ranges.heading = (0.0, 0.0)


@configclass
class ChaseP2RoughEnvCfg(Mevius2RoughEnvCfg):
    rewards: ChaseRewards = ChaseRewards()

    def __post_init__(self):
        super().__post_init__()
        self.scene.robot = replace(CHASE_P2_CFG, prim_path="{ENV_REGEX_NS}/Robot")
        self.rewards.collar_deviation_l1.weight = COLLAR_DEVIATION_WEIGHT
        self.commands.base_velocity.ranges.lin_vel_x = (-0.5, 1.0)
        self.commands.base_velocity.ranges.lin_vel_y = (-0.4, 0.4)
        self.commands.base_velocity.ranges.ang_vel_z = (-1.0, 1.0)


@configclass
class ChaseP2RoughEnvCfg_PLAY(ChaseP2RoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        _play(self, num_envs=32)
        if self.scene.terrain.terrain_generator is not None:
            self.scene.terrain.terrain_generator.num_rows = 5
            self.scene.terrain.terrain_generator.num_cols = 5
            self.scene.terrain.terrain_generator.curriculum = False


# ------------------------------------------------------------------ revision A of the actuator: the same tasks on the heavier models
def _reva(parent, robot):
    @configclass
    class Cfg(parent):
        def __post_init__(self):
            super().__post_init__()
            self.scene.robot = replace(robot, prim_path="{ENV_REGEX_NS}/Robot")
    return Cfg


ChaseP1RevAFlatEnvCfg = _reva(ChaseP1FlatEnvCfg, CHASE_P1_REVA_CFG)
ChaseP1RevAFlatEnvCfg_PLAY = _reva(ChaseP1FlatEnvCfg_PLAY, CHASE_P1_REVA_CFG)
ChaseP2RevAFlatEnvCfg = _reva(ChaseP2FlatEnvCfg, CHASE_P2_REVA_CFG)
ChaseP2RevAFlatEnvCfg_PLAY = _reva(ChaseP2FlatEnvCfg_PLAY, CHASE_P2_REVA_CFG)
ChaseP2RevARoughEnvCfg = _reva(ChaseP2RoughEnvCfg, CHASE_P2_REVA_CFG)
ChaseP2RevARoughEnvCfg_PLAY = _reva(ChaseP2RoughEnvCfg_PLAY, CHASE_P2_REVA_CFG)
