"""MEVIUS2 velocity tracking on rough terrain, Isaac Lab 3 + Newton (after the stock Go2 config).

Body names come from the MEVIUS2 MJCF: base_link, *_scapula_link, *_thigh_link, *_calf_link; the
feet are spheres on the calf bodies, so foot contact is read on the calves.
"""
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass, replace
from isaaclab_tasks.core.velocity import mdp
from isaaclab_tasks.core.velocity.velocity_env_cfg import LocomotionVelocityRoughEnvCfg, RewardsCfg

from .mevius2_asset import MEVIUS2_CFG, STAND_HEIGHT


@configclass
class Mevius2Rewards(RewardsCfg):
    base_height_l2 = RewTerm(func=mdp.base_height_l2, weight=0.0, params={"target_height": STAND_HEIGHT})


@configclass
class Mevius2RoughEnvCfg(LocomotionVelocityRoughEnvCfg):
    rewards: Mevius2Rewards = Mevius2Rewards()

    def __post_init__(self):
        super().__post_init__()
        # Newton runs the DC-motor actuators natively
        self.sim.use_newton_actuators = True
        # a 23 kg robot with 12 contacts needs more constraint rows than the Go2 defaults
        newton = self.sim.physics.newton_mjwarp
        newton.solver_cfg.njmax = 160
        newton.solver_cfg.nconmax = 64
        # scene: no assets from NVIDIA's Nucleus server (the packed Amarel env has no omni.client):
        # procedural terrain only, no MDL ground material, untextured dome light
        self.scene.terrain.visual_material = None
        self.scene.sky_light.spawn.texture_file = None
        self.scene.robot = replace(MEVIUS2_CFG, prim_path="{ENV_REGEX_NS}/Robot")
        # the kit-less MJCF converter nests the rigid bodies under Robot/Geometry/base_link/...
        # (scapula -> thigh -> calf), so the stock "Robot/[^/]*" sensor path matches nothing
        self.scene.height_scanner.prim_path = "{ENV_REGEX_NS}/Robot/Geometry/base_link"
        self.scene.contact_forces.prim_path = "{ENV_REGEX_NS}/Robot/Geometry/base_link(/.*_(scapula|thigh|calf)_link)?"
        # MEVIUS2 policy: target = 0.2 * action + default
        self.actions.joint_pos.scale = 0.2
        # events
        self.events.push_robot = None
        # MEVIUS2 added -2..+4 kg to a ~23 kg base; Isaac Lab 3 scales the mass log-uniformly instead
        self.events.add_base_mass.params["mass_distribution_params"] = (0.9, 1.2)
        self.events.add_base_mass.params["asset_cfg"].body_names = "base_link"
        self.events.base_com.params["asset_cfg"].body_names = "base_link"
        self.events.base_external_force_torque.params["asset_cfg"].body_names = "base_link"
        self.events.reset_robot_joints.params["position_range"] = (1.0, 1.0)
        # rewards
        self.rewards.feet_air_time.params["sensor_cfg"].body_names = ".*_calf_link"
        self.rewards.feet_air_time.weight = 0.25
        self.rewards.undesired_contacts.params["sensor_cfg"].body_names = [".*_thigh_link", ".*_scapula_link"]
        self.rewards.undesired_contacts.weight = -1.0
        self.rewards.dof_torques_l2.weight = -1.0e-5
        self.rewards.track_lin_vel_xy_exp.weight = 1.5
        self.rewards.track_ang_vel_z_exp.weight = 0.75
        self.rewards.dof_acc_l2.weight = -2.5e-7
        self.rewards.action_rate_l2.weight = -0.005
        self.rewards.base_height_l2.weight = -30.0
        self.rewards.base_height_l2.params["sensor_cfg"] = SceneEntityCfg("height_scanner")
        # terminations
        self.terminations.base_contact.params["sensor_cfg"].body_names = ["base_link", ".*_scapula_link"]
        # generated terrains are finite: a robot that walks off the edge falls forever, never touches
        # anything, and its base-height and vertical-velocity penalties grow without bound (the 16 Nov
        # runs diverged this way), so end the episode instead. The stock rough terrains include inverted
        # pyramid stairs that descend up to about 2 m below the border (the first rough run ended 13% of
        # its episodes at -1 m while robots were legitimately walking down them), so the floor sits at -5 m.
        self.terminations.fell_through = DoneTerm(func=mdp.root_height_below_minimum, params={"minimum_height": -5.0})
        # commands: MEVIUS2 trained to 1 m/s forward, 0.8 m/s sideways, 1.2 rad/s yaw
        self.commands.base_velocity.ranges.lin_vel_x = (-1.0, 1.0)
        self.commands.base_velocity.ranges.lin_vel_y = (-0.8, 0.8)
        self.commands.base_velocity.ranges.ang_vel_z = (-1.2, 1.2)


@configclass
class Mevius2RoughEnvCfg_PLAY(Mevius2RoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.play_mode()
        self.scene.num_envs = 32
        self.scene.env_spacing = 2.5
        if self.scene.terrain.terrain_generator is not None:
            self.scene.terrain.terrain_generator.num_rows = 5
            self.scene.terrain.terrain_generator.num_cols = 5
            self.scene.terrain.terrain_generator.curriculum = False
        self.observations.policy.enable_corruption = False
        self.events.base_external_force_torque = None
        self.events.push_robot = None
