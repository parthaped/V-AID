"""Flat-ground velocity task plus dog-clip imitation (Isaac Lab 3 + Newton): the policy is rewarded for
matching the retargeted dog gait at the clip phase while tracking a velocity command held near the
clip's own speed."""
from isaaclab.managers import ObservationTermCfg, RewardTermCfg
from isaaclab.utils import configclass

from .flat_env_cfg import Mevius2FlatEnvCfg
from .imitation import MotionClip, clip_phase, track_clip_joint_pos, track_clip_joint_vel


def _clip_speed() -> float:
    try:
        return MotionClip().speed
    except Exception:
        return 0.5


@configclass
class Mevius2ImitateEnvCfg(Mevius2FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        v = _clip_speed()
        self.observations.policy.clip_phase = ObservationTermCfg(func=clip_phase)
        self.rewards.track_clip_joint_pos = RewardTermCfg(func=track_clip_joint_pos, weight=1.0, params={"sigma": 0.6})
        self.rewards.track_clip_joint_vel = RewardTermCfg(func=track_clip_joint_vel, weight=0.3, params={"sigma": 8.0})
        self.rewards.feet_air_time.weight = 0.0                      # the clip decides the footfall timing
        self.commands.base_velocity.ranges.lin_vel_x = (0.7 * v, 1.1 * v)
        self.commands.base_velocity.ranges.lin_vel_y = (-0.1, 0.1)
        self.commands.base_velocity.ranges.ang_vel_z = (-0.3, 0.3)
        self.commands.base_velocity.rel_standing_envs = 0.0


@configclass
class Mevius2ImitateEnvCfg_PLAY(Mevius2ImitateEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        v = _clip_speed()
        self.play_mode()
        self.scene.num_envs = 16
        self.scene.env_spacing = 2.5
        self.observations.policy.enable_corruption = False
        self.events.base_external_force_torque = None
        self.events.push_robot = None
        self.commands.base_velocity.ranges.lin_vel_x = (v, v)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)
