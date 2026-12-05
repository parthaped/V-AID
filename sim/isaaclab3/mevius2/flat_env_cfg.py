"""MEVIUS2 velocity tracking on flat ground: the first gait to train."""
import isaaclab.terrains as terrain_gen
from isaaclab.utils import configclass

from .rough_env_cfg import Mevius2RoughEnvCfg


@configclass
class Mevius2FlatEnvCfg(Mevius2RoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        # flat ground as a generated mesh: terrain_type="plane" is a USD on NVIDIA's asset server
        # (needs omni.client); the generator is procedural and runs offline. 64 flat patches of 40 x 40 m
        # plus a 20 m border: a robot commanded at 1 m/s for the 20 s episode (plus pushes) stays at
        # least 15 m from the world's edge, where it would otherwise fall forever (the 8 x 8 m patches
        # with a 2 m border of the first runs let edge robots walk off within one episode).
        self.scene.terrain.terrain_type = "generator"
        self.scene.terrain.max_init_terrain_level = 0
        self.scene.terrain.terrain_generator = terrain_gen.TerrainGeneratorCfg(
            size=(40.0, 40.0), border_width=20.0, num_rows=8, num_cols=8, curriculum=False,
            sub_terrains={"flat": terrain_gen.MeshPlaneTerrainCfg(proportion=1.0)},
        )
        # ground is z = 0 here, so anything below a lying body has left the terrain
        self.terminations.fell_through.params["minimum_height"] = 0.1
        self.scene.height_scanner = None
        self.observations.policy.height_scan = None
        self.curriculum.terrain_levels = None
        self.rewards.flat_orientation_l2.weight = -2.5
        self.rewards.feet_air_time.weight = 0.25
        self.rewards.base_height_l2.params["sensor_cfg"] = None


@configclass
class Mevius2FlatEnvCfg_PLAY(Mevius2FlatEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.play_mode()
        self.scene.num_envs = 16
        self.scene.env_spacing = 2.5
        self.observations.policy.enable_corruption = False
        self.events.base_external_force_torque = None
        self.events.push_robot = None
        self.commands.base_velocity.ranges.lin_vel_x = (0.6, 0.6)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.ang_vel_z = (0.0, 0.0)
        self.commands.base_velocity.ranges.heading = (0.0, 0.0)
