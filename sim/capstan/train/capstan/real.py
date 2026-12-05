"""What a policy on the real robot can and cannot see (the Capstan-*-Real tasks).

The robot has an IMU (turn rates and the direction of gravity) and an encoder on each motor. It has no sensor for
its own speed over the ground, and its joint angles are the motors' angles, which are not quite the joints' own:
the rope between them has slack, stretch and a zero error (capstan_actuator.py). So the policy's joint angles are
read on the motors' side here, and the body's velocity is left out of what it sees. The critic, which only exists
during training, gets the true velocity and the drive each robot drew.
"""
from __future__ import annotations

import torch

from isaaclab.managers import SceneEntityCfg

from .capstan_actuator import CapstanLegs

_checked = []


def joint_pos_measured(env, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """Joint angles from the standing pose as the motors' encoders give them."""
    asset = env.scene[asset_cfg.name]
    legs = CapstanLegs.last
    if not _checked:
        assert list(asset.joint_names) == list(legs.joint_names), (asset.joint_names, legs.joint_names)
        _checked.append(True)
    return asset.data.joint_pos.torch - asset.data.default_joint_pos.torch + legs.pos_error


def drive_state(env) -> torch.Tensor:
    """For the critic: the drive this robot drew (zero error, slack, strength, friction, give, latency, speed)."""
    a = CapstanLegs.last
    return torch.cat([a.zero / 0.02, a.slack / 0.01, a.strength - 1.0, a.coulomb, a.viscous, a.give * 1000.0,
                      a.delay[:, None].float() / 3.0, a.speed - 1.0], dim=1)
