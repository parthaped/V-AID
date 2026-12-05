"""Motion-imitation terms for the MEVIUS2 velocity task (Isaac Lab 3): track a retargeted dog clip.

The clip comes from sim/gait/retarget_dog.py (AI4Animation dog mocap retargeted onto MEVIUS2,
60 Hz frames time-stretched 2x, joint order FR, FL, BR, BL x collar, hip, knee). Two pieces:

  * `ClipPhase` observation: sin and cos of the clip phase, so the policy knows where in the
    gait cycle the reference is (the same trick as motion_imitation's phase input);
  * `track_clip_joint_pos` / `track_clip_joint_vel` rewards: exp(-||q - q_ref(phase)||^2 / sigma^2),
    DeepMimic style, with q_ref looked up by the episode time modulo the clip length.

The clip file is chosen with VAID_CLIP (default "pace"); clips live next to this package in
../../gait/clips or at VAID_CLIP_DIR. Joint columns are matched to the articulation by name, so
the reference is independent of Isaac Lab's internal joint ordering.
"""
from __future__ import annotations

import os

import numpy as np
import torch

from isaaclab.assets import Articulation
from isaaclab.managers import ManagerTermBase, SceneEntityCfg
from isaaclab.utils import configclass
from isaaclab.managers import ObservationTermCfg, RewardTermCfg

CLIP_JOINTS = [f"{leg}_{j}_joint" for leg in ("FR", "FL", "BR", "BL") for j in ("collar", "hip", "knee")]
_HERE = os.path.dirname(os.path.abspath(__file__))
_DEFAULT_DIR = next((d for d in (os.path.normpath(os.path.join(_HERE, "..", "..", "gait", "clips")),      # repo: sim/gait/clips
                                 os.path.normpath(os.path.join(_HERE, "..", "clips")))                     # Amarel: lab3/clips
                     if os.path.isdir(d)), os.path.normpath(os.path.join(_HERE, "..", "..", "gait", "clips")))


class MotionClip:
    """A looped reference clip: joint positions and velocities indexed by time."""

    def __init__(self, name: str | None = None, device: str = "cpu"):
        name = name or os.environ.get("VAID_CLIP", "pace")
        path = os.path.join(os.environ.get("VAID_CLIP_DIR", _DEFAULT_DIR), f"{name}.npz")
        z = np.load(path)
        frames, vel, dt = z["frames"], z["joint_vel"], float(z["dt"])
        self.name, self.dt, self.n = name, dt, len(frames)
        self.duration = self.n * dt
        self.q = torch.tensor(frames[:, 7:], dtype=torch.float32, device=device)       # (n, 12)
        self.qd = torch.tensor(vel, dtype=torch.float32, device=device)
        self.root_h = torch.tensor(frames[:, 2], dtype=torch.float32, device=device)
        self.speed = float(np.linalg.norm(frames[-1, 0:2] - frames[0, 0:2]) / (dt * (self.n - 1)))

    def phase(self, t: torch.Tensor) -> torch.Tensor:
        return torch.remainder(t, self.duration) / self.duration

    def sample(self, t: torch.Tensor):
        """Linearly interpolated joint positions and velocities at times t (N,)."""
        k = torch.remainder(t, self.duration) / self.dt
        i0 = torch.floor(k).long() % self.n
        i1 = (i0 + 1) % self.n
        u = (k - torch.floor(k)).unsqueeze(-1)
        return (1 - u) * self.q[i0] + u * self.q[i1], (1 - u) * self.qd[i0] + u * self.qd[i1]


class ClipTermBase(ManagerTermBase):
    def __init__(self, cfg, env):
        super().__init__(cfg, env)
        self.clip = MotionClip(device=env.device)
        self.asset: Articulation = env.scene[cfg.params.get("asset_cfg", SceneEntityCfg("robot")).name]
        ids, _ = self.asset.find_joints(CLIP_JOINTS, preserve_order=True)
        self.joint_ids = torch.tensor(ids, dtype=torch.long, device=env.device)

    def episode_time(self, env):
        return env.episode_length_buf.float() * env.step_dt


class clip_phase(ClipTermBase):
    """Observation: [sin(2 pi phase), cos(2 pi phase)] of the reference clip."""

    def __call__(self, env, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")):
        ph = 2 * np.pi * self.clip.phase(self.episode_time(env))
        return torch.stack([torch.sin(ph), torch.cos(ph)], dim=-1)


class track_clip_joint_pos(ClipTermBase):
    """Reward exp(-sum((q - q_ref)^2) / sigma^2) over the twelve leg joints."""

    def __call__(self, env, sigma: float = 0.6, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")):
        q_ref, _ = self.clip.sample(self.episode_time(env))
        q = self.asset.data.joint_pos[:, self.joint_ids]
        return torch.exp(-torch.sum((q - q_ref) ** 2, dim=-1) / (sigma ** 2))


class track_clip_joint_vel(ClipTermBase):
    """Reward exp(-sum((qd - qd_ref)^2) / sigma^2), a softer term for the timing of the gait."""

    def __call__(self, env, sigma: float = 8.0, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")):
        _, qd_ref = self.clip.sample(self.episode_time(env))
        qd = self.asset.data.joint_vel[:, self.joint_ids]
        return torch.exp(-torch.sum((qd - qd_ref) ** 2, dim=-1) / (sigma ** 2))


@configclass
class ClipObsCfg:
    clip_phase = ObservationTermCfg(func=clip_phase)


def clip_reward_terms(pos_weight: float = 1.0, vel_weight: float = 0.3):
    return {
        "track_clip_joint_pos": RewardTermCfg(func=track_clip_joint_pos, weight=pos_weight, params={"sigma": 0.6}),
        "track_clip_joint_vel": RewardTermCfg(func=track_clip_joint_vel, weight=vel_weight, params={"sigma": 8.0}),
    }
