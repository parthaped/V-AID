"""Following a body-language clip (Capstan-Act-v0): observation and reward terms.

The clips are acts.npz beside this file, written by sim/capstan/capstan_acts.py: for each clip and each 0.02 s
frame, the twelve joint angles, the body's height, gravity in the body's frame (its roll and pitch) and which feet
are down. A robot stands for REST seconds, plays its clip, and starts again; which clip a robot plays is fixed by
its index, and every episode starts inside the rest, so a clip always begins from standing.

The policy is not told which clip it is in. It sees the clip's joint angles now and AHEAD seconds on (24 numbers
after the walking policy's 48), so it learns to follow whatever joint angles it is handed while keeping its balance,
and a clip written later can be played through the same policy as long as it stays near what these cover.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np
import torch

from isaaclab.managers import SceneEntityCfg

from .rewards import foot_pos

HERE = Path(__file__).resolve().parent
REST, AHEAD = 1.0, 0.10
_C: dict = {}


def _clips(env):
    """The clips as tensors on the env's device, joints in the articulation's order, feet in the order of the shank bodies."""
    if "q" not in _C:
        z = np.load(HERE / "acts.npz")
        asset = env.scene["robot"]
        clip_joints = [str(n) for n in z["joint_names"]]
        order = [clip_joints.index(n) for n in asset.joint_names]
        dev = env.device
        _C["q"] = torch.tensor(z["q"][:, :, order], dtype=torch.float32, device=dev)            # (clips, frames, 12)
        _C["z"] = torch.tensor(z["z"], dtype=torch.float32, device=dev)
        _C["g"] = torch.tensor(z["gravity"], dtype=torch.float32, device=dev)
        _C["down"] = torch.tensor(z["down"], dtype=torch.float32, device=dev)                   # feet as FR, FL, BR, BL
        _C["n"] = torch.tensor(z["frames"], dtype=torch.long, device=dev)
        _C["dt"] = float(z["dt"])
        _C["legs"] = [clip_joints[3 * i].split("_")[0] for i in range(4)]
        k = _C["q"].shape[0]
        idx = torch.arange(env.num_envs, device=dev)
        _C["clip"] = idx % k
        _C["offset"] = torch.remainder(idx.float() * 0.6180339887, 1.0)
        print(f"[capstan] {k} clips {[str(n) for n in z['names']]}, frames {z['frames'].tolist()}, joints as {list(asset.joint_names)}", flush=True)
    return _C


def _frame(env, ahead: float = 0.0):
    """Clip and frame index for every robot, `ahead` seconds from now."""
    c = _clips(env)
    n = c["n"][c["clip"]]
    period = REST + n.float() * c["dt"]
    u = torch.remainder(env.episode_length_buf.float() * env.step_dt + c["offset"] * REST + ahead, period)
    f = torch.clamp(torch.round((u - REST) / c["dt"]).long(), min=0)
    return c, c["clip"], torch.minimum(f, n - 1)


def act_reference(env, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """Observation: the clip's joint angles now and AHEAD seconds on, from the standing pose. Shape (envs, 24)."""
    default = env.scene[asset_cfg.name].data.default_joint_pos.torch
    c, k, f = _frame(env)
    _, _, f2 = _frame(env, AHEAD)
    return torch.cat([c["q"][k, f] - default, c["q"][k, f2] - default], dim=1)


def act_joint_pos(env, sigma: float = 0.35, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """exp(-(sum of squared joint errors) / sigma^2) against the clip's frame."""
    c, k, f = _frame(env)
    q = env.scene[asset_cfg.name].data.joint_pos.torch
    return torch.exp(-torch.sum(torch.square(q - c["q"][k, f]), dim=1) / sigma ** 2)


def act_body(env, sigma_z: float = 0.03, sigma_g: float = 0.10, asset_cfg: SceneEntityCfg = SceneEntityCfg("robot")) -> torch.Tensor:
    """The body where the clip has it: height within about 30 mm and roll and pitch within about 6 degrees."""
    c, k, f = _frame(env)
    data = env.scene[asset_cfg.name].data
    ez = torch.square(data.root_pos_w.torch[:, 2] - c["z"][k, f]) / sigma_z ** 2
    eg = torch.sum(torch.square(data.projected_gravity_b.torch[:, :2] - c["g"][k, f][:, :2]), dim=1) / sigma_g ** 2
    return torch.exp(-ez - eg)


def _feet_down_ref(env, asset_cfg: SceneEntityCfg):
    """Which feet the clip has on the ground, in the order of the bodies asset_cfg picked (the shanks)."""
    c, k, f = _frame(env)
    if "feet_order" not in c:
        names = env.scene[asset_cfg.name].body_names
        ids = asset_cfg.body_ids
        picked = names if isinstance(ids, slice) else [names[i] for i in ids]
        c["feet_order"] = [c["legs"].index(str(n).split("_")[0]) for n in picked]
        print(f"[capstan] feet as {picked}", flush=True)
    return c["down"][k, f][:, c["feet_order"]] > 0.5


def act_feet(env, sensor_cfg: SceneEntityCfg, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Share of the four feet that are not as the clip has them: in the air where it plants them, or down where it lifts them."""
    air = env.scene.sensors[sensor_cfg.name].data.current_air_time.torch[:, sensor_cfg.body_ids] > 0.0
    return torch.mean((air == _feet_down_ref(env, asset_cfg)).float(), dim=1)


def act_feet_slide(env, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Horizontal speed (up to 1 m/s) of the feet the clip keeps planted: a planted foot should not creep. The speed
    is the foot centre's move since the last step, so it does not depend on which point of the shank a body's
    velocity is given at."""
    c = _clips(env)
    xy = foot_pos(env, asset_cfg)[..., :2]
    last = c.get("foot_xy")
    c["foot_xy"] = xy.clone()
    if last is None or last.shape != xy.shape:
        return torch.zeros(env.num_envs, device=env.device)
    v = torch.clamp((xy - last).norm(dim=-1) / env.step_dt, max=1.0)
    started = (env.episode_length_buf > 1).float()                  # the first step after a reset has no last position
    return torch.sum(v * _feet_down_ref(env, asset_cfg), dim=1) * started
