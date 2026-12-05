"""Replay a gait trained on Amarel on the capstan dog's MuJoCo twin and measure it.

    .venv/Scripts/python sim/capstan/capstan_policy.py --policy sim/policies/kbr_trote2_1r_policy.pt
    .venv/Scripts/python sim/capstan/capstan_policy.py --policy ... --video docs/chase-dog/capstan_gait_trained.mp4

The policy was trained in Isaac Lab 3 + Newton on a plain tree of the robot (sim/capstan/train/). The twin here is the
fuller model: the crank and rod, the knee motor's rotor on hip + knee, the knee spring as a cord over its heel, the
arm as its own bodies. So this run is the check that the gait does not depend on what the tree leaves out.

What the policy sees and commands, as in training: body velocity and turn rate in the body's frame, the direction of
gravity, the commanded speed, the twelve joint angles from the walking pose, the joint speeds and its last action
(48 numbers, joints in the order BL, BR, FL, FR; collar, hip, knee); out come twelve joint targets, 0.2 rad a unit,
50 times a second. Each motor follows its target through the twin's position loop (KP 150, KD 5 at its output: the
knee motor on hip + knee) inside its own peak torque. The body's velocity is read from the simulator; on the robot
it would have to be estimated.
"""
import argparse
import json
import os
import sys

import mujoco
import numpy as np
import torch

from capstan_gait import cm, ct  # noqa: F401
import capstan_gait as cg
import capstan_model as KM

OUT = os.path.join(cg.ROOT, "docs", "chase-dog") if hasattr(cg, "ROOT") else os.path.normpath(os.path.join(cg.HERE, "..", "..", "docs", "chase-dog"))
LAB3_LEGS = ["BL", "BR", "FL", "FR"]
LAB3_FROM_MJCF = np.array([cm.LEGS.index(leg) * 3 + j for leg in LAB3_LEGS for j in range(3)])
MJCF_FROM_LAB3 = np.argsort(LAB3_FROM_MJCF)
ACTION_SCALE = 0.2
DECIMATION = round(0.02 / cm.TIMESTEP)
WALK = np.array([0.0, *cg.leg_ik(0.0, cg.H_WALK)] * 4)          # the pose the actions are measured from
CONTINUOUS_MOTOR_NM, EFFICIENCY = 0.45, 0.95                     # the rewound motor's continuous torque is a guess


class PolicyRobot(cg.Robot):
    """The capstan twin walking on a trained policy instead of the scripted trot."""

    def __init__(self, m, d, policy):
        super().__init__(m, d)
        self.policy = torch.jit.load(policy, map_location="cpu").eval()
        self.extra = None                 # a function giving the numbers a task adds after the 48 (the hop's phase, a clip's joint angles): capstan_tricks.py

    def step(self):
        m, d, ix = self.m, self.d, self.ix
        if self.policy_on and self.k % DECIMATION == 0:
            q = self.quat
            v, w = d.qvel[ix.base_v:ix.base_v + 3], d.qvel[ix.base_v + 3:ix.base_v + 6]
            obs = np.concatenate([
                ct.quat_rotate_inverse(q, v), w.copy(), ct.quat_rotate_inverse(q, np.array([0.0, 0.0, -1.0])), self.cmd,
                (d.qpos[ix.leg_q] - WALK)[LAB3_FROM_MJCF], d.qvel[ix.leg_v][LAB3_FROM_MJCF], self.last_action,
                *([np.asarray(self.extra(), float)] if self.extra is not None else []),
            ]).astype(np.float32)
            with torch.no_grad():
                act = self.policy(torch.from_numpy(obs)[None]).numpy()[0]
            self.last_action = act
            self.leg_target = WALK + ACTION_SCALE * act[MJCF_FROM_LAB3]
        tau = cg.KP * (self.A @ (self.leg_target - d.qpos[ix.leg_q])) - cg.KD * (self.A @ d.qvel[ix.leg_v])
        self.tau = np.clip(tau, -self.torque_limit, self.torque_limit)
        self.at_limit += int((np.abs(tau) >= self.torque_limit).any())
        d.ctrl[ix.leg_u] = self.tau
        step = ct.ARM_SPEED * m.opt.timestep
        self.arm_cmd += np.clip(self.arm_goal - self.arm_cmd, -step, step)
        d.ctrl[ix.arm_u] = np.clip(self.arm_cmd, ix.arm_range[:, 0], ix.arm_range[:, 1])
        mujoco.mj_step(m, d)
        self.k += 1


def model(tiles=False):
    """The full twin, compiled."""
    spec = cm.build_spec()
    cm.add_studio(spec)
    if tiles:                                                    # 0.5 m floor tiles so the video shows the ground going by; contact is unchanged
        spec.add_texture(name="tiles", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                         rgb1=[0.66, 0.68, 0.71], rgb2=[0.60, 0.62, 0.65], width=256, height=256)
        mat = spec.add_material(name="tiles", texrepeat=[1, 1], texuniform=True)
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "tiles"
        mat.reflectance = 0.05
        spec.geom("floor").material = "tiles"
    return cm.compile_model(spec)


def fresh(policy, tiles=False):
    m = model(tiles)
    d = mujoco.MjData(m)
    return m, d, PolicyRobot(m, d, policy)


def drive_loss():
    """Watts of winding heat per (N.m at the joint) squared, for each of the twelve motors. It follows from the drive's
    own straight torque-speed line (model.json: stall torque and no-load speed at the bus voltage): at stall all of
    stall torque x no-load speed is heat. An estimate like the line itself: the winding is not measured."""
    with open(os.path.join(cg.HERE, "train", "capstan" + KM.VARIANT, "model.json"), encoding="utf-8") as f:
        mdl = json.load(f)
    return np.array([mdl["no_load_rad_s"][k] / mdl["stall_Nm"][k] for k in ("collar", "hip", "knee")] * 4)


def run(policy, cmd, seconds=10.0, settle=2.0, frames=None, make=None, push=None):
    """Walk at one command (or cmd(t) for a schedule). Returns speed, turn rate, tilt, the motors' torques and how long any sat at its limit.
    make: another way to build the twin (capstan_real.maker); push: (at s, newtons xyz on the body, for s)."""
    m, d, r = (make or fresh)(policy, tiles=frames is not None)
    trunk = m.jnt_bodyid[m.joint("base_joint").id]
    r.reset()
    r.policy_on = True
    n, k0 = round(seconds / m.opt.timestep), round(settle / m.opt.timestep)
    cont = np.array([CONTINUOUS_MOTOR_NM * KM.RATIO[k] * EFFICIENCY for k in ("collar", "hip", "knee")])
    tau, speed, tilt, start, turned, yaw, limit0, fell = [], [], 0.0, None, 0.0, None, 0, False
    feet, floor = [m.geom(f"{leg}_foot_link").id for leg in cm.LEGS], m.geom("floor").id
    foot_r = float(m.geom_size[feet[0]][0])
    down = np.ones(4, bool)                                        # which feet are on the floor
    steps, stance, swings, lift, peak_lift, t_up = np.zeros(4), np.zeros(4), [], [], np.zeros(4), np.zeros(4)
    body, joints, targets, last_target = [], [], [], None
    loss, work, heat, drawn = drive_loss(), 0.0, 0.0, 0.0          # joules after the settling time: motor output work (positive only), winding heat, drawn from the bus
    for k in range(n):
        r.cmd[:] = cmd(d.time) if callable(cmd) else cmd
        if push is not None:
            d.xfrc_applied[trunk, :3] = push[1] if push[0] <= d.time < push[0] + push[2] else 0.0
        r.step()
        now = np.zeros(4, bool)
        for c in d.contact[:d.ncon]:
            for i, g in enumerate(feet):
                if (c.geom1 == g and c.geom2 == floor) or (c.geom2 == g and c.geom1 == floor):
                    now[i] = True
        if k >= k0:
            z = np.array([d.geom_xpos[g][2] - foot_r for g in feet])
            for i in range(4):
                if down[i] and not now[i]:
                    t_up[i], peak_lift[i] = d.time, 0.0
                elif not down[i] and now[i] and t_up[i] > 0 and d.time - t_up[i] > 0.04:      # a touchdown after a real swing, not a chatter
                    steps[i] += 1
                    swings.append(d.time - t_up[i])
                    lift.append(peak_lift[i])
                if not now[i]:
                    peak_lift[i] = max(peak_lift[i], z[i])
            stance += now
            body.append([d.qvel[r.ix.base_v + 2], d.qvel[r.ix.base_v + 3], d.qvel[r.ix.base_v + 4]])
            joints.append(d.qacc[r.ix.leg_v].copy())
            if k % DECIMATION == 0:
                target = np.array(r.leg_target, float).copy()
                if last_target is not None:
                    targets.append((target - last_target) / (DECIMATION * m.opt.timestep))
                last_target = target
        down = now
        if frames is not None and k % frames[1] == 0:
            frames[0](m, d)
        if k == k0:
            start, yaw, limit0 = (r.pos[:2].copy(), d.time), r.yaw, r.at_limit
        if k >= k0:
            tau.append(r.tau.copy())
            p_out, p_heat = r.tau * (r.A @ d.qvel[r.ix.leg_v]), loss * r.tau ** 2
            work += float(np.maximum(p_out, 0.0).sum()) * m.opt.timestep
            heat += float(p_heat.sum()) * m.opt.timestep
            drawn += float(np.maximum(p_out + p_heat, 0.0).sum()) * m.opt.timestep     # a motor being driven backwards gives nothing back to the bus
            tilt = max(tilt, r.tilt_deg())
            turned += ct.wrap(r.yaw - yaw)
            yaw = r.yaw
        if r.tilt_deg() > 60.0 or r.pos[2] < 0.15:
            fell = True
            break
    if fell or start is None:
        return dict(commanded=None if callable(cmd) else list(cmd), fell=True, at_s=round(float(d.time), 2))
    T = d.time - start[1]
    tau = np.array(tau).reshape(len(tau), 4, 3)
    rms, pk = np.sqrt((tau ** 2).mean(0)).max(0), np.abs(tau).max((0, 1))
    c, s = np.cos(r.yaw), np.sin(r.yaw)
    dxy = r.pos[:2] - start[0]
    out = dict(commanded=None if callable(cmd) else list(cmd), fell=False, speed_m_s=round(float(np.linalg.norm(dxy) / T), 3), turn_deg_s=round(float(np.degrees(turned) / T), 1),
               max_tilt_deg=round(tilt, 1), base_height_m=round(float(r.pos[2]), 3),
               share_of_time_a_motor_is_at_its_limit=round((r.at_limit - limit0) / max(1, n - k0), 4))
    body, f = np.array(body), float(steps.mean() / T)
    lin = float(np.linalg.norm(dxy) / T)
    out["stride"] = dict(steps_per_foot_per_s=round(f, 2), stride_length_m=round(lin / f, 3) if f > 0 else None,
                         swing_time_s=round(float(np.mean(swings)), 3) if swings else None, foot_lift_mm=round(1000 * float(np.mean(lift)), 1) if lift else None,
                         share_of_time_a_foot_is_down=round(float(stance.mean() / max(1, n - k0)), 3))
    out["smoothness"] = dict(body_vertical_speed_rms_m_s=round(float(np.sqrt((body[:, 0] ** 2).mean())), 4),
                             body_roll_pitch_rate_rms_deg_s=round(float(np.degrees(np.sqrt((body[:, 1:] ** 2).sum(1).mean()))), 2),
                             joint_acceleration_rms_rad_s2=round(float(np.sqrt((np.array(joints) ** 2).mean())), 1),
                             target_rate_rms_rad_s=round(float(np.sqrt((np.array(targets) ** 2).mean())), 3) if targets else None)
    weight = float(m.body_mass.sum()) * 9.81
    out["energy"] = dict(motor_output_W=round(work / T, 1), winding_heat_W=round(heat / T, 1), drawn_from_the_bus_W=round(drawn / T, 1),
                         cost_of_transport=round(drawn / T / (weight * lin), 2) if lin > 0.05 else None,
                         cost_of_transport_motor_output_only=round(work / T / (weight * lin), 3) if lin > 0.05 else None,
                         heat_over_what_the_motors_can_shed=round(float(((tau / cont) ** 2).mean(0).sum()) / 12.0, 3),
                         note="twelve leg motors only (no computer, drivers' idle draw or arm); winding heat from the drive's torque-speed line, an estimate")
    for i, name in enumerate(("abduction", "hip", "knee")):
        out[name] = dict(rms_Nm=round(float(rms[i]), 1), peak_Nm=round(float(pk[i]), 1), rms_over_continuous=round(float(rms[i] / cont[i]), 2),
                         peak_over_peak=round(float(pk[i] / r.torque_limit[i]), 2))
    return out


SCHEDULE = [(5.0, (0.4, 0.0, 0.0), "forward, 0.4 m/s commanded"), (9.5, (0.6, 0.0, 0.0), "forward, 0.6 m/s commanded"),
            (14.0, (0.0, 0.2, 0.0), "sideways, 0.2 m/s commanded"), (18.5, (0.0, 0.0, 0.6), "turning, 0.6 rad/s commanded"),
            (22.0, (0.0, 0.0, 0.0), "standing")]


def video(policy, path, make=None, notes=None):
    """One continuous run through SCHEDULE, camera following the body, captions drawn on."""
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont
    try:
        big, small, tiny = ImageFont.truetype("segoeuib.ttf", 34), ImageFont.truetype("segoeui.ttf", 22), ImageFont.truetype("segoeui.ttf", 16)
    except OSError:
        big = small = tiny = ImageFont.load_default()
    ren, cam, w = None, mujoco.MjvCamera(), imageio.get_writer(path, fps=40, quality=8, macro_block_size=None)
    cam.type, cam.distance, cam.azimuth, cam.elevation = mujoco.mjtCamera.mjCAMERA_FREE, 1.9, 125.0, -16.0
    look = np.array([0.0, 0.0, 0.26])
    notes = notes or (("" if KM.KNEES_BACK else "Earlier layout, front legs mirroring the rear. ") +
             "Gait trained in Isaac Lab + Newton on Rutgers Amarel, replayed here in MuJoCo on the full model, in real time.",
             "Not simulated: the ropes (each drive is an ideal ratio) and sensing (body velocity is read from the simulator).")

    def phase(t):
        for end, cmd, label in SCHEDULE:
            if t < end:
                return cmd, label
        return SCHEDULE[-1][1:]

    def shot(m_, d_):
        nonlocal ren
        if ren is None:
            ren = mujoco.Renderer(m_, 720, 1280)
        look[:2] += 0.12 * (d_.qpos[:2] - look[:2])              # follow the body smoothly
        cam.lookat[:] = look
        key = m_.light("key").id                                 # the shadow map is centred on the key light: keep it over the robot
        d_.light_xpos[key][:2] = d_.qpos[:2] + m_.light_pos[key][:2]
        ren.update_scene(d_, cam)
        im = Image.fromarray(ren.render())
        dr = ImageDraw.Draw(im, "RGBA")
        v = d_.qvel[:3]
        dr.rounded_rectangle((28, 24, 700, 112), 12, fill=(255, 255, 255, 215))
        dr.text((46, 30), phase(d_.time)[1], fill=(43, 46, 51), font=big)
        dr.text((46, 76), f"t = {d_.time:4.1f} s    body speed {float(np.hypot(v[0], v[1])):.2f} m/s    turn {np.degrees(d_.qvel[5]):+.0f} deg/s", fill=(43, 46, 51), font=small)
        dr.rounded_rectangle((28, 644, 56 + max(int(dr.textlength(line, font=tiny)) for line in notes), 702), 8, fill=(255, 255, 255, 215))
        for i, line in enumerate(notes):
            dr.text((42, 649 + 25 * i), line, fill=(60, 64, 70), font=tiny)
        w.append_data(np.asarray(im))

    res = run(policy, lambda t: phase(t)[0], SCHEDULE[-1][0], 1.0, frames=(shot, round(1 / 40 / cm.TIMESTEP)), make=make)
    w.close()
    res["schedule"] = [dict(until_s=e, commanded=list(c), label=l) for e, c, l in SCHEDULE]
    return res


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--video", default=None)
    ap.add_argument("--out", default=os.path.join(OUT, "capstan_gait_trained.json"))
    ap.add_argument("--video-only", action="store_true", help="keep the cases already in --out and only render the video again")
    a = ap.parse_args()
    cases = {"stand": (0.0, 0.0, 0.0), "forward_0.2": (0.2, 0.0, 0.0), "forward_0.4": (0.4, 0.0, 0.0), "forward_0.6": (0.6, 0.0, 0.0),
             "back_0.3": (-0.3, 0.0, 0.0), "sideways_0.2": (0.0, 0.2, 0.0), "turn_0.6_rad_s": (0.0, 0.0, 0.6), "forward_0.4_and_turn_0.4": (0.4, 0.0, 0.4)}
    rep = dict(robot="capstan dog, fifth draft (21:1 hip and knee)" + (", all four knees pointing back" if KM.KNEES_BACK else ", earlier layout with front legs mirroring the rear"),
               knees="back" if KM.KNEES_BACK else "front legs mirror the rear legs", policy=os.path.basename(a.policy),
               note="policy trained in Isaac Lab 3 + Newton on a plain tree of the robot, replayed here on the MuJoCo twin; body velocity read from the simulator; "
                    "the motor's continuous torque (0.45 N.m) is a guess; nothing built or measured",
               cases={})
    if a.video_only and os.path.exists(a.out):
        with open(a.out, encoding="utf-8") as f:
            rep["cases"] = json.load(f)["cases"]
        cases = {}
    for name, cmd in cases.items():
        rep["cases"][name] = run(a.policy, cmd)
        print(name, json.dumps(rep["cases"][name]), flush=True)
    if a.video:
        rep["video"] = dict(file=os.path.basename(a.video), **video(a.policy, a.video))
    with open(a.out, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    print("wrote", a.out)


if __name__ == "__main__":
    main()
