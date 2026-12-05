"""Characteristic animations for the capstan dog: short body-language clips that read as a mood.

    .venv/Scripts/python sim/capstan/capstan_acts.py                 # author the clips, check them, write them
    .venv/Scripts/python sim/capstan/capstan_acts.py --play          # play them on the full twin through the motors
    .venv/Scripts/python sim/capstan/capstan_acts.py --play --video docs/chase-dog/capstan_acts.mp4

What this follows: consumer robot dogs ship named tricks (Unitree Go2: stretch, sit, wiggle hips, pounce; Spot's
Choreographer: sway, body hold, front up, nod), and Disney Research's robot characters play artist-made clips through
a trained tracking policy (Design and Control of a Bipedal Robotic Character, RSS 2024). A robot with no head and no
tail still has the dog signals that live in the trunk: the play bow, the whole-body wag, the low slump, the lean and
tilt of interest, the stretch, the lifted paw. Sources are in sim/capstan/README.md.

How a clip is made: a body pose over time (height, lean, roll, pitch, yaw, and where each foot is), written below
as a few keys and a wobble; every frame is solved for the twelve joint angles on the robot's own model with the
planted feet held where they stand (damped least squares on the model's Jacobians). Each clip is then checked:
feet reach their places, joints stay inside their travel and the knee drum's, the centre of mass stays inside the
feet that are down, and no joint is asked to turn faster than the motors can at full torque. A clip that fails is
made smaller until it passes, and the size it ended at is written down.

Two ways to perform a clip:
  --play         the clip's joint angles go straight to the motors' position loops on the full twin (crank and rod,
                 spring cords, arm), simulated. No policy. Good for clips with all feet down.
  trained        train/ has a task that rewards a policy for following the same clips (Capstan-Act-v0); its policy
                 is replayed by capstan_policy.py. That is what can recover from a push.
Nothing here is built or measured. Angles and timings are ours, not copied from a product.

Writes sim/capstan/train/capstan/acts.npz (the clips, for training) and docs/chase-dog/capstan_acts.json.
On the main layout (all four knees pointing back) the clips are written to train/capstan_knees_back/acts.npz and
capstan_acts_knees_back.json. With CAPSTAN_KNEES=mirror they are solved on the earlier layout (front legs mirroring the
rear) and written to the files named above.
"""
import argparse
import json
import math
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(ROOT, "docs", "chase-dog")
VARIANT = "_knees_back" if os.environ.get("CAPSTAN_KNEES", "back") != "mirror" else ""  # each layout has its own clips (capstan_model.py has the same switch)
PKG = os.path.join(HERE, "train", "capstan" + VARIANT)
LEGS = ["FR", "FL", "BR", "BL"]
JOINTS = [f"{leg}_{j}_joint" for leg in LEGS for j in ("collar", "hip", "knee")]
DT = 0.02                                   # the policy's step, and the clips' frame time
SPEED_LIMIT = 5.0                           # rad/s: about half the hip and knee's no-load speed, where the motor still has its whole peak
COM_MARGIN = 0.020                          # m the centre of mass must stay inside the feet that are down


def smooth(u):
    u = min(1.0, max(0.0, u))
    return u * u * (3.0 - 2.0 * u)


def key(t, keys):
    """Value at t of a curve through (time, value) keys, eased in and out between them."""
    if t <= keys[0][0]:
        return keys[0][1]
    for (t0, v0), (t1, v1) in zip(keys, keys[1:]):
        if t <= t1:
            return v0 + (v1 - v0) * smooth((t - t0) / (t1 - t0))
    return keys[-1][1]


def window(t, t0, t1, ramp=0.25):
    """1 between t0 and t1, eased in and out over `ramp` seconds inside them."""
    return smooth((t - t0) / ramp) * smooth((t1 - t) / ramp)


class Model:
    """The robot's training tree (same links, masses and joints as the twin, no crank, rod or arm joints) for kinematics."""

    def __init__(self):
        self.m = mujoco.MjModel.from_xml_path(os.path.join(PKG, "mjcf", f"capstan_dog{VARIANT}.xml"))
        self.d = mujoco.MjData(self.m)
        self.info = json.load(open(os.path.join(PKG, "model.json"), encoding="utf-8"))
        m = self.m
        self.qadr = np.array([m.joint(j).qposadr[0] for j in JOINTS])
        self.dadr = np.array([m.joint(j).dofadr[0] for j in JOINTS])
        self.lo, self.hi = np.array([m.joint(j).range for j in JOINTS]).T
        self.feet = [m.geom(f"{leg}_foot_link").id for leg in LEGS]
        self.foot_r = float(m.geom_size[self.feet[0]][0])
        self.base = m.body("base_link").id
        self.neutral = np.array(self.info["walk_pose_rad"] * 4, float)
        self.z0 = float(self.info["walk_height_m"])
        self.pose(np.zeros(3), np.eye(3), self.neutral)
        self.feet0 = np.array([self.d.geom_xpos[g].copy() for g in self.feet])       # where the feet stand
        self.z0 += self.foot_r - float(self.feet0[:, 2].mean())                     # feet exactly on the floor
        self.pose(np.zeros(3), np.eye(3), self.neutral)
        self.feet0 = np.array([self.d.geom_xpos[g].copy() for g in self.feet])
        self.wheelbase = float(self.feet0[0, 0] - self.feet0[2, 0])

    def pose(self, offset, R, q):
        d = self.d
        d.qpos[:3] = np.array([0.0, 0.0, self.z0]) + offset
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, R.flatten())
        d.qpos[3:7] = quat
        d.qpos[self.qadr] = q
        mujoco.mj_kinematics(self.m, d)
        mujoco.mj_comPos(self.m, d)

    def solve(self, offset, R, targets, q):
        """Joint angles that put the four feet at `targets` (world) with the body at this pose. Returns q and the worst miss in m."""
        q = q.copy()
        jac = np.zeros((3, self.m.nv))
        for _ in range(60):
            self.pose(offset, R, q)
            worst = 0.0
            for i, g in enumerate(self.feet):
                err = targets[i] - self.d.geom_xpos[g]
                worst = max(worst, float(np.linalg.norm(err)))
                mujoco.mj_jacGeom(self.m, self.d, jac, None, g)
                J = jac[:, self.dadr[3 * i:3 * i + 3]]
                dq = J.T @ np.linalg.solve(J @ J.T + 1e-6 * np.eye(3), err)
                q[3 * i:3 * i + 3] = np.clip(q[3 * i:3 * i + 3] + np.clip(dq, -0.2, 0.2), self.lo[3 * i:3 * i + 3], self.hi[3 * i:3 * i + 3])
            if worst < 2e-4:
                break
        self.pose(offset, R, q)
        worst = max(float(np.linalg.norm(targets[i] - self.d.geom_xpos[g])) for i, g in enumerate(self.feet))
        return q, worst

    def com_xy(self):
        return self.d.subtree_com[self.base][:2].copy()


def rot(roll, pitch, yaw):
    """Body orientation from roll (left side up), pitch (nose down) and yaw (nose to the left), degrees."""
    r, p, y = (math.radians(v) for v in (roll, pitch, yaw))
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def inside(p, pts):
    """How far inside the polygon of the points p is, in m (negative: outside). The points are a foot pattern: convex."""
    c = pts.mean(0)
    order = np.argsort(np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0]))
    pts, best = pts[order], 1e9
    for a, b in zip(pts, np.roll(pts, -1, axis=0)):
        e = b - a
        best = min(best, float((e[0] * (p[1] - a[1]) - e[1] * (p[0] - a[0])) / np.linalg.norm(e)))
    return best


# ---------------------------------------------------------------------------------------------------------- the clips
# Each returns the body's pose at time t for a size a (1 = as drawn): x, y, z offsets in m, roll, pitch, yaw in
# degrees, and feet = {leg: (dx, dy, dz)} for a foot that leaves its place. L is the distance between front and rear feet.
def rock(front_drop, rear_drop, L):
    """Height and pitch of a body whose front and rear ends are lowered by these amounts."""
    return -(front_drop + rear_drop) / 2.0, math.degrees(math.atan2(front_drop - rear_drop, L))


def wag(yaw_deg, L):
    """Sideways shift that makes a yaw swing the rear and keep the front where it is."""
    return -(L / 2.0) * math.sin(math.radians(yaw_deg))


def play_bow(t, a, L):
    k = key(t, [(0.0, 0.0), (0.7, 1.0), (2.0, 1.0), (2.7, 0.0)])
    yaw = 5.0 * a * math.sin(2 * math.pi * 2.2 * (t - 0.8)) * window(t, 0.8, 2.0)      # the rear wags while the chest is down
    z, pitch = rock(0.150 * a * k, -0.012 * a * k, L)
    return dict(x=-0.030 * a * k, y=wag(yaw, L), z=z, pitch=pitch, yaw=yaw)


def wiggle(t, a, L):
    # Swinging the rear alone about the front feet (8 degrees at 1.5 Hz) put the abduction motors at their limit more
    # than half the time on the twin and slid the feet 150 mm; pivoting 0.3 of the way to the front does not.
    e = window(t, 0.0, 2.9, 0.5)
    yaw = 8.0 * a * e * math.sin(2 * math.pi * 1.4 * t)
    return dict(y=0.3 * wag(yaw, L), yaw=yaw, roll=2.0 * a * e * math.sin(2 * math.pi * 1.4 * t + math.pi / 2))


def slump(t, a, L):
    k = key(t, [(0.0, 0.0), (1.5, 1.0), (3.3, 1.0), (4.5, 0.0)])
    z, pitch = rock(0.140 * a * k, 0.095 * a * k, L)
    return dict(z=z - 0.008 * a * math.sin(2 * math.pi * 0.45 * (t - 1.5)) * window(t, 1.5, 3.3, 0.5), pitch=pitch)


def tilt(t, a, L):
    k = key(t, [(0.0, 0.0), (0.5, 1.0), (1.8, 1.0), (2.3, 0.0)])
    return dict(x=0.030 * a * k, roll=9.0 * a * k, yaw=9.0 * a * k, pitch=-5.0 * a * k)


def stretch(t, a, L):
    k1 = key(t, [(0.0, 0.0), (1.0, 1.0), (2.0, 1.0), (2.9, 0.0)])                     # chest down, weight back
    k2 = key(t, [(2.3, 0.0), (3.3, 1.0), (4.3, 1.0), (5.1, 0.0)])                     # then forward, rear low, nose up
    z, pitch = rock(0.140 * a * k1 - 0.020 * a * k2, 0.110 * a * k2 - 0.010 * a * k1, L)
    return dict(x=-0.050 * a * k1 + 0.070 * a * k2, z=z, pitch=pitch)


def paw(t, a, L):
    ks = key(t, [(0.0, 0.0), (0.8, 1.0), (3.4, 1.0), (4.2, 0.0)])                     # weight back and to the right
    kl = key(t, [(0.8, 0.0), (1.3, 1.0), (2.9, 1.0), (3.4, 0.0)])                     # the left front foot comes up
    z, pitch = rock(-0.010 * a * ks, 0.050 * a * ks, L)
    wave = 0.025 * a * math.sin(2 * math.pi * 1.5 * (t - 1.3)) * window(t, 1.3, 2.9)
    return dict(x=-0.040 * ks, y=-0.045 * ks, z=z, pitch=pitch, feet={"FL": (0.070 * a * kl, 0.0, 0.090 * a * kl + wave)} if kl > 0 else {})


def nod(t, a, L):
    e = window(t, 0.0, 2.4, 0.4)
    return dict(z=0.015 * a * e, pitch=7.0 * a * e * math.sin(2 * math.pi * 1.5 * t))


CLIPS = [("play_bow", play_bow, 2.7, "playful", "Play bow: chest down, rear up and wagging"),
         ("wiggle", wiggle, 2.9, "happy", "Wag: the body swings side to side, rear most"),
         ("slump", slump, 4.5, "sad", "Slump: sinks low, nose down, a slow sigh"),
         ("tilt", tilt, 2.3, "curious", "Tilt: leans in and cocks to one side"),
         ("stretch", stretch, 5.1, "content", "Stretch: chest down, then long and forward"),
         ("paw", paw, 4.2, "greeting", "Paw: sits back, lifts a front foot and waves it"),
         ("nod", nod, 2.4, "yes", "Nod: stands tall and nods")]


def author(model, fn, seconds, a):
    """One clip at size a: frames of joint angles, body height, gravity in the body's frame, feet down, and how it checks."""
    n = round(seconds / DT) + 1
    q = model.neutral.copy()
    Q, Z, G, C = [], [], [], []
    rep = dict(worst_foot_miss_mm=0.0, least_joint_margin_deg=1e9, least_shank_margin_deg=1e9, least_com_margin_mm=1e9, fastest_joint_rad_s=0.0)
    s_lo, s_hi = model.info["shank_range_rad"]
    for i in range(n):
        p = dict(x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0, feet={})
        p.update(fn(i * DT, a, model.wheelbase))
        R, offset = rot(p["roll"], p["pitch"], p["yaw"]), np.array([p["x"], p["y"], p["z"]])
        targets, down = model.feet0.copy(), np.ones(4)
        for leg, off in p["feet"].items():
            targets[LEGS.index(leg)] += np.array(off)
            down[LEGS.index(leg)] = 0.0
        last = q
        q, miss = model.solve(offset, R, targets, q)
        rep["worst_foot_miss_mm"] = max(rep["worst_foot_miss_mm"], 1000 * miss)
        rep["least_joint_margin_deg"] = min(rep["least_joint_margin_deg"], float(np.degrees(np.minimum(q - model.lo, model.hi - q).min())))
        shank = q.reshape(4, 3)[:, 1] + q.reshape(4, 3)[:, 2]
        rep["least_shank_margin_deg"] = min(rep["least_shank_margin_deg"], float(np.degrees(np.minimum(shank - s_lo, s_hi - shank).min())))
        rep["least_com_margin_mm"] = min(rep["least_com_margin_mm"], 1000 * inside(model.com_xy(), targets[down > 0][:, :2]))
        if i:
            rep["fastest_joint_rad_s"] = max(rep["fastest_joint_rad_s"], float(np.abs(q - last).max() / DT))
        Q.append(q.copy())
        Z.append(model.z0 + p["z"])
        G.append(R.T @ np.array([0.0, 0.0, -1.0]))
        C.append(down)
    rep = {k: round(v, 2) for k, v in rep.items()}
    rep["passes"] = bool(rep["worst_foot_miss_mm"] < 1.0 and rep["least_joint_margin_deg"] > 1.0 and rep["least_shank_margin_deg"] > 1.0
                         and rep["least_com_margin_mm"] > 1000 * COM_MARGIN and rep["fastest_joint_rad_s"] < SPEED_LIMIT)
    return np.array(Q), np.array(Z), np.array(G), np.array(C), rep


def make():
    model = Model()
    clips, meta = [], {}
    for name, fn, seconds, mood, label in CLIPS:
        for a in (1.0, 0.9, 0.8, 0.7, 0.6, 0.5):
            Q, Z, G, C, rep = author(model, fn, seconds, a)
            if rep["passes"]:
                break
        rep.update(size=a, seconds=seconds, mood=mood, label=label, frames=len(Q),
                   largest_pitch_deg=round(float(np.degrees(np.arcsin(np.clip(np.abs(G[:, 0]), 0, 1))).max()), 1),
                   lowest_body_mm=round(1000 * float(Z.min() - model.z0), 0))
        meta[name] = rep
        clips.append((Q, Z, G, C))
        print(f"{name:9s} size {a:.1f} {'ok ' if rep['passes'] else 'FAILS'} miss {rep['worst_foot_miss_mm']:.2f} mm, joint margin {rep['least_joint_margin_deg']:.1f} deg, "
              f"shank margin {rep['least_shank_margin_deg']:.1f} deg, centre of mass {rep['least_com_margin_mm']:.0f} mm inside, fastest joint {rep['fastest_joint_rad_s']:.2f} rad/s, "
              f"pitch up to {rep['largest_pitch_deg']} deg, body {rep['lowest_body_mm']:.0f} mm")
    T = max(len(c[0]) for c in clips)

    def pad(x, fill):
        return np.concatenate([x, np.repeat(fill[None], T - len(x), axis=0)]) if len(x) < T else x

    np.savez(os.path.join(PKG, "acts.npz"), names=np.array([c[0] for c in CLIPS]), joint_names=np.array(JOINTS), dt=DT,
             frames=np.array([len(c[0]) for c in clips]),
             q=np.array([pad(c[0], model.neutral) for c in clips], np.float32), z=np.array([pad(c[1], np.array(model.z0)) for c in clips], np.float32),
             gravity=np.array([pad(c[2], np.array([0.0, 0.0, -1.0])) for c in clips], np.float32), down=np.array([pad(c[3], np.ones(4)) for c in clips], np.float32))
    return model, meta


def load_clips():
    z = np.load(os.path.join(PKG, "acts.npz"))
    assert list(z["joint_names"]) == JOINTS
    return z


def play(video=None):
    """Every clip in turn on the full twin: the clip's joint angles are the motors' targets. One continuous simulation."""
    sys.path.insert(0, HERE)
    sys.path.insert(0, os.path.join(ROOT, "sim", "chase"))
    import capstan_gait as cg
    import capstan_model as KM
    import capstan_policy as cp
    from capstan_gait import cm

    z = load_clips()
    m, d, _ = twin(cm, cg)
    r = cg.Robot(m, d)
    r.reset()
    neutral = np.array(json.load(open(os.path.join(PKG, "model.json"), encoding="utf-8"))["walk_pose_rad"] * 4, float)
    sub = round(DT / m.opt.timestep)
    cont = np.array([cp.CONTINUOUS_MOTOR_NM * KM.RATIO[k] * cp.EFFICIENCY for k in ("collar", "hip", "knee")])
    feet, floor = [m.geom(f"{leg}_foot_link").id for leg in LEGS], m.geom("floor").id
    state = dict(label="standing", mood="")
    shot = recorder(m, video, state) if video else None
    results = {}

    def run(targets, name=None):
        """Follow a list of joint targets, one every DT. Returns what was measured if this is a clip."""
        tau, tilt, slip, clash, start_feet, k0 = [], 0.0, 0.0, 0, None, r.at_limit
        for j, q in enumerate(targets):
            for s in range(sub):
                r.leg_target = targets[j - 1] + (q - targets[j - 1]) * (s + 1) / sub if j else q
                r.step()
                if shot is not None:
                    shot(d)
            if name:
                down = z["down"][list(z["names"]).index(name)][min(j, len(targets) - 1)]
                pos = np.array([d.geom_xpos[g][:2].copy() for g in feet])
                start_feet = pos if start_feet is None else start_feet
                slip = max(slip, float((np.linalg.norm(pos - start_feet, axis=1) * (down > 0)).max()))
                tau.append(r.tau.copy())
                clash += sum(1 for c in d.contact[:d.ncon] if floor not in (c.geom1, c.geom2) and c.dist < -0.0005
                             and m.body_rootid[m.geom_bodyid[c.geom1]] == m.body_rootid[m.geom_bodyid[c.geom2]])
            if r.tilt_deg() > 60.0 or r.pos[2] < 0.12:
                return dict(fell=True, at_s=round(j * DT, 2))
        if not name:
            return None
        tau = np.array(tau).reshape(len(tau), 4, 3)
        rms = np.sqrt((tau ** 2).mean(0)).max(0)
        return dict(fell=False, planted_feet_slip_mm=round(1000 * slip, 1), robot_on_robot_contacts=int(clash),
                    share_of_time_a_motor_is_at_its_limit=round((r.at_limit - k0) / (len(targets) * sub), 4),
                    rms_over_continuous={n: round(float(rms[i] / cont[i]), 2) for i, n in enumerate(("abduction", "hip", "knee"))},
                    peak_over_peak={n: round(float(np.abs(tau).max((0, 1))[i] / r.torque_limit[i]), 2) for i, n in enumerate(("abduction", "hip", "knee"))})

    start = np.array(r.leg_target, float)
    run([start + (neutral - start) * smooth(i / 50) for i in range(1, 76)])               # from the standing pose to the one the clips start in
    for i, name in enumerate(z["names"]):
        name = str(name)
        meta = next(c for c in CLIPS if c[0] == name)
        Q = z["q"][i][:int(z["frames"][i])].astype(float)
        state.update(label=meta[4], mood=meta[3])
        res = run(list(Q), name)
        results[name] = res
        print(name, json.dumps(res), flush=True)
        if res.get("fell"):
            break
        state.update(label="standing", mood="")
        run([neutral] * 30)
    if shot is not None:
        shot.close()
    return results


def twin(cm, cg):
    """The full twin on 0.5 m floor tiles."""
    spec = cm.build_spec()
    cm.add_studio(spec)
    spec.add_texture(name="tiles", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.66, 0.68, 0.71], rgb2=[0.60, 0.62, 0.65], width=256, height=256)
    mat = spec.add_material(name="tiles", texrepeat=[1, 1], texuniform=True)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "tiles"
    mat.reflectance = 0.05
    spec.geom("floor").material = "tiles"
    m = cm.compile_model(spec)
    return m, mujoco.MjData(m), None


def recorder(m, path, state, note=(("" if VARIANT else "Earlier layout, front legs mirroring the rear. ") + "Body-language clips played through the motors' position loops on the full model, simulated in real time. No trained policy.",
                                   "Not simulated: the ropes (each drive is an ideal ratio). Nothing is built.")):
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont
    try:
        big, small, tiny = ImageFont.truetype("segoeuib.ttf", 34), ImageFont.truetype("segoeui.ttf", 22), ImageFont.truetype("segoeui.ttf", 16)
    except OSError:
        big = small = tiny = ImageFont.load_default()
    ren, cam, w = mujoco.Renderer(m, 720, 1280), mujoco.MjvCamera(), imageio.get_writer(path, fps=40, quality=8, macro_block_size=None)
    cam.type, cam.distance, cam.azimuth, cam.elevation = mujoco.mjtCamera.mjCAMERA_FREE, 1.75, 122.0, -12.0
    cam.lookat[:] = [0.0, 0.0, 0.27]
    every, count = round(1 / 40 / m.opt.timestep), [0]

    def shot(d):
        count[0] += 1
        if count[0] % every:
            return
        ren.update_scene(d, camera=cam)
        im = Image.fromarray(ren.render()).convert("RGBA")
        over = Image.new("RGBA", im.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(over)
        dr.rounded_rectangle((28, 24, 760, 112), 12, fill=(255, 255, 255, 215))
        dr.text((46, 30), state["label"], fill=(43, 46, 51), font=big)
        dr.text((46, 76), f"t = {d.time:4.1f} s" + (f"    reads as: {state['mood']}" if state["mood"] else ""), fill=(43, 46, 51), font=small)
        dr.rounded_rectangle((28, 644, 56 + max(int(dr.textlength(line, font=tiny)) for line in note), 702), 8, fill=(255, 255, 255, 215))
        for i, line in enumerate(note):
            dr.text((42, 649 + 25 * i), line, fill=(60, 64, 70), font=tiny)
        w.append_data(np.asarray(Image.alpha_composite(im, over).convert("RGB")))

    shot.close = w.close
    return shot


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--play", action="store_true", help="play the saved clips on the full twin")
    ap.add_argument("--video", default=None)
    a = ap.parse_args()
    path = os.path.join(OUT, f"capstan_acts{VARIANT}.json")
    if a.play:
        rep = json.load(open(path, encoding="utf-8"))
        rep["played_on_the_twin"] = dict(how="clip joint angles as the motors' targets, full twin, one continuous simulation; no policy", clips=play(a.video))
        if a.video:
            rep["played_on_the_twin"]["video"] = os.path.basename(a.video)
    else:
        model, meta = make()
        rep = dict(what="body-language clips for the capstan dog (fifth draft" + (", all four knees pointing back" if VARIANT else ", earlier layout with front legs mirroring the rear")
                        + "): body poses solved to joint angles with the feet planted, then checked",
                   limits=dict(joint_speed_rad_s=SPEED_LIMIT, centre_of_mass_inside_mm=1000 * COM_MARGIN),
                   neutral=dict(pose_rad=model.info["walk_pose_rad"], body_height_m=round(model.z0, 4)), clips=meta)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    print("wrote", os.path.relpath(path, ROOT))


if __name__ == "__main__":
    main()
