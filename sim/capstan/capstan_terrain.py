"""The capstan dog's twin on uneven ground: what the terrain policies (Capstan-Terrain-Real*) train on, rebuilt in
MuJoCo with the non-ideal drive and world of capstan_real.py.

  features   rough ground, a ramp up and down, stairs up and down, blocks; each at levels of the training ladder
             (train/capstan/capstan_env_cfg.py, CAPSTAN_TERRAINS: level L is 0.36 x d slope, 0.02 + 0.15 d m steps,
             0.02 + 0.08 d m blocks, with d = (L + 0.5) / 10; rough ground is 1 to 6 cm at every level)
  course     one walk through all of them at one level, for the video
  driving    forward at a commanded speed; the turn command steers back to the centre line (a point 1 m ahead), as a
             person with a stick would. The policy is blind: it is given no reading of the ground.

  python sim/capstan/capstan_terrain.py --policy sim/policies/kbr_trote2_1r_policy.pt [--history 5] [--worlds typical,worn]
         [--levels 1,3,5,7,9] [--video docs/chase-dog/capstan_terrain_<name>.mp4 --course-level 5]

All of it is simulation and every drive figure is an estimate: nothing is built. Not simulated: the ropes as ropes
(each drive is a ratio with slack, stretch and friction), soft or loose ground, wet steps.
"""
import argparse
import json
import math
import os
import sys

import mujoco
import numpy as np

import capstan_policy as cp
import capstan_real as cr
import capstan_model as KM
from capstan_gait import cm, ct

WIDTH, RUN_IN, RUN_OUT = 2.4, 1.2, 1.5
TREAD, STEPS, CELL = 0.30, 5, 0.45
CONCRETE = (0.74, 0.75, 0.77)


def sizes(level):
    d = (level + 0.5) / 10.0
    return dict(slope=0.36 * d, step=0.02 + 0.15 * d, block=0.02 + 0.08 * d)


class Course:
    """Pieces laid one after another along +x on the studio floor. profile: (x0, x1, z0, z1) of the ground's height."""

    def __init__(self, spec, seed=0):
        self.spec, self.x, self.z, self.n = spec, 0.0, 0.0, 0
        self.profile, self.labels, self.rng = [], [], np.random.default_rng(seed)
        mat = spec.add_material(name="concrete", rgba=list(CONCRETE) + [1])
        mat.reflectance, mat.specular, mat.shininess = 0.03, 0.05, 0.05

    def _geom(self, **kw):
        self.n += 1
        g = self.spec.worldbody.add_geom(name=f"t_{self.n}", material="concrete", contype=cm.C_GEN | cm.C_HULL, conaffinity=cm.C_GEN | cm.C_HULL, **kw)
        g.friction = [1.0, 0.02, 0.001]
        g.solref, g.solimp = cm.GROUND_SOLREF, cm.GROUND_SOLIMP
        return g

    def _box(self, x0, x1, top, y0=-WIDTH / 2, y1=WIDTH / 2, bottom=-0.2):
        self._geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[(x1 - x0) / 2, (y1 - y0) / 2, (top - bottom) / 2], pos=[(x0 + x1) / 2, (y0 + y1) / 2, (top + bottom) / 2])

    def _seg(self, length, z1, label):
        self.profile.append((self.x, self.x + length, self.z, z1))
        self.labels.append((self.x, label))
        self.x, self.z = self.x + length, z1

    def flat(self, length, label="level ground"):
        if self.z > 1e-6:
            self._box(self.x, self.x + length, self.z)
        self._seg(length, self.z, label)

    def ramp(self, run, slope):
        """slope = rise over run, positive up. A solid wedge down to the floor."""
        rise = slope * run
        a = math.atan2(rise, run)
        x0, x1, z0, z1, hw = self.x, self.x + run, self.z, self.z + rise, WIDTH / 2
        verts = [v for x, z in ((x0, -0.2), (x1, -0.2), (x0, z0), (x1, z1)) for y in (-hw, hw) for v in (x, y, z)]
        self.n += 1
        self.spec.add_mesh(name=f"w_{self.n}", uservert=verts)
        g = self.spec.worldbody.add_geom(name=f"t_{self.n}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"w_{self.n}", material="concrete",
                                         contype=cm.C_GEN | cm.C_HULL, conaffinity=cm.C_GEN | cm.C_HULL)
        g.friction = [1.0, 0.02, 0.001]
        g.solref, g.solimp = cm.GROUND_SOLREF, cm.GROUND_SOLIMP
        self._seg(run, self.z + rise, f"{'up' if slope > 0 else 'down'} a {abs(math.degrees(a)):.0f}° slope")

    def stairs(self, h, up=True):
        for i in range(STEPS):
            top = self.z + (i + 1) * h if up else self.z - (i + 1) * h
            if top > 1e-6:
                self._box(self.x + i * TREAD, self.x + (i + 1) * TREAD, top)
            self.profile.append((self.x + i * TREAD, self.x + (i + 1) * TREAD, top, top))
        self.labels.append((self.x, f"{'up' if up else 'down'} {STEPS} steps of {1000 * h:.0f} mm"))
        self.x, self.z = self.x + STEPS * TREAD, max(0.0, self.z + (STEPS * h if up else -STEPS * h))

    def rough(self, length):
        """Heights of 1 to 6 cm in 1 cm steps on a 0.1 m grid, as the training set's random ground."""
        nx, ny = round(length / 0.1) + 1, round(WIDTH / 0.1) + 1
        data = self.rng.integers(1, 7, size=(ny, nx)).astype(float) * 0.01
        self.n += 1
        self.spec.add_hfield(name=f"h_{self.n}", nrow=ny, ncol=nx, size=[length / 2, WIDTH / 2, 0.05, 0.05], userdata=list(data.flatten()))
        g = self.spec.worldbody.add_geom(name=f"t_{self.n}", type=mujoco.mjtGeom.mjGEOM_HFIELD, hfieldname=f"h_{self.n}", material="concrete",
                                         pos=[self.x + length / 2, 0.0, self.z + 0.01], contype=cm.C_GEN | cm.C_HULL, conaffinity=cm.C_GEN | cm.C_HULL)
        g.friction = [1.0, 0.02, 0.001]
        g.solref, g.solimp = cm.GROUND_SOLREF, cm.GROUND_SOLIMP
        z = self.z
        self._seg(length, self.z + 0.035, "rough ground, 1 to 6 cm")
        self.profile[-1] = (self.profile[-1][0], self.profile[-1][1], z + 0.035, z + 0.035)
        self.z = z

    def blocks(self, cells, h):
        """Blocks 0.45 m square, each top somewhere in a band 2 h tall: neighbours differ by up to 2 h, as in training."""
        ny = math.ceil(WIDTH / CELL)
        for i in range(cells):
            for j in range(ny):
                y0 = -WIDTH / 2 + j * CELL
                self._box(self.x + i * CELL, self.x + (i + 1) * CELL, self.z + h + float(self.rng.uniform(-h, h)), y0=y0, y1=min(y0 + CELL, WIDTH / 2))
        z = self.z
        self._seg(cells * CELL, self.z + h, f"blocks, up to {2000 * h:.0f} mm between neighbours")
        self.profile[-1] = (self.profile[-1][0], self.profile[-1][1], z + h, z + h)
        self.z = z

    def ground(self, x):
        for x0, x1, z0, z1 in self.profile:
            if x0 <= x < x1:
                return z0 + (z1 - z0) * (x - x0) / max(1e-9, x1 - x0)
        return 0.0 if x < 0 or not self.profile else self.profile[-1][3] if x >= self.profile[-1][1] else 0.0

    def label(self, x):
        out = "level ground"
        for x0, name in self.labels:
            if x >= x0 - 0.15:
                out = name
        return out


def lay(course, feature, level):
    s = sizes(level)
    course.flat(RUN_IN)
    if feature in ("rough", "course"):
        course.rough(3.0)
        course.flat(0.8)
    if feature in ("slope", "course"):
        course.ramp(2.5, s["slope"])
        course.flat(1.2, "level, on top")
        course.ramp(2.5, -s["slope"])
        course.flat(0.8)
    if feature in ("stairs", "course"):
        course.stairs(s["step"], up=True)
        course.flat(1.5, "level, on top")
        course.stairs(s["step"], up=False)
        course.flat(0.8)
    if feature in ("blocks", "course"):
        course.blocks(6, s["block"])
    course.flat(RUN_OUT)
    return course


def scene():
    """The twin on the studio floor, tiled in 0.5 m squares so the ground is seen going by; contact is unchanged."""
    spec = cm.build_spec()
    cm.add_studio(spec)
    spec.add_texture(name="tiles", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                     rgb1=[0.66, 0.68, 0.71], rgb2=[0.60, 0.62, 0.65], width=256, height=256)
    mat = spec.add_material(name="tiles", texrepeat=[1, 1], texuniform=True)
    mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "tiles"
    mat.reflectance = 0.05
    spec.geom("floor").material = "tiles"
    return spec


def recorder(m, path, notes, azimuth=108.0, distance=2.5, elevation=-13.0, ahead=0.25):
    import imageio.v2 as imageio
    from PIL import Image, ImageDraw, ImageFont
    try:
        big, small, tiny = ImageFont.truetype("segoeuib.ttf", 34), ImageFont.truetype("segoeui.ttf", 22), ImageFont.truetype("segoeui.ttf", 16)
    except OSError:
        big = small = tiny = ImageFont.load_default()
    ren, cam, wr = mujoco.Renderer(m, 720, 1280), mujoco.MjvCamera(), imageio.get_writer(path, fps=40, quality=8, macro_block_size=None)
    cam.type, cam.distance, cam.azimuth, cam.elevation = mujoco.mjtCamera.mjCAMERA_FREE, distance, azimuth, elevation
    every, count, look = round(1 / 40 / m.opt.timestep), [0], [None]

    def shot(d, pos, label, line, view=None):
        """view: (azimuth, elevation, distance) to move the camera to, slowly, e.g. to keep a railing out of the way."""
        count[0] += 1
        if count[0] % every:
            return
        if view is not None:
            cam.azimuth += 0.04 * (view[0] - cam.azimuth)
            cam.elevation += 0.04 * (view[1] - cam.elevation)
            cam.distance += 0.04 * (view[2] - cam.distance)
        target = np.array([pos[0] + ahead, pos[1] if ahead != 0.25 else 0.0, pos[2] - 0.12])
        look[0] = target if look[0] is None else look[0] + 0.12 * (target - look[0])     # the camera follows the body smoothly
        cam.lookat[:] = look[0]
        ren.update_scene(d, camera=cam)
        im = Image.fromarray(ren.render()).convert("RGBA")
        over = Image.new("RGBA", im.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(over)
        dr.rounded_rectangle((28, 24, max(820, 64 + int(dr.textlength(line, font=small))), 112), 12, fill=(255, 255, 255, 215))
        dr.text((46, 30), label, fill=(43, 46, 51), font=big)
        dr.text((46, 76), line, fill=(43, 46, 51), font=small)
        dr.rounded_rectangle((28, 644, 56 + max(int(dr.textlength(n, font=tiny)) for n in notes), 702), 8, fill=(255, 255, 255, 215))
        for i, n in enumerate(notes):
            dr.text((42, 649 + 25 * i), n, fill=(60, 64, 70), font=tiny)
        wr.append_data(np.asarray(Image.alpha_composite(im, over).convert("RGB")))

    shot.close = wr.close
    return shot


def walk(policy, w, feature, level, speed=0.4, history=0, video=None, seed=0):
    """One walk over one feature (or the whole course). Returns whether it got across and what it cost."""
    spec = scene()
    course = lay(Course(spec, seed), feature, level)
    m = cm.compile_model(spec)
    cr.apply(m, w)
    for g in range(m.ngeom):
        if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("t_"):
            m.geom_friction[g, 0] = w["mu"]
    d = mujoco.MjData(m)
    r = cr.RealRobot(m, d, policy, w, history, False)
    r.reset()
    r.policy_on = True
    dt, end = m.opt.timestep, course.x - 0.5
    limit = 3.0 + 2.5 * end / speed                                    # more than twice the time the command asks for
    feet = {m.geom(f"{leg}_foot_link").id for leg in cm.LEGS}
    root = m.body("base_link").id
    cont, loss = np.array([cp.CONTINUOUS_MOTOR_NM * KM.RATIO[k] * cp.EFFICIENCY for k in ("collar", "hip", "knee")]), cp.drive_loss()
    shot = recorder(m, video, ("Blind policy trained on uneven ground in Isaac Lab + Newton on Rutgers Amarel, replayed in MuJoCo on the full model, in real time.",
                               f"Simulated: {1000 * w['delay_s']:.0f} ms latency, rope slack and stretch, drive friction, sensor noise, friction {w['mu']:.1f}, air. All estimates: nothing is built.")) if video else None
    tau, tilt, limit0, scrape, drawn, fell, top = [], 0.0, r.at_limit, 0, 0.0, None, 0.0
    k = 0
    while d.time < limit and r.pos[0] < end:
        x, y = float(r.pos[0]), float(r.pos[1])
        steer = ct.wrap(math.atan2(-y, 1.0) - r.yaw)
        r.cmd[:] = (speed, 0.0, float(np.clip(1.0 * steer, -0.8, 0.8)))
        r.step()
        k += 1
        tau.append(r.tau.copy())
        p = r.tau * (r.A @ d.qvel[r.ix.leg_v]) + loss * r.tau ** 2
        drawn += float(np.maximum(p, 0.0).sum()) * dt
        tilt, top = max(tilt, r.tilt_deg()), max(top, float(r.pos[2]))
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if (b1 == 0) != (b2 == 0):                                 # the robot against the ground
                g = c.geom2 if b1 == 0 else c.geom1
                if g not in feet and m.body_rootid[m.geom_bodyid[g]] == m.body_rootid[root]:
                    scrape += 1
                    break
        if shot is not None:
            shot(d, r.pos, course.label(x), f"t = {d.time:4.1f} s    commanded {speed:.1f} m/s    level {level} of 9")
        if r.tilt_deg() > 60.0 or r.pos[2] - course.ground(x) < 0.15 or abs(y) > WIDTH / 2 - 0.15:
            fell = "left the course sideways" if abs(y) > WIDTH / 2 - 0.15 else "fell"
            break
    if shot is not None:
        shot.close()
    T, x = float(d.time), float(r.pos[0])
    tau = np.array(tau).reshape(-1, 4, 3)
    rms = np.sqrt((tau ** 2).mean(0)).max(0) / cont
    out = dict(got_across=bool(fell is None and x >= end), ended=fell or ("got across" if x >= end else "ran out of time"), where=course.label(x), reached_m=round(x, 2), of_m=round(end, 2),
               time_s=round(T, 1), speed_m_s=round(x / T, 3), largest_tilt_deg=round(tilt, 1),
               share_of_time_a_motor_is_at_its_limit=round((r.at_limit - limit0) / max(1, k), 4),
               share_of_time_something_other_than_a_foot_touches_the_ground=round(scrape / max(1, k), 4),
               rms_over_continuous={n: round(float(rms[i]), 2) for i, n in enumerate(("abduction", "hip", "knee"))},
               drawn_from_the_bus_W=round(drawn / T, 1), cost_of_transport=round(drawn / (cm.robot_mass(m) * 9.81 * max(x, 0.1)), 2))
    return out


FEATURES = ("rough", "slope", "stairs", "blocks")


def _one(job):
    policy, world, feature, level, speed, history = job
    return world, feature, level, walk(policy, cr.world(world), feature, level, speed, history)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--history", type=int, default=0)
    ap.add_argument("--worlds", default="typical,worn")
    ap.add_argument("--levels", default="1,3,5,7,9")
    ap.add_argument("--speed", type=float, default=0.4)
    ap.add_argument("--video", default=None, help="record the course through every feature")
    ap.add_argument("--course-level", type=int, default=5)
    ap.add_argument("--video-world", default="typical")
    ap.add_argument("--out", default=None)
    ap.add_argument("--jobs", type=int, default=6, help="walks run at once")
    a = ap.parse_args()
    tag = os.path.basename(a.policy).replace("_policy.pt", "")
    out = a.out or os.path.join(cp.OUT, f"capstan_terrain_{tag}.json")
    levels = [int(v) for v in a.levels.split(",") if v != ""]
    rep = dict(robot="capstan dog, fifth draft (21:1 hip and knee), knees " + ("all back" if KM.KNEES_BACK else "mirrored"), policy=os.path.basename(a.policy),
               note="blind policy trained on uneven ground in Isaac Lab 3 + Newton, replayed on the MuJoCo twin with a non-ideal drive and world; every drive figure is an "
                    "estimate; nothing built or measured. Level L of the training ladder: " + "; ".join(f"L{v}: slope {math.degrees(math.atan(sizes(v)['slope'])):.0f} deg, "
                    f"steps {1000 * sizes(v)['step']:.0f} mm, blocks to {2000 * sizes(v)['block']:.0f} mm apart" for v in levels),
               commanded_speed_m_s=a.speed, worlds={})
    from concurrent.futures import ProcessPoolExecutor
    names = [n for n in a.worlds.split(",") if n]
    jobs = [(a.policy, n, f, lv, a.speed, a.history) for n in names for f, lvs in [("flat", [0])] + [(f, levels if f != "rough" else [5]) for f in FEATURES] for lv in lvs]
    with ProcessPoolExecutor(max_workers=max(1, a.jobs)) as pool:
        done = {(n, f, lv): r for n, f, lv, r in pool.map(_one, jobs)}
    for name in names:
        entry = dict(world=cr.describe(cr.world(name)), flat=done[(name, "flat", 0)], features={})
        print(f"{name}: flat {entry['flat']['ended']}, {entry['flat']['speed_m_s']} m/s, {entry['flat']['drawn_from_the_bus_W']} W", flush=True)
        for f in FEATURES:
            entry["features"][f] = {}
            for lv in (levels if f != "rough" else [5]):
                r = done[(name, f, lv)]
                entry["features"][f][f"level_{lv}"] = r
                print(f"{name}: {f:7s} L{lv}: {r['ended']:24s} {r['reached_m']:5.2f} of {r['of_m']:5.2f} m, {r['speed_m_s']:.2f} m/s, tilt {r['largest_tilt_deg']:4.1f}, "
                      f"limit {100 * r['share_of_time_a_motor_is_at_its_limit']:4.1f} %, scrape {100 * r['share_of_time_something_other_than_a_foot_touches_the_ground']:4.1f} %, "
                      f"a/h/k {r['rms_over_continuous']['abduction']}/{r['rms_over_continuous']['hip']}/{r['rms_over_continuous']['knee']}, {r['drawn_from_the_bus_W']} W", flush=True)
            got = [lv for lv in (levels if f != "rough" else [5]) if entry["features"][f][f"level_{lv}"]["got_across"]]
            entry["features"][f]["highest_level_crossed"] = max(got) if got else None
        rep["worlds"][name] = entry
    if a.video:
        w = cr.world(a.video_world)
        rep["video"] = dict(file=os.path.basename(a.video), world=w["name"], level=a.course_level, **walk(a.policy, w, "course", a.course_level, a.speed, a.history, video=a.video))
        print("course:", rep["video"]["ended"], rep["video"]["reached_m"], "of", rep["video"]["of_m"], "m")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    print("wrote", out)


if __name__ == "__main__":
    main()
