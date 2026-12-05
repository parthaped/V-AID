"""A yard and a staircase for the capstan dog's twin: a place to walk, not a test rig.

From the gate the dog crosses, in this order along +x:
  paved path     pavers 20 mm proud of the ground
  gravel         1 to 5 cm stones on a 0.1 m grid (the training set's rough ground)
  lawn           soft bumps up to 5 cm, about a metre apart
  garden steps   3 steps of 100 mm rise and 400 mm going, up to a terrace 0.30 m above the yard
  terrace        level paving in front of the house
  porch stairs   4 steps of 170 mm rise and 300 mm going (a house stair), up to the porch 0.98 m above the yard
  ramp           beside the stairs, terrace to porch at 14 degrees (0.68 m in 2.8 m)
  porch          level, the door at the back
The rises are arguments (--rise, --garden-rise), so the same yard can be built with the steps a policy can take.
Fence, rails, door, windows and the tree are there to be looked at: nothing touches them. Everything walked on
collides, with the floor's contact settings and the world's friction (capstan_real.py).

  python sim/capstan/capstan_yard.py --preview docs/chase-dog/capstan_yard.png
  python sim/capstan/capstan_yard.py --policy sim/policies/<name>_policy.pt [--history 5] [--route stairs|ramp|round]
         [--world typical] [--video docs/chase-dog/capstan_yard_<name>.mp4]

Routes: stairs (straight up both flights to the door), ramp (up the ramp instead of the porch stairs), round (up the
ramp, across the porch, down the porch stairs and the garden steps, back to the lawn). The dog is steered to each
waypoint by the turn command; the policy is blind. All of it is simulation: nothing is built. Not simulated: soft
ground (the lawn and gravel are rigid shapes), wet surfaces, wind.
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

LAWN, PAVER, GRAVEL, STONE = (0.55, 0.62, 0.50), (0.70, 0.70, 0.69), (0.60, 0.59, 0.57), (0.79, 0.79, 0.78)
WALL, TRIM, WOOD, LEAF = (0.87, 0.88, 0.89), (0.17, 0.18, 0.20), (0.74, 0.72, 0.68), (0.42, 0.52, 0.40)
HALF = 0.8                       # half the width of both stairs
PATH, STONES, GRASS = (0.8, 4.0), (4.0, 6.5), (6.5, 10.0)
GARDEN_X, GARDEN_STEPS, GARDEN_GOING = 10.0, 3, 0.40
PORCH_STEPS, PORCH_GOING = 4, 0.30
RAMP_Y = (1.3, 2.5)
YARD_Y, FENCE_Y, WALL_X_PAST_PORCH = 2.5, 3.2, 2.2


class Yard:
    def __init__(self, spec, rise=0.17, garden_rise=0.10, seed=3):
        self.spec, self.n, self.rng = spec, 0, np.random.default_rng(seed)
        self.rise, self.garden_rise = rise, garden_rise
        self.terrace_x = GARDEN_X + GARDEN_STEPS * GARDEN_GOING
        self.terrace_z = GARDEN_STEPS * garden_rise
        self.stairs_x = self.terrace_x + 3.0
        self.porch_x = self.stairs_x + PORCH_STEPS * PORCH_GOING
        self.porch_z = self.terrace_z + PORCH_STEPS * rise
        self.wall_x = self.porch_x + WALL_X_PAST_PORCH
        self.ramp_x = self.porch_x - 2.8
        for name, rgb in (("lawn", LAWN), ("paver", PAVER), ("gravel", GRAVEL), ("stone", STONE), ("wall", WALL), ("trim", TRIM), ("wood", WOOD), ("leaf", LEAF)):
            mat = spec.add_material(name=name, rgba=list(rgb) + [1])
            mat.reflectance, mat.specular, mat.shininess = 0.0, 0.04, 0.05
        spec.add_texture(name="pavers", type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                         rgb1=[c + 0.02 for c in PAVER], rgb2=[c - 0.03 for c in PAVER], width=128, height=128)
        mat = spec.add_material(name="pavers", texrepeat=[2.5, 2.5], texuniform=True)        # 0.4 m slabs
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "pavers"
        mat.reflectance = 0.0
        spec.geom("floor").material = "lawn"
        self._build()

    # ---- pieces ----
    def _walk(self, g):
        g.contype = g.conaffinity = cm.C_GEN | cm.C_HULL
        g.friction = [1.0, 0.02, 0.001]
        g.solref, g.solimp = cm.GROUND_SOLREF, cm.GROUND_SOLIMP

    def box(self, x, y, z, material, walk=True):
        """x, y, z: (low, high) each."""
        self.n += 1
        g = self.spec.worldbody.add_geom(name=f"{'t' if walk else 'v'}_{self.n}", type=mujoco.mjtGeom.mjGEOM_BOX, material=material,
                                         size=[(x[1] - x[0]) / 2, (y[1] - y[0]) / 2, (z[1] - z[0]) / 2], pos=[sum(x) / 2, sum(y) / 2, sum(z) / 2])
        if walk:
            self._walk(g)
        else:
            g.contype = g.conaffinity = 0
        return g

    def field(self, x, y, heights, material):
        """A height field over x, y (low, high); heights in metres above the yard, rows along y."""
        lo, hi = float(heights.min()), float(heights.max())
        self.n += 1
        self.spec.add_hfield(name=f"h_{self.n}", nrow=heights.shape[0], ncol=heights.shape[1], size=[(x[1] - x[0]) / 2, (y[1] - y[0]) / 2, hi - lo, 0.05],
                             userdata=list(((heights - lo) / (hi - lo)).flatten()))
        g = self.spec.worldbody.add_geom(name=f"t_{self.n}", type=mujoco.mjtGeom.mjGEOM_HFIELD, hfieldname=f"h_{self.n}", material=material, pos=[sum(x) / 2, sum(y) / 2, lo])
        self._walk(g)

    def wedge(self, x, y, z0, z1, material):
        self.n += 1
        verts = [v for xx, zz in ((x[0], -0.2), (x[1], -0.2), (x[0], z0), (x[1], z1)) for yy in y for v in (xx, yy, zz)]
        self.spec.add_mesh(name=f"w_{self.n}", uservert=verts)
        g = self.spec.worldbody.add_geom(name=f"t_{self.n}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"w_{self.n}", material=material)
        self._walk(g)

    def rail(self, a, b, r=0.02):
        self.n += 1
        g = self.spec.worldbody.add_geom(name=f"v_{self.n}", type=mujoco.mjtGeom.mjGEOM_CAPSULE, material="trim", size=[r, 0, 0], fromto=list(a) + list(b))
        g.contype = g.conaffinity = 0

    def _build(self):
        rng, tz, pz = self.rng, self.terrace_z, self.porch_z
        # the path, the gravel and the lawn
        self.box(PATH, (-0.6, 0.6), (-0.2, 0.02), "pavers")
        nx, ny = round((STONES[1] - STONES[0]) / 0.1) + 1, round(2.4 / 0.1) + 1
        stones = rng.integers(1, 6, size=(ny, nx)).astype(float) * 0.01
        self.field(STONES, (-1.2, 1.2), stones, "gravel")
        nx, ny = round((GRASS[1] - GRASS[0]) / 0.1) + 1, round(2 * YARD_Y / 0.1) + 1
        coarse = rng.uniform(0.0, 0.05, size=(ny // 5 + 2, nx // 5 + 2))               # a bump about every 0.5 m, smoothed below
        yy, xx = np.meshgrid(np.linspace(0, coarse.shape[0] - 1.001, ny), np.linspace(0, coarse.shape[1] - 1.001, nx), indexing="ij")
        i, j, fy, fx = yy.astype(int), xx.astype(int), yy % 1, xx % 1
        fy, fx = fy * fy * (3 - 2 * fy), fx * fx * (3 - 2 * fx)
        bumps = (coarse[i, j] * (1 - fy) * (1 - fx) + coarse[i + 1, j] * fy * (1 - fx) + coarse[i, j + 1] * (1 - fy) * fx + coarse[i + 1, j + 1] * fy * fx)
        edge = np.minimum(1.0, np.minimum(np.arange(nx), np.arange(nx)[::-1]) / 4.0)[None, :] * np.minimum(1.0, np.minimum(np.arange(ny), np.arange(ny)[::-1]) / 4.0)[:, None]
        self.field(GRASS, (-YARD_Y, YARD_Y), bumps * edge, "lawn")                     # the lawn meets the ground with no lip
        # the garden steps and the terrace
        for k in range(GARDEN_STEPS):
            self.box((GARDEN_X + k * GARDEN_GOING, GARDEN_X + (k + 1) * GARDEN_GOING), (-HALF, HALF), (-0.2, (k + 1) * self.garden_rise), "stone")
        self.box((self.terrace_x, self.porch_x), (-YARD_Y, YARD_Y), (-0.2, tz), "pavers")
        # the porch stairs, the ramp and the porch
        for k in range(PORCH_STEPS):
            self.box((self.stairs_x + k * PORCH_GOING, self.stairs_x + (k + 1) * PORCH_GOING), (-HALF, HALF), (tz, tz + (k + 1) * self.rise), "stone")
        self.wedge((self.ramp_x, self.porch_x), RAMP_Y, tz, pz, "stone")
        self.box((self.porch_x, self.wall_x), (-YARD_Y, YARD_Y), (-0.2, pz), "pavers")
        # the house: wall, door, two windows
        top = pz + 2.9
        self.box((self.wall_x, self.wall_x + 0.3), (-FENCE_Y, FENCE_Y), (-0.2, top), "wall")
        self.box((self.wall_x - 0.02, self.wall_x), (-0.45, 0.45), (pz, pz + 2.05), "trim", walk=False)
        for y0 in (-2.2, 1.3):
            self.box((self.wall_x - 0.02, self.wall_x), (y0, y0 + 0.9), (pz + 0.95, pz + 2.05), "trim", walk=False)
        # rails on the porch stairs, a kerb on the ramp's open side
        for side in (-1, 1):
            y = side * (HALF + 0.05)
            foot, head = (self.stairs_x, y, tz), (self.porch_x, y, pz)
            for p in (foot, head):
                self.rail(p, (p[0], p[1], p[2] + 0.85))
            self.rail((foot[0], y, tz + 0.85), (head[0], y, pz + 0.85))
        self.box((self.ramp_x, self.porch_x), (RAMP_Y[1], RAMP_Y[1] + 0.05), (tz, pz + 0.10), "stone", walk=False)
        # the fence along both sides, and a tree
        for y in (-FENCE_Y, FENCE_Y):
            for x in np.arange(-1.5, self.wall_x, 1.5):
                self.box((x - 0.035, x + 0.035), (y - 0.035, y + 0.035), (0.0, 0.95), "wood", walk=False)
            for z in (0.35, 0.80):
                self.box((-1.5, self.wall_x), (y - 0.015, y + 0.015), (z - 0.045, z + 0.045), "wood", walk=False)
        self.n += 1
        g = self.spec.worldbody.add_geom(name=f"v_{self.n}", type=mujoco.mjtGeom.mjGEOM_CYLINDER, material="wood", size=[0.11, 1.0, 0], pos=[5.2, 2.55, 1.0])
        g.contype = g.conaffinity = 0
        self.n += 1
        g = self.spec.worldbody.add_geom(name=f"v_{self.n}", type=mujoco.mjtGeom.mjGEOM_ELLIPSOID, material="leaf", size=[1.0, 1.0, 0.8], pos=[5.2, 2.55, 2.5])
        g.contype = g.conaffinity = 0

    # ---- where things are ----
    def ground(self, x, y):
        if x >= self.porch_x:
            return self.porch_z
        if self.ramp_x <= x and RAMP_Y[0] <= y <= RAMP_Y[1]:
            return self.terrace_z + (self.porch_z - self.terrace_z) * (x - self.ramp_x) / (self.porch_x - self.ramp_x)
        if x >= self.stairs_x and abs(y) <= HALF:
            return self.terrace_z + (int((x - self.stairs_x) / PORCH_GOING) + 1) * self.rise
        if x >= self.terrace_x:
            return self.terrace_z
        if x >= GARDEN_X and abs(y) <= HALF:
            return (int((x - GARDEN_X) / GARDEN_GOING) + 1) * self.garden_rise
        return 0.03 if STONES[0] <= x < STONES[1] else 0.02

    def label(self, x, y):
        if x >= self.porch_x:
            return "on the porch"
        if x >= self.ramp_x - 0.2 and RAMP_Y[0] <= y <= RAMP_Y[1]:
            return f"the ramp, {math.degrees(math.atan2(self.porch_z - self.terrace_z, self.porch_x - self.ramp_x)):.0f}°"
        if x >= self.stairs_x - 0.35 and abs(y) <= HALF:
            return f"porch stairs, {PORCH_STEPS} steps of {1000 * self.rise:.0f} mm"
        if x >= self.terrace_x:
            return "the terrace"
        if x >= GARDEN_X - 0.35:
            return f"garden steps, {GARDEN_STEPS} steps of {1000 * self.garden_rise:.0f} mm"
        if x >= GRASS[0]:
            return "the lawn, bumps to 5 cm"
        if x >= STONES[0] - 0.3:
            return "gravel, 1 to 5 cm"
        return "the paved path" if x >= PATH[0] - 0.3 else "at the gate"

    def route(self, name):
        door = self.wall_x - 0.9
        ry = sum(RAMP_Y) / 2
        if name == "stairs":
            return [(door, 0.0)]
        up_ramp = [(self.terrace_x + 0.8, 0.0), (self.ramp_x - 0.6, ry), (self.porch_x + 0.7, ry)]
        if name == "ramp":
            return up_ramp + [(door, 0.0)]
        if name == "round":
            return up_ramp + [(self.porch_x + 0.9, 0.0), (self.terrace_x + 1.0, 0.0), (GRASS[0] + 1.0, 0.0)]
        raise ValueError(name)


def scene(rise=0.17, garden_rise=0.10):
    spec = cm.build_spec()
    cm.add_studio(spec)
    spec.visual.headlight.ambient = [0.36, 0.36, 0.36]
    spec.worldbody.add_light(name="afternoon", pos=[0.0, -3.0, 6.0], dir=[0.55, 0.35, -1.0], diffuse=[0.18, 0.18, 0.17], specular=[0.0, 0.0, 0.0],
                             castshadow=False, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)       # the house faces the gate: light it from that side too
    yard = Yard(spec, rise, garden_rise)
    return spec, yard


def preview(path, rise, garden_rise, policy):
    """Three still views with the dog standing at the gate: the whole yard, the walk in, the two staircases."""
    from PIL import Image
    spec, yard = scene(rise, garden_rise)
    m = cm.compile_model(spec)
    d = mujoco.MjData(m)
    w = cr.world("typical")
    cr.apply(m, w)
    r = cr.RealRobot(m, d, policy, w, 0, False)
    r.reset()
    mujoco.mj_forward(m, d)
    ren, cam = mujoco.Renderer(m, 720, 1280), mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    ims = []
    for look, dist, az, el in (([yard.wall_x / 2 - 0.6, 0.0, 0.5], 16.5, 50.0, -25.0), ([1.5, 0.0, 0.25], 3.4, 62.0, -14.0), ([yard.stairs_x - 0.8, 0.3, 0.8], 6.8, 38.0, -15.0)):
        cam.lookat[:] = look
        cam.distance, cam.azimuth, cam.elevation = dist, az, el
        ren.update_scene(d, camera=cam)
        ims.append(Image.fromarray(ren.render()))
    sheet = Image.new("RGB", (1280, 720 * len(ims) + 8 * (len(ims) - 1)), (255, 255, 255))
    for i, im in enumerate(ims):
        sheet.paste(im, (0, i * 728))
    sheet.save(path)
    return dict(file=os.path.basename(path), walked_on=sum(1 for g in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("t_")),
                terrace_m=round(yard.terrace_z, 3), porch_m=round(yard.porch_z, 3), length_m=round(yard.wall_x, 2))


def walk(policy, w, route="stairs", rise=0.17, garden_rise=0.10, speed=0.4, history=0, video=None):
    """Walk a route through the yard. Returns how far it got and what it cost."""
    import capstan_terrain as T
    spec, yard = scene(rise, garden_rise)
    m = cm.compile_model(spec)
    cr.apply(m, w)
    for g in range(m.ngeom):
        if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").startswith("t_"):
            m.geom_friction[g, 0] = w["mu"]
    d = mujoco.MjData(m)
    r = cr.RealRobot(m, d, policy, w, history, False)
    r.reset()
    r.policy_on = True
    points, at = yard.route(route), 0
    dt = m.opt.timestep
    length = sum(math.dist(a, b) for a, b in zip([(0.0, 0.0)] + points[:-1], points))
    limit = 5.0 + 2.5 * length / speed
    feet, root = {m.geom(f"{leg}_foot_link").id for leg in cm.LEGS}, m.body("base_link").id
    cont, loss = np.array([cp.CONTINUOUS_MOTOR_NM * KM.RATIO[k] * cp.EFFICIENCY for k in ("collar", "hip", "knee")]), cp.drive_loss()
    shot = T.recorder(m, video, ("Blind policy trained on uneven ground in Isaac Lab + Newton on Rutgers Amarel, replayed in MuJoCo on the full model, in real time.",
                                 f"Simulated: {1000 * w['delay_s']:.0f} ms latency, rope slack and stretch, drive friction, sensor noise, friction {w['mu']:.1f}, air. "
                                 "Rigid ground. All estimates: nothing is built."),
                      azimuth=68.0, distance=3.2, elevation=-14.0, ahead=0.35) if video else None
    tau, tilt, limit0, scrape, drawn, fell, gone, k, last = [], 0.0, r.at_limit, 0, 0.0, None, 0.0, 0, np.array(r.pos[:2], float)
    while d.time < limit and at < len(points):
        x, y = float(r.pos[0]), float(r.pos[1])
        tx, ty = points[at]
        if math.hypot(tx - x, ty - y) < 0.35:
            at += 1
            continue
        steer = ct.wrap(math.atan2(ty - y, tx - x) - r.yaw)
        r.cmd[:] = (speed * max(0.0, math.cos(steer)) if abs(steer) < 1.0 else 0.0, 0.0, float(np.clip(1.5 * steer, -0.8, 0.8)))
        r.step()
        k += 1
        if k % round(0.5 / dt) == 0:                                    # every half second, so the body's sway is not counted as distance
            gone += float(np.linalg.norm(r.pos[:2] - last))
            last = np.array(r.pos[:2], float)
        tau.append(r.tau.copy())
        drawn += float(np.maximum(r.tau * (r.A @ d.qvel[r.ix.leg_v]) + loss * r.tau ** 2, 0.0).sum()) * dt
        tilt = max(tilt, r.tilt_deg())
        for c in d.contact[:d.ncon]:
            b1, b2 = m.geom_bodyid[c.geom1], m.geom_bodyid[c.geom2]
            if (b1 == 0) != (b2 == 0):
                g = c.geom2 if b1 == 0 else c.geom1
                if g not in feet and m.body_rootid[m.geom_bodyid[g]] == m.body_rootid[root]:
                    scrape += 1
                    break
        if shot is not None:
            by_ramp = x > yard.ramp_x - 1.2 and y > 0.9                 # the stair rail stands between the side camera and the ramp: look from behind
            shot(d, r.pos, yard.label(x, y), f"t = {d.time:4.1f} s    commanded {speed:.1f} m/s    ground {yard.ground(x, y):.2f} m above the gate, body {float(r.pos[2]) - yard.ground(x, y):.2f} m over it",
                 view=(20.0, -24.0, 2.6) if by_ramp else (68.0, -14.0, 3.2))
        if r.tilt_deg() > 60.0 or r.pos[2] - yard.ground(x, y) < 0.15:
            fell = "fell"
            break
    if shot is not None:
        shot.close()
    T_, x, y = float(d.time), float(r.pos[0]), float(r.pos[1])
    tau = np.array(tau).reshape(-1, 4, 3)
    rms = np.sqrt((tau ** 2).mean(0)).max(0) / cont
    done = at >= len(points)
    return dict(route=route, porch_step_mm=round(1000 * rise), garden_step_mm=round(1000 * garden_rise), finished=bool(done and fell is None),
                ended=fell or ("finished" if done else "ran out of time"), where=yard.label(x, y), waypoints=f"{at} of {len(points)}", walked_m=round(gone, 2), of_m=round(length, 2),
                climbed_to_m=round(yard.ground(x, y), 2), time_s=round(T_, 1), speed_m_s=round(gone / T_, 3), largest_tilt_deg=round(tilt, 1),
                share_of_time_a_motor_is_at_its_limit=round((r.at_limit - limit0) / max(1, k), 4),
                share_of_time_something_other_than_a_foot_touches_the_ground=round(scrape / max(1, k), 4),
                rms_over_continuous={n: round(float(rms[i]), 2) for i, n in enumerate(("abduction", "hip", "knee"))},
                drawn_from_the_bus_W=round(drawn / T_, 1), cost_of_transport=round(drawn / (cm.robot_mass(m) * 9.81 * max(gone, 0.1)), 2))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--preview", default=None, help="write three still views of the yard to this PNG")
    ap.add_argument("--policy", default=os.path.join(cp.ROOT if hasattr(cp, "ROOT") else ".", "sim", "policies", "kbr_trote2_1r_policy.pt"))
    ap.add_argument("--history", type=int, default=0)
    ap.add_argument("--route", default="stairs")
    ap.add_argument("--world", default="typical")
    ap.add_argument("--rise", type=float, default=0.17, help="porch stair rise, m")
    ap.add_argument("--garden-rise", type=float, default=0.10, help="garden step rise, m")
    ap.add_argument("--speed", type=float, default=0.4)
    ap.add_argument("--video", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    if a.preview:
        print(json.dumps(preview(a.preview, a.rise, a.garden_rise, a.policy)))
        return
    tag = os.path.basename(a.policy).replace("_policy.pt", "")
    rep = dict(robot="capstan dog, fifth draft (21:1 hip and knee), knees " + ("all back" if KM.KNEES_BACK else "mirrored"), policy=os.path.basename(a.policy),
               note="the yard and staircase of sim/capstan/capstan_yard.py on the MuJoCo twin with a non-ideal drive and world; the policy is blind; rigid ground; "
                    "every drive figure is an estimate; nothing built or measured", world=cr.describe(cr.world(a.world)))
    rep["walk"] = walk(a.policy, cr.world(a.world), a.route, a.rise, a.garden_rise, a.speed, a.history, a.video)
    if a.video:
        rep["video"] = os.path.basename(a.video)
    out = a.out or os.path.join(cp.OUT, f"capstan_yard_{tag}_{a.route}_{a.world}.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    print(json.dumps(rep["walk"], indent=1))
    print("wrote", out)


if __name__ == "__main__":
    main()
