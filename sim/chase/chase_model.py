"""CHASE as a MuJoCo model, the digital twin of the robot as drawn: the PLA body from cad/mevius2_pla.py, the legs
and the twelve actuators from cad/chase_dog.py and cad/chase_actuator.py, the SO-101 arm on the cover boss, and every
fitted component on a mount that touches what it is bolted to.

Frames: everything is in MEVIUS2's base_link frame (x forward, y left, z up, origin on the body's bottom sheet,
metres). The joint axes, the joint names and the body names are MEVIUS2's, so a walking policy trained on its model
drives this one. Each leg link's mass, centre of mass and inertia come from the drawn parts
(cad/stl/chase_dog/summary.json) with a 10 percent margin; the body carries the mass budget of
docs/requirements.md section 4.5 with the same margin.

Each leg: the abduction unit lies along x on a cradle on the body's end plate; its flange carries the scapula
bracket; the hip unit's flange bolts to that bracket and its housing rides on the thigh plate; the knee unit rides on
the thigh plate too and turns the shank through a crank and a rod (a parallelogram, 1:1). The crank and the rod are
bodies of their own, tied to the knee joint by two joint equalities.

What is real geometry and what is a stand-in:
  real      PLA body, covers, the MEVIUS2 parts that stay (cad/stl/mevius2_pla), the leg links and the actuators
            as drawn (cad/chase_dog.py), the SO-101 arm (TheRobotStudio's meshes and model, Apache-2.0)
  catalogue OAK-D Lite, Jetson, battery, BMS, safety MCU, converters (boxes at datasheet size)
  proposed  the mounts drawn here (arm adapter plate, camera plate, audio saddle): the CAD has no part for
            them yet, so these are the simplest plates that bolt to faces that exist
  not yet   cables; the bolts between the leg parts; the gripper is the stock SO-101 jaw with pads, not the
            fin-ray hand

    .venv/Scripts/python sim/chase/chase_model.py          # prints the mass table and the mount check
"""
import json
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
ASSETS = os.path.join(HERE, "assets")
MEVIUS_DIR = os.path.join(ROOT, "cad", "mevius2_ref", "repo", "models")

DOG = os.path.join(ASSETS, "dog")                                            # leg meshes, written by cad/chase_dog.py
DOG_SUMMARY = os.path.join(ROOT, "cad", "stl", "chase_dog", "summary.json")
MARGIN = 1.10                      # on every mass line, as in sim/isaaclab3/make_chase_mjcf.py
STRUCTURE = 1.8 + 1.0 + 0.5 + 0.8  # kg: body and covers, electronics and head, wiring, battery (requirements 4.5)
ARMATURE = dict(collar=0.014, hip=0.014, knee=0.031)   # kg m2: the rotor through 8:1 and 12:1
TIMESTEP = 0.0025                  # s; the walking policy runs every 8th step (50 Hz)
LEGS = ["FR", "FL", "BR", "BL"]    # MuJoCo actuator order
LEG_JOINTS = [f"{leg}_{j}_joint" for leg in LEGS for j in ("collar", "hip", "knee")]
ARM_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ARM_PREFIX = "arm_"
STAND = np.array([0.0, 0.7, -1.2] * 4)
# peak torque of the joints the team builds (docs/actuator-sourcing.md): hip-class 15 N.m, knee 25 N.m
TORQUE_LIMIT = np.array([15.0, 15.0, 25.0] * 4)

# stiff contact for the grip pads and what they hold, so a held object does not sink into the pad
GRIP_SOLREF = [0.005, 1.0]
GRIP_SOLIMP = [0.98, 0.995, 0.0005, 0.5, 2.0]
GRIP_TORQUE = 1.0                  # N.m: the gripper servo's torque limit setting (about 30 percent of stall)

# stiff ground contact (time constant two physics steps), so a foot does not sink into the floor on impact
GROUND_SOLREF = [0.005, 1.0]
GROUND_SOLIMP = [0.95, 0.99, 0.001, 0.5, 2.0]

# collision bits: 1 general, 2 arm against the body's top surfaces, 4 MEVIUS2's base hull
C_GEN, C_ARM, C_HULL = 1, 2, 4

# ---- geometry of the printed body that the mounts sit on (probed from the meshes, metres)
BOSS_TOP = 0.1338        # top of the arm boss on the cover
COVER_TOP = 0.1278       # top of the cover around it
BOOM_TOP = 0.1250        # top strip of the front boom
FRONT_X = 0.4030         # front plate of the boom
ARM_BASE_BOTTOM = -0.0024    # lowest point of the SO-101 base below its frame
ARM_BASE_CENTRE_X = 0.0168   # centre of the SO-101 base footprint ahead of its frame

COL = {
    "pla": (0.80, 0.81, 0.83, 1), "pla_cover": (0.72, 0.73, 0.76, 1), "metal": (0.28, 0.30, 0.33, 1),
    "leg": (0.20, 0.21, 0.24, 1), "rubber": (0.05, 0.05, 0.05, 1), "arm": (0.80, 0.0, 0.13, 1),
    "servo": (0.08, 0.08, 0.09, 1), "mount": (0.80, 0.0, 0.13, 1), "pcb": (0.05, 0.30, 0.18, 1),
    "black": (0.06, 0.06, 0.07, 1), "lens": (0.02, 0.02, 0.05, 1), "red": (0.85, 0.05, 0.05, 1),
    "yellow": (0.95, 0.78, 0.10, 1), "pad": (0.10, 0.10, 0.10, 1),
    "jetson": (0.25, 0.55, 0.25, 1), "battery": (0.15, 0.35, 0.75, 1), "board": (0.2, 0.45, 0.6, 1),
    # the legs: printed links, bought metal, the units' housings, their board covers and their output flanges
    "printed": (0.17, 0.18, 0.20, 1), "steel": (0.62, 0.64, 0.67, 1), "aluminium": (0.74, 0.76, 0.78, 1),
    "silicone": (0.05, 0.05, 0.05, 1), "unit_housing": (0.26, 0.27, 0.30, 1), "unit_cover": (0.80, 0.0, 0.13, 1),
    "unit_out": (0.18, 0.55, 0.52, 1), "unit_board": (0.05, 0.30, 0.18, 1), "unit_screws": (0.62, 0.64, 0.67, 1),
}
LINK_BODY = dict(base="base_link", scapula="{leg}_scapula_link", thigh="{leg}_thigh_link", calf="{leg}_calf_link",
                 crank="{leg}_crank_link", rod="{leg}_rod_link")
# solids of a leg that can meet the floor or the arm: MuJoCo collides their convex hulls
LEG_COLLIDES = ("hip_housing", "hip_cover", "knee_housing", "knee_cover", "thigh_plate", "thigh_cover", "calf")
BOX, CYL, SPH, MESH = (mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_CYLINDER,
                       mujoco.mjtGeom.mjGEOM_SPHERE, mujoco.mjtGeom.mjGEOM_MESH)
Q_X = [0.7071068, 0, 0.7071068, 0]   # cylinder axis along x


def _material(spec, name, rgba, specular=0.3, shininess=0.4, reflectance=0.0):
    m = spec.add_material(name=name, rgba=list(rgba))
    m.specular, m.shininess, m.reflectance = specular, shininess, reflectance
    return name


def _vis(body, name, gtype, size, pos, mat, quat=None, group=0):
    """A part that is seen but does not collide and adds no mass (the body's inertia is set explicitly)."""
    g = body.add_geom(name=name, type=gtype, size=list(size), pos=list(pos), material=mat,
                      contype=0, conaffinity=0, group=group, mass=0)
    if quat is not None:
        g.quat = list(quat)
    return g


def _col(body, name, gtype, size, pos, quat=None):
    """Invisible collision shape for the arm to rest against (group 3)."""
    g = body.add_geom(name=name, type=gtype, size=list(size), pos=list(pos), rgba=[0.2, 0.8, 0.2, 0.35],
                      contype=C_ARM, conaffinity=C_ARM, group=3, mass=0)
    if quat is not None:
        g.quat = list(quat)
    return g


# Each fitted part: (name, what it touches, half-sizes or (r, half-h), centre). Used to build and to check.
def fitted_parts():
    arm_plate_z = BOSS_TOP + 0.0025
    cam_plate_x = FRONT_X + 0.002
    cam_x = FRONT_X + 0.004 + 0.00875
    saddle_z = BOOM_TOP + 0.0015
    return {
        # arm adapter: 100 x 116 x 5 plate on the 90 x 90 boss; the SO-101 base sits on it
        "arm_plate": dict(type=BOX, size=(0.050, 0.058, 0.0025), pos=(0.0, 0.0, arm_plate_z), on="cover boss", mat="mount"),
        # camera plate: 96 x 34 x 4 on the boom's front plate, over the old keyhole slot
        "cam_plate": dict(type=BOX, size=(0.002, 0.048, 0.017), pos=(cam_plate_x, 0.0, 0.036), on="boom front plate", mat="mount"),
        "oakd": dict(type=BOX, size=(0.00875, 0.0455, 0.014), pos=(cam_x, 0.0, 0.036), on="cam_plate", mat="black"),
        # audio saddle: 112 x 70 x 3 plate across the boom's top strip
        "audio_saddle": dict(type=BOX, size=(0.056, 0.035, 0.0015), pos=(0.232, 0.0, saddle_z), on="boom top strip", mat="mount"),
        "speaker": dict(type=CYL, size=(0.020, 0.009), pos=(0.200, 0.0, saddle_z + 0.0015 + 0.009), on="audio_saddle", mat="black"),
        "mic_pcb": dict(type=CYL, size=(0.0325, 0.0008), pos=(0.258, 0.0, saddle_z + 0.0015 + 0.006 + 0.0008), on="mic standoffs", mat="pcb"),
        # E-stop in the 22.3 mm hole at the tail of the cover
        "estop_ring": dict(type=CYL, size=(0.019, 0.0015), pos=(-0.120, 0.0, COVER_TOP + 0.0015), on="cover", mat="yellow"),
        "estop_neck": dict(type=CYL, size=(0.011, 0.006), pos=(-0.120, 0.0, COVER_TOP + 0.003 + 0.006), on="estop_ring", mat="black"),
        "estop_cap": dict(type=CYL, size=(0.020, 0.006), pos=(-0.120, 0.0, COVER_TOP + 0.015 + 0.006), on="estop_neck", mat="red"),
    }


INTERNALS = {   # catalogue boxes from cad/mevius2_pla.py (mm there), shown only in the x-ray view (group 4)
    "jetson": ((0.0515, 0.0175, 0.04525), (0.0785, -0.0785, 0.05625), "jetson"),
    "battery": ((0.037, 0.095, 0.023), (-0.084, 0.0, 0.028), "battery"),
    "bms": ((0.030, 0.020, 0.004), (-0.084, 0.0, 0.055), "board"),
    "safety_mcu": ((0.0075, 0.04125, 0.035), (0.005, -0.045, 0.041), "board"),
    "dcdc_12v": ((0.010, 0.025, 0.030), (0.005, 0.040, 0.036), "board"),
    "dcdc_5v": ((0.030, 0.010, 0.025), (0.195, 0.015, 0.031), "board"),
}


def _principal(inertia):
    """Principal moments and the quaternion of their axes, from a full inertia matrix."""
    w, V = np.linalg.eigh(np.asarray(inertia, float))
    if np.linalg.det(V) < 0:
        V[:, 2] *= -1
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, V.flatten())
    return w, q


def _set_inertial(body, mass, com, inertia):
    w, q = _principal(inertia)
    body.explicitinertial = True
    body.mass, body.ipos, body.iquat, body.inertia = float(mass), list(map(float, com)), q.tolist(), w.tolist()


def _combine(lumps):
    """lumps: (mass, centre, inertia about that centre). The same for the whole."""
    m = sum(l[0] for l in lumps)
    com = sum(l[0] * np.asarray(l[1], float) for l in lumps) / m
    inertia = np.zeros((3, 3))
    for mi, ci, ii in lumps:
        r = np.asarray(ci, float) - com
        inertia += np.asarray(ii, float) + mi * ((r @ r) * np.eye(3) - np.outer(r, r))
    return m, com, inertia


def load_dog():
    if not os.path.exists(DOG_SUMMARY):
        sys.exit("run cad/chase_dog.py first: it draws the legs and writes their meshes and masses")
    with open(DOG_SUMMARY, encoding="utf-8") as f:
        return json.load(f)


def _legs(spec, dog):
    """Replace MEVIUS2's leg meshes and inertias with the legs as drawn, and add each knee's crank and rod."""
    for g in [g for g in spec.geoms if g.name != "base_link" and not g.name.endswith("_foot_link")]:
        spec.delete(g)
    kx, kz = (v / 1000.0 for v in dog["layout"]["knee_unit_from_hip_axis"])
    crank_r = dog["layout"]["crank_radius"] / 1000.0
    links = dog["links"]
    base = spec.body("base_link")
    # the body: MEVIUS2's base inertia carries the structure's budget; each leg adds its abduction unit and cradle
    R = np.zeros(9)
    mujoco.mju_quat2Mat(R, np.asarray(base.iquat, float))
    R = R.reshape(3, 3)
    ms = STRUCTURE * MARGIN
    lumps = [(ms, np.asarray(base.ipos, float), R @ np.diag(np.asarray(base.inertia, float)) @ R.T * (ms / float(base.mass)))]
    for leg in LEGS:
        b = links[leg]["base"]
        lumps.append((b["mass_kg"] * MARGIN, b["com_m"], np.asarray(b["inertia_kgm2"]) * MARGIN))
    _set_inertial(base, *_combine(lumps))
    for leg in LEGS:
        thigh = spec.body(f"{leg}_thigh_link")
        crank = thigh.add_body(name=f"{leg}_crank_link", pos=[kx, 0.0, kz])
        crank.add_joint(name=f"{leg}_crank_joint", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0], armature=0.0005, damping=0.02)
        rod = crank.add_body(name=f"{leg}_rod_link", pos=[0.0, 0.0, -crank_r])
        rod.add_joint(name=f"{leg}_rod_joint", type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 1, 0], armature=0.0005, damping=0.02)
        for link in ("scapula", "thigh", "calf", "crank", "rod"):
            l = links[leg][link]
            _set_inertial(spec.body(LINK_BODY[link].format(leg=leg)), l["mass_kg"] * MARGIN, l["com_m"], np.asarray(l["inertia_kgm2"]) * MARGIN)
        # the parallelogram: the crank turns with the knee, the rod stays parallel to the thigh
        for joint, k in ((f"{leg}_crank_joint", 1.0), (f"{leg}_rod_joint", -1.0)):
            e = spec.add_equality(name=joint + "_tie", type=mujoco.mjtEq.mjEQ_JOINT, objtype=mujoco.mjtObj.mjOBJ_JOINT,
                                  name1=joint, name2=f"{leg}_knee_joint")
            e.data[:5] = [0.0, k, 0.0, 0.0, 0.0]
            e.solref = [0.005, 1.0]
        for kind in ("collar", "hip", "knee"):
            spec.joint(f"{leg}_{kind}_joint").armature = ARMATURE[kind]
    # the drawn solids: seen on their link; a few also collide
    seen = set()
    for g in dog["sim_meshes"]["geoms"]:
        mesh = "dog_" + g["mesh"]
        if mesh not in seen:
            spec.add_mesh(name=mesh, file=os.path.join(DOG, g["mesh"] + ".stl"))
            seen.add(mesh)
        body = spec.body(LINK_BODY[g["link"]].format(leg=g["leg"]))
        hits = g["name"] in LEG_COLLIDES
        geom = body.add_geom(name=f"{g['leg']}_{g['name']}", type=MESH, meshname=mesh, material=g["kind"], mass=0,
                             contype=(C_GEN | C_HULL) if hits else 0, conaffinity=(C_GEN | C_HULL) if hits else 0,
                             group=4 if g["kind"] == "unit_board" else 0)
        if hits:
            geom.solref, geom.solimp = GROUND_SOLREF, GROUND_SOLIMP
    # the abduction units beside the boom and at the tail, for the arm to bump into
    for leg in LEGS:
        b = links[leg]["base"]["com_m"]
        _col(base, f"col_abd_{leg}", CYL, (0.060, 0.064), (b[0], b[1], b[2]), Q_X)


def sync_linkage(m, d):
    """Put every crank and rod where its knee angle says (call after setting leg joint angles by hand)."""
    for leg in LEGS:
        q = d.qpos[m.joint(f"{leg}_knee_joint").qposadr[0]]
        d.qpos[m.joint(f"{leg}_crank_joint").qposadr[0]] = q
        d.qpos[m.joint(f"{leg}_rod_joint").qposadr[0]] = -q


def linkage_error(m, d):
    """Largest distance (m) between a rod's far eye and the shank pin it turns on."""
    dog = load_dog()
    kx, kz = (v / 1000.0 for v in dog["layout"]["knee_unit_from_hip_axis"])
    crank_r = dog["layout"]["crank_radius"] / 1000.0
    eye = np.array([-kx, 0.0, -0.300 - kz])                     # knee unit's axis to the knee axis, in the thigh's plane
    worst = 0.0
    for leg in LEGS:
        rod, calf = m.body(f"{leg}_rod_link").id, m.body(f"{leg}_calf_link").id
        a = d.xpos[rod] + d.xmat[rod].reshape(3, 3) @ eye
        b = d.xpos[calf] + d.xmat[calf].reshape(3, 3) @ np.array([0.0, 0.0, -crank_r])
        gap = a - b
        y = d.xmat[calf].reshape(3, 3)[:, 1]                    # the pin's own axis: an offset along it is by design
        gap = gap - (gap @ y) * y
        worst = max(worst, float(np.linalg.norm(gap)))
    return worst


def build_spec(arm=True, pads=True):
    """The robot alone on a plane. Scenes add to spec.worldbody before compiling."""
    spec = mujoco.MjSpec.from_file(os.path.join(MEVIUS_DIR, "meshes", "mevius2_mujoco.xml"))
    spec.meshdir = MEVIUS_DIR
    spec.modelname = "chase"
    spec.option.timestep = TIMESTEP
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.impratio = 10
    for name, rgba in COL.items():
        shiny = name in ("lens", "black", "servo", "metal")
        _material(spec, name, rgba, specular=0.6 if shiny else 0.25, shininess=0.7 if shiny else 0.3,
                  reflectance=0.25 if name == "lens" else 0.0)

    base = spec.body("base_link")
    _legs(spec, load_dog())
    # MEVIUS2's base mesh (metal body, LiDARs) stays as the collision hull only
    for g in spec.geoms:
        if g.name == "base_link":
            g.group, g.contype, g.conaffinity = 3, C_HULL, C_HULL
            g.rgba = [0.5, 0.5, 0.5, 0.3]
        elif g.name.endswith("_foot_link"):     # the silicone ball: this sphere is what touches the floor
            g.material, g.contype, g.conaffinity = "rubber", C_GEN | C_HULL, C_GEN | C_HULL
            g.rgba = list(COL["rubber"])
            g.solref, g.solimp = GROUND_SOLREF, GROUND_SOLIMP
            g.friction = [1.0, 0.02, 0.001]

    # ---- the printed body
    kept = sorted(f for f in os.listdir(ASSETS) if f.startswith("mevius2_kept") and f.endswith(".stl"))
    for fn, mat in [("body_pla.stl", "pla"), ("cover_pla.stl", "pla_cover"), ("battery_cover_pla.stl", "pla_cover")] + [(f, "metal") for f in kept]:
        n = os.path.splitext(fn)[0]
        spec.add_mesh(name=n, file=os.path.join(ASSETS, fn))
        g = base.add_geom(name="vis_" + n, type=MESH, meshname=n, material=mat, contype=0, conaffinity=0, mass=0)

    # ---- fitted parts and their mounts
    for name, p in fitted_parts().items():
        quat = None
        _vis(base, name, p["type"], p["size"], p["pos"], p["mat"], quat)
    cam = fitted_parts()["oakd"]["pos"]
    for i, y in enumerate((-0.0375, 0.0, 0.0375)):          # two stereo lenses 75 mm apart and the colour lens
        _vis(base, f"oakd_lens{i}", CYL, (0.0065 if y else 0.0075, 0.001), (cam[0] + 0.00875 + 0.001, y, cam[2]), "lens", Q_X)
    sz = BOOM_TOP + 0.003
    for i, (dx, dy) in enumerate(((0.024, 0.0), (-0.024, 0.0), (0.0, 0.024), (0.0, -0.024))):   # mic standoffs
        _vis(base, f"mic_standoff{i}", CYL, (0.003, 0.003), (0.258 + dx, dy, sz + 0.003), "metal")
    for i, (dx, dy) in enumerate(((0.028, 0.0), (-0.028, 0.0), (0.0, 0.028), (0.0, -0.028))):   # the four microphones
        _vis(base, f"mic{i}", CYL, (0.002, 0.0006), (0.258 + dx, dy, sz + 0.006 + 0.0016 + 0.0006), "black")
    _vis(base, "speaker_cone", CYL, (0.016, 0.0005), (0.200, 0.0, sz + 0.018 + 0.0005), "metal")
    for name, (size, pos, mat) in INTERNALS.items():
        _vis(base, "int_" + name, BOX, size, pos, mat, group=4)
    # a camera where the OAK-D's colour sensor is (69 deg horizontal, 54.5 deg vertical field of view)
    c = base.add_camera(name="oakd_rgb", pos=[cam[0] + 0.011, 0.0, cam[2]], fovy=54.5)
    c.quat = [0.5, 0.5, -0.5, -0.5]      # looks along +x, image up = +z

    # ---- what the arm can rest on or bump into
    _col(base, "col_cover", BOX, (0.161, 0.145, 0.034), (0.0, 0.0, COVER_TOP - 0.034))
    _col(base, "col_boss", BOX, (0.050, 0.058, 0.0055), (0.0, 0.0, BOSS_TOP - 0.0005))
    _col(base, "col_boom", BOX, (0.1215, 0.058, 0.0625), (0.2815, 0.0, 0.0625))
    _col(base, "col_audio", BOX, (0.056, 0.035, 0.011), (0.232, 0.0, BOOM_TOP + 0.011))
    _col(base, "col_estop", CYL, (0.020, 0.0135), (-0.120, 0.0, COVER_TOP + 0.0135))
    _col(base, "col_oakd", BOX, (0.012, 0.048, 0.017), (FRONT_X + 0.012, 0.0, 0.036))

    # ---- actuators, contact rules
    for j in LEG_JOINTS:
        a = spec.add_actuator(name=j, target=j, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        a.ctrlrange = [-60, 60]
    for leg in LEGS:
        for b1, b2 in (("base_link", f"{leg}_scapula_link"), ("base_link", f"{leg}_thigh_link"),
                       (f"{leg}_scapula_link", f"{leg}_thigh_link"), (f"{leg}_thigh_link", f"{leg}_calf_link")):
            spec.add_exclude(bodyname1=b1, bodyname2=b2)

    # ---- the arm
    if arm:
        arm_spec = mujoco.MjSpec.from_file(os.path.join(ASSETS, "so101", "so101_new_calib.xml"))
        arm_spec.meshdir = os.path.join(ASSETS, "so101")
        for mat in arm_spec.materials:
            dark = "sts3215" in mat.name
            mat.rgba = list(COL["servo"] if dark else COL["arm"])
            mat.specular, mat.shininess = (0.6, 0.7) if dark else (0.25, 0.3)
        for g in arm_spec.geoms:
            if g.classname.name == "collision":
                g.contype, g.conaffinity = C_GEN | C_ARM, C_GEN | C_ARM
        if pads:
            _gripper_pads(arm_spec)
        for act in arm_spec.actuators:
            if act.name == "gripper":
                act.forcerange = [-GRIP_TORQUE, GRIP_TORQUE]
        plate_top = fitted_parts()["arm_plate"]["pos"][2] + 0.0025
        frame = base.add_frame(pos=[-ARM_BASE_CENTRE_X, 0.0, plate_top - ARM_BASE_BOTTOM])
        spec.attach(arm_spec, prefix=ARM_PREFIX, frame=frame)
    return spec


def _gripper_pads(arm_spec):
    """Replace the two jaws' convex-hull collision (which bridges the gap between the fingers) with boxes that
    follow each finger, and add the 2 mm rubber pads that actually hold an object. Positions were fitted to the
    inner faces of the jaw meshes (gripper frame: fingers along -z, closing direction x)."""
    for g in arm_spec.geoms:
        if g.classname.name == "collision" and g.meshname in ("wrist_roll_follower_so101_v1", "moving_jaw_so101_v1"):
            g.contype, g.conaffinity = 0, 0
    _material(arm_spec, "pad", COL["pad"], specular=0.05, shininess=0.05)
    hand = arm_spec.body("gripper")
    jaw = arm_spec.body("moving_jaw_so101_v1")
    both = C_GEN | C_ARM

    def box(body, name, half, pos, quat, pad):
        g = body.add_geom(name=name, type=BOX, size=list(half), pos=list(pos), quat=list(quat), mass=0,
                          contype=both, conaffinity=both, group=0 if pad else 3)
        if pad:
            g.material = "pad"
            g.friction = [1.5, 0.05, 0.002]
            g.condim = 4
            g.solref = GRIP_SOLREF
            g.solimp = GRIP_SOLIMP
        else:
            g.rgba = [0.2, 0.8, 0.2, 0.35]
        return g

    th = np.radians(-6.4)       # the fixed finger's inner face leans 6.4 deg from the gripper axis
    qf = [np.cos(th / 2), 0, np.sin(th / 2), 0]
    box(hand, "col_palm", (0.033, 0.024, 0.020), (-0.002, 0.0, -0.020), [1, 0, 0, 0], False)
    box(hand, "col_fixed_finger", (0.0060, 0.0075, 0.028), (-0.0175, 0.0, -0.072), qf, False)
    box(hand, "pad_fixed", (0.0010, 0.0070, 0.021), (-0.0095, 0.0, -0.0765), qf, True)
    ph = np.radians(-5.4)       # the moving finger's inner face, in the jaw's own frame (finger along -y)
    qm = [np.cos(ph / 2), 0, 0, np.sin(ph / 2)]
    box(jaw, "col_jaw_root", (0.010, 0.020, 0.024), (0.0, -0.010, 0.019), [1, 0, 0, 0], False)
    box(jaw, "col_moving_finger", (0.0060, 0.026, 0.0075), (-0.0030, -0.054, 0.019), qm, False)
    box(jaw, "pad_moving", (0.0010, 0.021, 0.0070), (-0.0105, -0.053, 0.019), qm, True)


def add_studio(spec, floor_rgb=(0.62, 0.64, 0.67)):
    """Plain floor and three lights, for stills and for the checks."""
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1920, 1080
    spec.visual.quality.shadowsize = 8192
    spec.visual.quality.offsamples = 8
    spec.visual.headlight.ambient = [0.30, 0.30, 0.31]
    spec.visual.headlight.diffuse = [0.18, 0.18, 0.18]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]
    spec.visual.map.znear = 0.01
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
                     rgb1=[0.90, 0.91, 0.93], rgb2=[0.70, 0.72, 0.76], width=512, height=3072)
    m = spec.add_material(name="floor", rgba=list(floor_rgb) + [1])
    m.reflectance, m.specular, m.shininess = 0.08, 0.1, 0.1
    f = spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], material="floor",
                                contype=C_GEN | C_HULL, conaffinity=C_GEN | C_HULL)
    f.friction = [1.0, 0.02, 0.001]
    f.solref, f.solimp = GROUND_SOLREF, GROUND_SOLIMP
    spec.worldbody.add_light(name="key", pos=[1.5, -2.0, 3.5], dir=[-0.35, 0.5, -1.0], diffuse=[0.58, 0.58, 0.56],
                             specular=[0.3, 0.3, 0.3], castshadow=True, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.worldbody.add_light(name="fill", pos=[-2.0, 2.0, 2.5], dir=[0.6, -0.5, -0.7], diffuse=[0.20, 0.21, 0.24],
                             specular=[0.0, 0.0, 0.0], castshadow=False, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)


def compile_model(spec):
    """Compile. The masses are the drawn ones, set in build_spec."""
    return spec.compile()


def robot_mass(m):
    """Mass of the robot alone (kg), whatever else is in the scene."""
    root = m.body("base_link").id
    return float(sum(m.body_mass[b] for b in range(m.nbody) if m.body_rootid[b] == root))


class Index:
    """Addresses of the robot's joints and actuators in a compiled model."""

    def __init__(self, m):
        self.leg_q = np.array([m.joint(j).qposadr[0] for j in LEG_JOINTS])
        self.leg_v = np.array([m.joint(j).dofadr[0] for j in LEG_JOINTS])
        self.leg_u = np.array([m.actuator(j).id for j in LEG_JOINTS])
        self.base_q = m.joint("base_joint").qposadr[0]
        self.base_v = m.joint("base_joint").dofadr[0]
        self.has_arm = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, ARM_PREFIX + ARM_JOINTS[0]) >= 0
        if self.has_arm:
            self.arm_q = np.array([m.joint(ARM_PREFIX + j).qposadr[0] for j in ARM_JOINTS])
            self.arm_v = np.array([m.joint(ARM_PREFIX + j).dofadr[0] for j in ARM_JOINTS])
            self.arm_u = np.array([m.actuator(ARM_PREFIX + j).id for j in ARM_JOINTS])
            self.arm_range = np.array([m.joint(ARM_PREFIX + j).range for j in ARM_JOINTS])


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    spec = build_spec()
    add_studio(spec)
    m = compile_model(spec)
    print(f"bodies {m.nbody}, joints {m.njnt}, geoms {m.ngeom}, actuators {m.nu}, equalities {m.neq}, robot mass {robot_mass(m):.2f} kg")
    for b in range(1, m.nbody):
        print(f"  {m.body(b).name:28s} {m.body_mass[b]:6.3f} kg")
    d = mujoco.MjData(m)
    d.qpos[3] = 1
    d.qpos[[m.joint(j).qposadr[0] for j in LEG_JOINTS]] = STAND
    sync_linkage(m, d)
    mujoco.mj_forward(m, d)
    print(f"standing pose: rod eye to shank pin {linkage_error(m, d) * 1000:.3f} mm")


if __name__ == "__main__":
    main()
