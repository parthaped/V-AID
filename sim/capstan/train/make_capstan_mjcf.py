"""Write the capstan dog as a plain MuJoCo tree for training: capstan/mjcf/capstan_dog.xml and capstan/model.json.

    .venv/Scripts/python sim/capstan/train/make_capstan_mjcf.py

Isaac Lab's kit-less converter and the Newton solver take a tree of bodies with one joint each. The twin
(sim/capstan/capstan_model.py) has more than that: a crank and a rod on each leg tied to the knee, a tendon that adds
hip and knee for the knee motor, a tendon for the knee spring, the arm. This script folds the twin into the tree the
trainer can read and writes down what was folded, so the training actuator (capstan/capstan_actuator.py) can put the
rest back:

  bodies     base_link, and for each leg <leg>_scapula_link, <leg>_thigh_link, <leg>_calf_link: the names the MEVIUS2
             and CHASE tasks use, so their sensor paths and reward terms apply unchanged.
  masses     every body of the twin goes into one of those thirteen, with its mass, centre of mass and inertia, at
             the walking pose with the arm stowed: the arm into the body, each crank and rod into its thigh.
  joints     the twin's axes and ranges. A front leg's hip and knee axes are -y (the front legs are the rear legs
             mirrored), so one set of angles is the same pose at both ends.
  rotors     the knee motor's rotor turns with hip + knee. A tree can only carry inertia on single joints, so the
             hip joint gets the hip rotor's and the knee rotor's (J r^2 each) and the knee joint the knee rotor's; the
             product term between the two joints is left out. The replay on the twin, which has it, is the check.
  not here   the knee motor acting on hip + knee, each motor's own torque limit, the knee spring and the stop on
             hip + knee. Those are in the actuator model, from the numbers in model.json.
  contact    the feet (spheres on the shanks), the twin's boxes for the body and the carriages, and a capsule along
             each thigh and shank.
"""
import json
import os
import sys
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "sim", "capstan"))
import capstan_gait as cg          # noqa: E402
import capstan_model as KM         # noqa: E402
from capstan_gait import cm        # noqa: E402

# For the main layout (all four knees back, see capstan_model.py) only the two data files are written, to
# capstan_knees_back/: the package's code is the one in capstan/, and reads the tree's name from model.json.
# CAPSTAN_KNEES=mirror writes the earlier layout's into capstan/.
ASSET = "capstan_dog" + KM.VARIANT
OUT = os.path.join(HERE, "capstan" + KM.VARIANT)
LEGS = ["FR", "FL", "BR", "BL"]
PRIMS = {mujoco.mjtGeom.mjGEOM_BOX: "box", mujoco.mjtGeom.mjGEOM_SPHERE: "sphere", mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule",
         mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder"}


def fmt(v):
    return " ".join(f"{x:.6g}" for x in np.atleast_1d(v))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    dog = KM.load()
    lay = dog["layout"]
    spec = cm.build_spec()
    cm.add_studio(spec)
    m = cm.compile_model(spec)
    d = mujoco.MjData(m)
    r = cg.Robot(m, d)
    r.reset()                                            # standing where it walks from, arm stowed
    walk = [0.0, *cg.leg_ik(0.0, cg.H_WALK)]             # the pose the scripted trot walks at
    for leg in LEGS:
        for j, q in zip(("collar", "hip", "knee"), walk):
            d.qpos[m.joint(f"{leg}_{j}_joint").qposadr[0]] = q
    KM.sync_linkage(m, d)
    mujoco.mj_forward(m, d)

    targets = ["base_link"] + [f"{leg}_{k}_link" for leg in LEGS for k in ("scapula", "thigh", "calf")]
    tid = {m.body(n).id: n for n in targets}

    def owner(b):
        while b != 0 and b not in tid:
            b = m.body_parentid[b]
        return tid.get(b)

    lump = {n: [] for n in targets}
    for b in range(1, m.nbody):
        o = owner(b)
        if o is not None and m.body_mass[b] > 0:
            lump[o].append(b)

    inertial = {}
    for n, members in lump.items():
        t = m.body(n).id
        mass = sum(m.body_mass[b] for b in members)
        com = sum(m.body_mass[b] * d.xipos[b] for b in members) / mass
        I = np.zeros((3, 3))
        for b in members:
            R = d.ximat[b].reshape(3, 3)
            off = d.xipos[b] - com
            I += R @ np.diag(m.body_inertia[b]) @ R.T + m.body_mass[b] * (off @ off * np.eye(3) - np.outer(off, off))
        Rt = d.xmat[t].reshape(3, 3)
        inertial[n] = (mass, Rt.T @ (com - d.xpos[t]), Rt.T @ I @ Rt, [m.body(b).name for b in members])

    arm = {k: KM.ARMATURE[k] for k in ("collar", "hip", "knee")}
    armature = dict(collar=arm["collar"], hip=arm["hip"] + arm["knee"], knee=arm["knee"])
    peak = {k: dog["joints"][k]["peak_Nm"] for k in ("collar", "hip", "knee")}
    frc = dict(collar=peak["collar"], hip=peak["hip"] + peak["knee"], knee=peak["knee"])      # at the joint: the hip joint carries both motors

    root = ET.Element("mujoco", model="capstan_dog")
    root.append(ET.Comment(" Generated by sim/capstan/train/make_capstan_mjcf.py from the capstan twin. Do not edit. "))
    ET.SubElement(root, "compiler", angle="radian")
    ET.SubElement(root, "asset")
    world = ET.SubElement(root, "worldbody")

    def add_body(parent, name, pos):
        mass, com, I, _ = inertial[name]
        el = ET.SubElement(parent, "body", name=name, pos=fmt(pos))
        w, V = np.linalg.eigh(I)                          # principal axes, as the CHASE models are written
        if np.linalg.det(V) < 0:
            V[:, 2] *= -1.0
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, V.flatten())
        ET.SubElement(el, "inertial", pos=fmt(com), quat=fmt(quat), mass=f"{mass:.6g}", diaginertia=fmt(w))
        return el

    def add_cols(el, name):
        b = m.body(name).id
        for g in range(m.ngeom):
            gname = m.geom(g).name
            if m.geom_bodyid[g] == b and m.geom_type[g] in PRIMS and m.geom_contype[g] != 0 and gname.startswith("col_"):
                n = dict(box=3, sphere=1, capsule=2, cylinder=2)[PRIMS[m.geom_type[g]]]
                ET.SubElement(el, "geom", name=gname, type=PRIMS[m.geom_type[g]], size=fmt(m.geom_size[g][:n]), pos=fmt(m.geom_pos[g]), quat=fmt(m.geom_quat[g]))

    base = add_body(world, "base_link", [0.0, 0.0, KM.STAND_Z])
    ET.SubElement(base, "joint", name="base_joint", type="free", limited="false", actuatorfrclimited="false")
    ET.SubElement(base, "site", name="base_link")
    add_cols(base, "base_link")
    foot_r = lay["foot_radius"] / 1000.0
    for leg in LEGS:
        parent = base
        for kind, jn in (("scapula", "collar"), ("thigh", "hip"), ("calf", "knee")):
            name = f"{leg}_{kind}_link"
            b = m.body(name).id
            j = m.joint(f"{leg}_{jn}_joint")
            el = add_body(parent, name, m.body_pos[b])
            ET.SubElement(el, "joint", name=f"{leg}_{jn}_joint", pos="0 0 0", axis=fmt(j.axis), range=fmt(j.range),
                          actuatorfrcrange=f"-{frc[jn]:.4g} {frc[jn]:.4g}", armature=f"{armature[jn]:.6g}")
            add_cols(el, name)
            if kind == "thigh":
                knee = m.body_pos[m.body(f"{leg}_calf_link").id]
                ET.SubElement(el, "geom", name=f"col_{leg}_thigh", type="capsule", size="0.016", fromto=fmt([0.0, knee[1], -0.03, 0.0, knee[1], knee[2] + 0.02]))
            if kind == "calf":
                foot = m.geom(f"{leg}_foot_link")
                ET.SubElement(el, "geom", name=f"col_{leg}_calf", type="capsule", size="0.014", fromto=fmt([0.0, 0.0, -0.03, 0.0, 0.0, foot.pos[2] + foot_r + 0.02]))
                ET.SubElement(el, "geom", name=f"{leg}_foot_link", size=f"{foot_r:.4g}", pos=fmt(foot.pos), friction="1 0.02 0.001")
            parent = el
    act = ET.SubElement(root, "actuator")
    for leg in LEGS:
        for jn in ("collar", "hip", "knee"):
            ET.SubElement(act, "general", name=f"{leg}_{jn}_joint", joint=f"{leg}_{jn}_joint", ctrllimited="true", ctrlrange=f"-{frc[jn]:.4g} {frc[jn]:.4g}", biastype="none")

    os.makedirs(os.path.join(OUT, "mjcf"), exist_ok=True)
    path = os.path.join(OUT, "mjcf", ASSET + ".xml")
    ET.indent(root, "  ")
    ET.ElementTree(root).write(path, encoding="utf-8")

    # check it against the twin: same mass, same centre of mass, and it loads
    tree = mujoco.MjModel.from_xml_path(path)
    td = mujoco.MjData(tree)
    for leg in LEGS:
        for jn, q in zip(("collar", "hip", "knee"), walk):
            td.qpos[tree.joint(f"{leg}_{jn}_joint").qposadr[0]] = q
    mujoco.mj_forward(tree, td)
    twin_mass = cm.robot_mass(m)
    twin_com = sum(m.body_mass[b] * d.xipos[b] for bs in lump.values() for b in bs) / sum(m.body_mass[b] for bs in lump.values() for b in bs) - d.xpos[m.body("base_link").id]
    tree_mass = float(tree.body_subtreemass[tree.body("base_link").id])
    tree_com = td.subtree_com[tree.body("base_link").id] - td.xpos[tree.body("base_link").id]
    feet = [float(td.geom_xpos[tree.geom(f"{leg}_foot_link").id][2] - foot_r) for leg in LEGS]
    print(f"twin {twin_mass:.3f} kg, tree {tree_mass:.3f} kg; centre of mass from base_link, twin {np.round(twin_com, 4)}, tree {np.round(tree_com, 4)}")
    print("feet above the floor with base_link at the standing height, walking pose:", np.round(feet, 4))
    assert abs(tree_mass - twin_mass) < 1e-3 and np.abs(tree_com - twin_com).max() < 1e-3

    ks = KM.KNEE_SPRING or {}
    twin_spring = ks.get("knee_joint", {})
    model = dict(
        what=f"numbers the training actuator needs that a plain tree cannot hold; written by make_capstan_mjcf.py from cad/stl/{ASSET}/summary.json",
        asset=ASSET, knees="back" if KM.KNEES_BACK else "front legs mirror the rear legs",
        mass_kg=round(tree_mass, 3), stand_height_m=round(KM.STAND_Z, 4), walk_height_m=round(cg.H_WALK + foot_r, 4),
        walk_pose_rad=[round(float(v), 4) for v in walk], stand_pose_rad=[round(float(v), 4) for v in KM.STAND[:3]],
        ratio=KM.RATIO, peak_Nm=peak,
        no_load_rad_s={k: dog["joints"][k]["no_load_speed_rad_s"] for k in ("collar", "hip", "knee")},
        stall_Nm=peak,          # the peak is the measured stall torque times the ratio and the drive's efficiency
        rotor_inertia_at_output_kgm2={k: round(v, 6) for k, v in arm.items()},
        armature_in_the_tree_kgm2={k: round(v, 6) for k, v in armature.items()},
        range_rad=lay["range_rad"], shank_range_rad=lay["shank_range_rad"],
        knee_spring=dict(stiffness_Nm_per_rad=twin_spring.get("stiffness_Nm_per_rad", 0.0), springref_rad=twin_spring.get("springref_rad", 0.0)),
        kp=cg.KP, kd=cg.KD,
        foot_from_knee_m=[round(float(v), 4) for v in m.geom(f"{LEGS[0]}_foot_link").pos], foot_radius_m=round(foot_r, 4),
        lumped={n: v[3] for n, v in inertial.items() if len(v[3]) > 1},
    )
    with open(os.path.join(OUT, "model.json"), "w", encoding="utf-8") as f:
        json.dump(model, f, indent=1)
    print("wrote", os.path.relpath(path, ROOT), "and model.json:", {k: model[k] for k in ("mass_kg", "stand_height_m", "walk_height_m", "walk_pose_rad", "peak_Nm", "no_load_rad_s", "knee_spring")})


if __name__ == "__main__":
    main()
