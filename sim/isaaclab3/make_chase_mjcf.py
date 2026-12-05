"""Write the MuJoCo models of the robot we are building, for training: mevius2/mjcf/chase_p1.xml and chase_p2.xml.

    .venv/Scripts/python sim/isaaclab3/make_chase_mjcf.py

Both keep MEVIUS2's geometry, body names and joint names (mevius2/mjcf/mevius2.xml), so the Isaac Lab sensor paths
and the joint order stay the same. What changes is what the built robot changes:

  masses      from the mass estimate in docs/requirements.md section 4.5 (built joints at 0.65 kg, PLA structure,
              arm on the cover boss), each line with the 10 percent margin; the 0.3 kg payload rides in the arm
  torque      built-joint peak torque: hip abduction 15, hip pitch 15, knee 25 N.m (PR-3)
  rotor       reflected rotor inertia of an 8308 outrunner through 8:1 (hips) and 12:1 (knee)
  phase 1     the four hip-abduction ("collar") joints are locked by printed brackets: their range is +-0.02 rad,
              their motors and the battery are not on the robot

Every number here is an estimate until parts are weighed and the first joint is bench-tested in December;
change BUDGET, TORQUE and ARMATURE then and rerun.

chase_p1_twin.xml and chase_p2_twin.xml carry the robot as drawn in cad/chase_dog.py (the digital twin): the hip unit
rides on the thigh with its flange on the scapula bracket, the knee unit rides on the thigh too and turns the shank
through a crank and a rod, and the abduction unit stays on the body. Each link's mass, centre of mass and inertia come
from cad/stl/chase_dog/summary.json (the crank and the rod lumped onto the thigh at the standing knee angle), with the
same 10 percent margin. Body names, joint names and joint axes do not change.
"""
import os
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MJCF = os.path.join(HERE, "mevius2", "mjcf")
MARGIN = 1.10
PAYLOAD = 0.3
JOINT = 0.65                                  # one built joint, kg

# kg before margin. base excludes the arm; the arm is added as a lump at its stowed position.
BUDGET = {
    "p2": dict(base=1.8 + 1.0 + 0.5 + 0.8 + 4 * JOINT,     # body and covers, electronics and head, wiring, battery, 4 abduction joints
               scapula=JOINT + 0.075, thigh=JOINT + 0.26 + 0.12, calf=0.27, arm=1.2),
    "p1": dict(base=1.8 + 1.0 + 0.5 + 0.0 + 4 * 0.10,       # no battery (tether), 4 locking brackets instead of joints
               scapula=JOINT + 0.075, thigh=JOINT + 0.26 + 0.12, calf=0.27, arm=1.2),
}
TORQUE = dict(collar=15.0, hip=15.0, knee=25.0)             # N.m peak at the output
ARMATURE = dict(collar=0.014, hip=0.014, knee=0.031)        # kg.m2: about 2.2e-4 rotor x ratio squared
LOCK_RANGE = 0.02                                           # rad, phase 1 abduction joints
LOCK_TORQUE = 60.0                                          # a bracket, not a motor

# SO-101 arm in its stowed pose on the cover boss, measured in sim/chase (base_link frame): centre of mass and
# inertia about it for the arm's own 0.632 kg; scaled here to the budgeted arm mass.
ARM_COM = np.array([0.0446, 0.0012, 0.2410])
ARM_I = np.array([[0.001410, -0.000050, -0.000465], [-0.000050, 0.004126, -0.000024], [-0.000465, -0.000024, 0.003017]])
ARM_M = 0.632


def quat_to_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def mat_to_quat(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    if w > 1e-6:
        return np.array([w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)])
    i = int(np.argmax(np.diag(R)))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = np.sqrt(max(1e-12, 1 + R[i, i] - R[j, j] - R[k, k])) * 2
    q = np.zeros(4)
    q[1 + i] = s / 4
    q[1 + j] = (R[j, i] + R[i, j]) / s
    q[1 + k] = (R[k, i] + R[i, k]) / s
    q[0] = (R[k, j] - R[j, k]) / s
    return q


def fmt(v):
    return " ".join(f"{x:.6g}" for x in np.atleast_1d(v))


def scale_inertial(el, mass):
    """Same shape, new mass."""
    k = mass / float(el.get("mass"))
    el.set("diaginertia", fmt(np.array(el.get("diaginertia").split(), float) * k))
    el.set("mass", fmt(mass))


def base_with_arm(el, base_mass, arm_mass):
    """Base inertial = MEVIUS2's base (rescaled) plus the stowed arm as a lump, combined about the new centre of mass."""
    pos = np.array(el.get("pos").split(), float)
    R = quat_to_mat(np.array(el.get("quat").split(), float))
    I_base = R @ np.diag(np.array(el.get("diaginertia").split(), float)) @ R.T * (base_mass / float(el.get("mass")))
    I_arm = ARM_I * (arm_mass / ARM_M)
    m = base_mass + arm_mass
    com = (base_mass * pos + arm_mass * ARM_COM) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in ((base_mass, pos, I_base), (arm_mass, ARM_COM, I_arm)):
        r = ci - com
        I += Ii + mi * ((r @ r) * np.eye(3) - np.outer(r, r))
    w, V = np.linalg.eigh(I)
    if np.linalg.det(V) < 0:
        V[:, 2] *= -1
    el.set("pos", fmt(com))
    el.set("quat", fmt(mat_to_quat(V)))
    el.set("diaginertia", fmt(w))
    el.set("mass", fmt(m))
    return m


def set_inertial(el, mass, com, inertia):
    """Inertial from a mass, a centre of mass and a full inertia matrix about it."""
    w, V = np.linalg.eigh(np.asarray(inertia, float))
    if np.linalg.det(V) < 0:
        V[:, 2] *= -1
    el.set("pos", fmt(com))
    el.set("quat", fmt(mat_to_quat(V)))
    el.set("diaginertia", fmt(w))
    el.set("mass", fmt(mass))


def combine(lumps):
    """lumps: (mass, centre, inertia about that centre). The same for the whole."""
    m = sum(l[0] for l in lumps)
    com = sum(l[0] * np.asarray(l[1], float) for l in lumps) / m
    I = np.zeros((3, 3))
    for mi, ci, Ii in lumps:
        r = np.asarray(ci, float) - com
        I += np.asarray(Ii, float) + mi * ((r @ r) * np.eye(3) - np.outer(r, r))
    return m, com, I


STRUCTURE = dict(p2=1.8 + 1.0 + 0.5 + 0.8, p1=1.8 + 1.0 + 0.5 + 0.0 + 4 * 0.10)      # body without the legs' parts, kg


def build_twin(phase, links):
    """The robot as drawn in cad/chase_dog.py. links: summary.json's "links" (per leg, per link; kg, m, kg m2)."""
    tree = ET.parse(os.path.join(MJCF, "mevius2.xml"))
    root = tree.getroot()
    root.set("model", f"chase_{phase}_twin")
    total = 0.0
    for body in root.iter("body"):
        name, el = body.get("name"), body.find("inertial")
        if name == "base_link":
            pos = np.array(el.get("pos").split(), float)
            R = quat_to_mat(np.array(el.get("quat").split(), float))
            ms = STRUCTURE[phase] * MARGIN
            lumps = [(ms, pos, R @ np.diag(np.array(el.get("diaginertia").split(), float)) @ R.T * (ms / float(el.get("mass"))))]
            ma = 1.2 * MARGIN + PAYLOAD
            lumps.append((ma, ARM_COM, ARM_I * (ma / ARM_M)))
            if phase == "p2":                               # the abduction units and their cradles; phase 1 has brackets, in STRUCTURE
                for leg in links.values():
                    b = leg["base"]
                    lumps.append((b["mass_kg"] * MARGIN, b["com_m"], np.array(b["inertia_kgm2"]) * MARGIN))
            m, com, I = combine(lumps)
        else:
            leg, kind = name.split("_")[0], name.split("_")[1]
            l = links[leg]["thigh_lumped" if kind == "thigh" else kind]
            m, com, I = l["mass_kg"] * MARGIN, l["com_m"], np.array(l["inertia_kgm2"]) * MARGIN
        set_inertial(el, m, com, I)
        total += m
    for joint in root.iter("joint"):
        name = joint.get("name")
        if name == "base_joint":
            continue
        kind = name.split("_")[1]
        lim = TORQUE[kind]
        if phase == "p1" and kind == "collar":
            joint.set("range", f"{-LOCK_RANGE} {LOCK_RANGE}")
            lim = LOCK_TORQUE
        joint.set("actuatorfrcrange", f"{-lim:g} {lim:g}")
        joint.set("armature", fmt(ARMATURE[kind]))
    for act in root.find("actuator"):
        kind = act.get("joint").split("_")[1]
        lim = LOCK_TORQUE if (phase == "p1" and kind == "collar") else TORQUE[kind]
        act.set("ctrlrange", f"{-lim:g} {lim:g}")
    out = os.path.join(MJCF, f"chase_{phase}_twin.xml")
    ET.indent(tree, space="  ")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"<!-- Generated by sim/isaaclab3/make_chase_mjcf.py from mevius2.xml (JSK, MIT) and cad/stl/chase_dog/summary.json: the robot as drawn, phase {phase[1]}. Do not edit. -->\n")
        tree.write(f, encoding="unicode")
        f.write("\n")
    return out, total


def budget_for(hip, knee):
    """The same mass budget with the joint masses of a drawn actuator (kg): hip unit at the abduction and hip-pitch
    joints, knee unit at the knee. The knee unit rides on the thigh, the hip-pitch unit on the scapula."""
    return {
        "p2": dict(base=1.8 + 1.0 + 0.5 + 0.8 + 4 * hip, scapula=hip + 0.075, thigh=knee + 0.26 + 0.12, calf=0.27, arm=1.2),
        "p1": dict(base=1.8 + 1.0 + 0.5 + 0.0 + 4 * 0.10, scapula=hip + 0.075, thigh=knee + 0.26 + 0.12, calf=0.27, arm=1.2),
    }


def build(phase, budget=None, suffix=""):
    tree = ET.parse(os.path.join(MJCF, "mevius2.xml"))
    root = tree.getroot()
    root.set("model", f"chase_{phase}{suffix}")
    b = (budget or BUDGET)[phase]
    total = 0.0
    for body in root.iter("body"):
        name, inertial = body.get("name"), body.find("inertial")
        if name == "base_link":
            total += base_with_arm(inertial, b["base"] * MARGIN, b["arm"] * MARGIN + PAYLOAD)
        else:
            kind = name.split("_")[1]
            scale_inertial(inertial, b[kind] * MARGIN)
            total += b[kind] * MARGIN
    for joint in root.iter("joint"):
        name = joint.get("name")
        if name == "base_joint":
            continue
        kind = name.split("_")[1]
        lim = TORQUE[kind]
        if phase == "p1" and kind == "collar":
            joint.set("range", f"{-LOCK_RANGE} {LOCK_RANGE}")
            lim = LOCK_TORQUE
        joint.set("actuatorfrcrange", f"{-lim:g} {lim:g}")
        joint.set("armature", fmt(ARMATURE[kind]))
    for act in root.find("actuator"):
        kind = act.get("joint").split("_")[1]
        lim = LOCK_TORQUE if (phase == "p1" and kind == "collar") else TORQUE[kind]
        act.set("ctrlrange", f"{-lim:g} {lim:g}")
    out = os.path.join(MJCF, f"chase_{phase}{suffix}.xml")
    ET.indent(tree, space="  ")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"<!-- Generated by sim/isaaclab3/make_chase_mjcf.py from mevius2.xml (JSK, MIT): the built robot, phase {phase[1]}. Do not edit. -->\n")
        tree.write(f, encoding="unicode")
        f.write("\n")
    return out, total


def main():
    import json
    import mujoco
    jobs = [("p1", None, ""), ("p2", None, "")]
    # the actuator as drawn (cad/chase_actuator.py, revision A): heavier than the 0.65 kg budget, so a second pair of
    # models carries its estimated masses. Train and replay on these once the first joint has been weighed.
    cad = os.path.normpath(os.path.join(HERE, "..", "..", "cad", "stl", "actuator", "summary.json"))
    if os.path.exists(cad):
        c = json.load(open(cad))
        reva = budget_for(c["hip"]["mass"]["total"] / 1000.0, c["knee"]["mass"]["total"] / 1000.0)
        jobs += [("p1", reva, "_reva"), ("p2", reva, "_reva")]
    built = [build(phase, budget, suffix) for phase, budget, suffix in jobs]
    dog = os.path.normpath(os.path.join(HERE, "..", "..", "cad", "stl", "chase_dog", "summary.json"))
    if os.path.exists(dog):
        links = json.load(open(dog))["links"]
        built += [build_twin("p1", links), build_twin("p2", links)]
    for out, total in built:
        m = mujoco.MjModel.from_xml_path(out)
        base = m.body("base_link")
        print(f"{os.path.basename(out)}: {m.body_mass.sum():.2f} kg (budget {total:.2f}), base+arm {float(base.mass[0]):.2f} kg, "
              f"its centre of mass {np.round(base.ipos, 3)}, scapula {float(m.body('FR_scapula_link').mass[0]):.2f}, "
              f"thigh {float(m.body('FR_thigh_link').mass[0]):.2f}, calf {float(m.body('FR_calf_link').mass[0]):.2f}")
        print("   collar range", m.joint("FR_collar_joint").range, " torque limits",
              [float(m.jnt_actfrcrange[m.joint(f"FR_{k}_joint").id][1]) for k in ("collar", "hip", "knee")])


if __name__ == "__main__":
    main()
