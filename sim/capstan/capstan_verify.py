"""Check that nothing on the capstan dog floats or clips through the recorded demonstration (capstan_demo.py).

Every recorded frame of sim/capstan/out/run.npz:
  deepest penetration of any contact, by pair type (foot on floor, bottle on the grip pads, bottle on a table, anything else)
  the robot touches the room only with its feet (no leg, body or arm contact with a table, the sofa, a wall or the person)
  the bottle is always supported (on a table or between the pads), never in free air
Sampled frames (every 15th), exact mesh booleans on the drawn solids (cad/capstan_dog.py):
  no solid of a leg cuts into another link of that leg or into the body, at the recorded joint angles
  the arm's links never enter the body, the abduction drives, the carriages or the e-stop
The static checks (every carried part inside its housing, 191 leg poses per abduction angle) are cad/capstan_dog.py's
own and are read from its summary.

    .venv/Scripts/python sim/capstan/capstan_verify.py      # writes sim/capstan/out/verify.json and the deck's run_summary.json
"""
import json
import os
import sys

import mujoco
import numpy as np
import trimesh
from manifold3d import Manifold, Mesh

from capstan_gait import cm, rd, sc
import capstan_gait as cg
import capstan_model as KM

sys.path.insert(0, os.path.join(cg.ROOT, "cad"))
import capstan_dog as cad  # noqa: E402

D = cad.D
MEDIA = os.path.join(cg.ROOT, "docs", "assignments", "round1", "media")


def hull_mm(verts_m, faces):
    tm = trimesh.Trimesh(np.asarray(verts_m) * 1000.0, faces, process=False).convex_hull
    return Manifold(Mesh(vert_properties=np.asarray(tm.vertices, np.float32), tri_verts=np.asarray(tm.faces, np.uint32)))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    run_path = os.path.join(cg.HERE, "out", "run.npz")
    run = rd.Run(run_path)
    spec = cm.build_spec()
    sc.add_room(spec)
    m = cm.compile_model(spec)
    d = mujoco.MjData(m)
    ix = cm.Index(m)
    base_id = m.body("base_link").id
    root = {b: m.body(m.body_rootid[b]).name for b in range(m.nbody)}

    def label(g):
        return m.geom(g).name or m.body(m.geom_bodyid[g]).name

    def kind(g1, g2):
        s = " ".join(sorted(label(g) for g in (g1, g2)))
        roots = {root[m.geom_bodyid[g]] for g in (g1, g2)}
        if "bottle" in s and "pad" in s:
            return "bottle on the grip pads"
        if "bottle" in s and "table" in s:
            return "bottle on a table"
        if "bottle" in s:
            return "bottle on something else: " + s
        if "foot" in s and "floor" in s:
            return "foot on the floor"
        if roots == {"base_link"}:
            return "robot on itself: " + s
        if "base_link" in roots:
            return "robot on the room: " + s
        return "room: " + s

    worst, counts, unsupported, feet_hist = {}, {}, 0, np.zeros(5, int)
    for i in range(len(run.qpos)):
        d.qpos[:] = run.qpos[i]
        mujoco.mj_forward(m, d)
        held, feet = False, set()
        for c in d.contact[:d.ncon]:
            k = kind(c.geom1, c.geom2)
            if k.startswith("room"):
                continue
            if c.dist < worst.get(k, (0.0, 0))[0]:
                worst[k] = (float(c.dist), float(run.t[i]))
            counts[k] = counts.get(k, 0) + 1
            held = held or k.startswith("bottle")
            if k == "foot on the floor":
                feet.add(label(c.geom1) + label(c.geom2))
        unsupported += 0 if held else 1
        feet_hist[len(feet)] += 1
    pen = [dict(pair=k, deepest_mm=round(-worst.get(k, (0.0, 0.0))[0] * 1000, 3), at_s=round(worst.get(k, (0.0, 0.0))[1], 2), contacts=n) for k, n in sorted(counts.items())]

    # exact, on sampled frames
    dog = cad.Dog()
    sample = list(range(0, len(run.qpos), 15))
    lim = np.array([np.full(12, 9.0), np.full(12, -9.0)])
    leg_worst = {}
    arm_geoms = [g for g in range(m.ngeom) if m.body(m.geom_bodyid[g]).name.startswith("arm_") and m.body(m.geom_bodyid[g]).name != "arm_base"
                 and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH]
    estop = [g for g in range(m.ngeom) if m.geom(g).name.startswith("estop_")]
    body = [(n, s) for n, ms in dog.body.items() for s in ms]
    arm_worst = (0.0, 0.0, "", "")
    for i in sample:
        q = run.qpos[i][ix.leg_q]
        lim[0], lim[1] = np.minimum(lim[0], q), np.maximum(lim[1], q)
        d.qpos[:] = run.qpos[i]
        mujoco.mj_forward(m, d)
        fixed = list(body)
        for k, leg in enumerate(cm.LEGS):
            ql = q[3 * k:3 * k + 3]
            for a, b, v in cad.clashes(dog, leg, ql):
                key = f"{leg} {a} / {b}"
                if v > leg_worst.get(key, (0.0, 0.0))[0]:
                    leg_worst[key] = (v, float(run.t[i]))
            T = dog.frames(leg, ql)
            fixed += [(f"{leg} {n}", D.tf(s, T[link])) for n, (link, s, kd, tag) in dog.leg_items(leg).items() if link in ("base", "scapula")]
        Rb, pb = d.xmat[base_id].reshape(3, 3), d.xpos[base_id]
        for g in estop:
            c = (d.geom_xpos[g] - pb) @ Rb * 1000.0
            r, h = m.geom_size[g][0] * 1000.0, m.geom_size[g][1] * 1000.0
            fixed.append((m.geom(g).name, Manifold.cylinder(2 * h, r, r, 48, True).translate(list(c))))
        boxes = [(n, s, s.bounding_box()) for n, s in fixed]
        for g in arm_geoms:
            mid = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[mid]:m.mesh_vertadr[mid] + m.mesh_vertnum[mid]]
            w = (v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] - pb) @ Rb
            if w[:, 2].min() > 0.20:                       # well above everything on the body
                continue
            h = hull_mm(w, m.mesh_face[m.mesh_faceadr[mid]:m.mesh_faceadr[mid] + m.mesh_facenum[mid]])
            hb = h.bounding_box()
            for n, s, sb in boxes:
                if D.bb_hit(hb, sb):
                    vol = D.vol(h, s)
                    if vol > arm_worst[0]:
                        arm_worst = (vol, float(run.t[i]), m.mesh(mid).name, n)

    summary = json.load(open(KM.SUMMARY, encoding="utf-8"))
    grids = [g for leg in summary["checks"].values() for g in leg["hip_and_knee_grid"].values()]
    fit = summary["fit_check"]
    foot = next((p for p in pen if p["pair"] == "foot on the floor"), {})
    pad = next((p for p in pen if p["pair"] == "bottle on the grip pads"), {})
    stray = [p for p in pen if p["pair"].startswith(("robot on the room", "bottle on something else"))]
    out = dict(
        frames=len(run.qpos), duration_s=round(float(run.t[-1]), 2), penetration=pen,
        robot_touches_the_room_other_than_by_its_feet=stray, bottle_unsupported_frames=unsupported,
        frames_by_feet_on_the_floor={str(k): int(v) for k, v in enumerate(feet_hist)},
        legs=dict(frames_checked=len(sample), clashes={k: dict(mm3=v[0], at_s=round(v[1], 2)) for k, v in leg_worst.items()},
                  joint_angles_deg={n: [round(float(np.degrees(lim[0][j::3].min())), 1), round(float(np.degrees(lim[1][j::3].max())), 1)]
                                    for j, n in enumerate(("abduction", "hip", "knee"))}),
        arm_into_body=dict(frames_checked=len(sample), deepest_overlap_mm3=round(arm_worst[0], 2), at_s=arm_worst[1], link=arm_worst[2], into=arm_worst[3],
                           note="arm links as convex hulls, which over-reports"),
        static=dict(fitted_parts_checked=len(fit), fitted_parts_ok=sum(1 for r in fit if r["fits"]),
                    leg_poses_checked=sum(g["poses"] for g in grids), leg_poses_touching=sum(len(g["touching"]) for g in grids)),
        run=run.meta)
    with open(os.path.join(cg.HERE, "out", "verify.json"), "w", encoding="utf-8") as f:
        json.dump(out, f, indent=1)
    ck = run.meta["checks"]
    short = dict(robot=run.meta["robot"], gait=run.meta["gait"], duration_s=out["duration_s"], mass_kg=run.meta["mass"], max_tilt_deg=run.meta["max_tilt_deg"],
                 max_leg_torque_Nm=run.meta["max_leg_torque"], torque_limit_Nm=run.meta["torque_limit_Nm"],
                 share_of_time_a_motor_is_at_its_limit=run.meta["share_of_time_a_motor_is_at_its_limit"],
                 place_error_mm=ck["place_error_mm"], lift_mm=ck["lift_mm"], stop_error_A_mm=ck["stop_error_A_mm"], stop_error_B_mm=ck["stop_error_B_mm"],
                 pad_sink_mm=pad.get("deepest_mm"), foot_sink_mm=foot.get("deepest_mm"), robot_touches_room_other_than_feet=len(stray),
                 fitted_parts_checked=out["static"]["fitted_parts_checked"], fitted_parts_ok=out["static"]["fitted_parts_ok"],
                 leg_poses_checked=out["static"]["leg_poses_checked"], leg_poses_touching=out["static"]["leg_poses_touching"],
                 leg_frames_checked=len(sample), leg_clashes_in_run=len(leg_worst), arm_into_body_mm3=out["arm_into_body"]["deepest_overlap_mm3"],
                 bottle_unsupported_frames=unsupported)
    if "--no-media" not in sys.argv:
        with open(os.path.join(MEDIA, "run_summary.json"), "w", encoding="utf-8") as f:
            json.dump(short, f, indent=1)
    for p in pen:
        print(f"  deepest {p['deepest_mm']:7.3f} mm at {p['at_s']:6.2f} s  {p['pair']}  ({p['contacts']} contacts)")
    print("  feet on the floor, frames:", out["frames_by_feet_on_the_floor"], " bottle unsupported:", unsupported)
    print("  legs:", out["legs"])
    print("  arm:", out["arm_into_body"])
    print("  static:", out["static"])


if __name__ == "__main__":
    main()
