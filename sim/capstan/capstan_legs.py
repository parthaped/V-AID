"""What each leg does in a walk: one policy, one world, one command, on a flat floor.

A gait can pass every body-level test (speed, tilt, no fall) with one leg doing nothing useful. This lists, leg by
leg: steps a second, share of the time the foot is down, how long and how high it swings, how far the foot travels
fore and aft under the body each step, how far it slides on the floor (dragging), what share of the weight and of
the forward push it gives, and its motors' load. Run it on a walk before showing the walk to anyone.

  python capstan_legs.py --policy ../policies/kbr_trote2_1r_policy.pt [--history 5] [--world typical] [--speed 0.4]
"""
import argparse
import json
import os

import mujoco
import numpy as np

import capstan_gait as cg
import capstan_policy as cp
import capstan_real as cr
from capstan_gait import cm
import capstan_model as KM

OUT = os.path.join(cg.HERE, "..", "..", "docs", "chase-dog")


def legs(policy, w, cmd=(0.4, 0.0, 0.0), history=0, seconds=10.0, settle=2.0):
    m, d, r = cr.maker(w, history)(policy)
    r.reset()
    r.policy_on = True
    dt = m.opt.timestep
    n, k0 = round(seconds / dt), round(settle / dt)
    feet, floor = [m.geom(f"{leg}_foot_link").id for leg in cm.LEGS], m.geom("floor").id
    foot_r = float(m.geom_size[feet[0]][0])
    cont = np.array([cp.CONTINUOUS_MOTOR_NM * KM.RATIO[k] * cp.EFFICIENCY for k in ("collar", "hip", "knee")])
    down, t_up, peak = np.ones(4, bool), np.zeros(4), np.zeros(4)
    steps, stance, slide, load, push, brake = np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(4), np.zeros(4)
    swings, lifts, reach = [[] for _ in range(4)], [[] for _ in range(4)], [[] for _ in range(4)]
    fore = [[] for _ in range(4)]                                       # each foot's fore-aft place under the body, this step
    tau, q, start, f6 = [], [], None, np.zeros(6)
    for k in range(n):
        r.cmd[:] = cmd
        r.step()
        if r.tilt_deg() > 60.0 or r.pos[2] < 0.15:
            return dict(fell=True, at_s=round(float(d.time), 2))
        if k < k0:
            continue
        if start is None:
            start = (r.pos[:2].copy(), d.time)
        c, s = np.cos(r.yaw), np.sin(r.yaw)
        ahead = np.array([c, s, 0.0])
        now, force = np.zeros(4, bool), np.zeros((4, 3))
        for i in range(d.ncon):
            con = d.contact[i]
            for j, g in enumerate(feet):
                if (con.geom1 == g and con.geom2 == floor) or (con.geom2 == g and con.geom1 == floor):
                    now[j] = True
                    mujoco.mj_contactForce(m, d, i, f6)
                    f = con.frame.reshape(3, 3).T @ f6[:3]
                    force[j] += f if f[2] >= 0 else -f                  # the floor pushes a foot up: that fixes the sign
        for j, g in enumerate(feet):
            x = float((d.geom_xpos[g] - r.pos) @ ahead)
            if down[j] and not now[j]:
                t_up[j], peak[j] = d.time, 0.0
            elif not down[j] and now[j] and t_up[j] > 0 and d.time - t_up[j] > 0.04:
                steps[j] += 1
                swings[j].append(d.time - t_up[j])
                lifts[j].append(peak[j])
                if len(fore[j]) > 4:
                    reach[j].append(max(fore[j]) - min(fore[j]))
                fore[j] = []
            fore[j].append(x)
            if now[j]:
                v = np.zeros(6)
                mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_GEOM, g, v, 0)
                slide[j] += float(np.hypot(v[3], v[4])) * dt          # the foot's centre moving over the floor while it stands on it
            else:
                peak[j] = max(peak[j], float(d.geom_xpos[g][2] - foot_r))
        stance += now
        load += force[:, 2] * dt
        along = force @ ahead
        push += np.maximum(along, 0.0) * dt
        brake += np.maximum(-along, 0.0) * dt
        down = now
        tau.append(r.tau.copy())
        q.append(d.qpos[r.ix.leg_q].copy())
    T = d.time - start[1]
    gone = float(np.linalg.norm(r.pos[:2] - start[0]))
    tau, q = np.array(tau).reshape(-1, 4, 3), np.array(q).reshape(-1, 4, 3)
    rms = np.sqrt((tau ** 2).mean(0)) / cont
    out = dict(fell=False, speed_m_s=round(gone / T, 3), legs={})
    for j, leg in enumerate(cm.LEGS):
        out["legs"][leg] = dict(
            steps_per_s=round(float(steps[j] / T), 2), share_of_time_down=round(float(stance[j] * dt / T), 2),
            swing_s=round(float(np.mean(swings[j])), 3) if swings[j] else None, lift_mm=round(1000 * float(np.mean(lifts[j])), 1) if lifts[j] else None,
            foot_travel_under_body_mm=round(1000 * float(np.mean(reach[j]))) if reach[j] else None,
            slides_mm_per_m_walked=round(1000 * float(slide[j]) / max(gone, 0.05)),
            share_of_weight=round(float(load[j] / max(load.sum(), 1e-9)), 2), share_of_forward_push=round(float(push[j] / max(push.sum(), 1e-9)), 2),
            brakes_over_pushes=round(float(brake[j] / max(push[j], 1e-9)), 2),
            joint_swing_deg={n_: round(float(np.degrees(q[:, j, i].max() - q[:, j, i].min())), 1) for i, n_ in enumerate(("abduction", "hip", "knee"))},
            rms_over_continuous={n_: round(float(rms[j, i]), 2) for i, n_ in enumerate(("abduction", "hip", "knee"))})
    return out


def table(rep):
    if rep.get("fell"):
        return "fell"
    rows = [f"walks {rep['speed_m_s']} m/s", "leg  steps/s  down  swing s  lift mm  travel mm  slides mm/m  weight  push  brake/push  hip/knee swing deg  abd/hip/knee over cont."]
    for leg, v in rep["legs"].items():
        js, rm = v["joint_swing_deg"], v["rms_over_continuous"]
        rows.append(f"{leg:3s}  {v['steps_per_s']:7.2f}  {v['share_of_time_down']:4.2f}  {v['swing_s'] or 0:7.3f}  {v['lift_mm'] or 0:7.1f}  {v['foot_travel_under_body_mm'] or 0:9d}  "
                    f"{v['slides_mm_per_m_walked']:11d}  {v['share_of_weight']:6.2f}  {v['share_of_forward_push']:4.2f}  {v['brakes_over_pushes']:10.2f}  "
                    f"{js['hip']:6.1f} / {js['knee']:5.1f}       {rm['abduction']:.2f} / {rm['hip']:.2f} / {rm['knee']:.2f}")
    return "\n".join(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--history", type=int, default=0)
    ap.add_argument("--world", default="typical")
    ap.add_argument("--speed", type=float, default=0.4)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    tag = os.path.basename(a.policy).replace("_policy.pt", "")
    rep = dict(policy=os.path.basename(a.policy), world=a.world, commanded_m_s=a.speed,
               note="flat floor; travel: how far the foot moves fore and aft under the body in one step; slides: distance the foot's centre moves over the floor "
                    "while standing on it, per metre walked (a rolling ball foot counts a little); push and brake: the floor's force on the foot along the heading",
               **legs(a.policy, cr.world(a.world), (a.speed, 0.0, 0.0), a.history))
    print(tag, a.world, a.speed)
    print(table(rep))
    path = a.out or os.path.join(OUT, f"capstan_legs_{tag}_{a.world}.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)


if __name__ == "__main__":
    main()
