"""Replay the trained hop and the trained body-language clips on the capstan dog's MuJoCo twin and measure them.

    .venv/Scripts/python sim/capstan/capstan_tricks.py --hop sim/policies/kbr_hop_9r_policy.pt --real typical --video docs/chase-dog/capstan_hop_real_kbr_hop_9r.mp4
    .venv/Scripts/python sim/capstan/capstan_tricks.py --acts sim/policies/kbr_actcalm_1_policy.pt --real typical --video docs/chase-dog/capstan_acts_real_kbr_actcalm_1.mp4
    CAPSTAN_KNEES=mirror ...                                    # the same on the earlier layout (front legs mirroring the rear), with its own policies

Both policies were trained in Isaac Lab 3 + Newton on a plain tree of the robot (train/, Capstan-Hop-v0 and
Capstan-Act-v0) and see what the walking policy sees (capstan_policy.py) plus:
  hop     sin and cos of the hop's phase: (0, 1) while standing, once round over 1.2 s for one hop
  clips   the clip's twelve joint angles now and 0.1 s on, from the walking pose (the clips are capstan_acts.py's)
The twin is the fuller model (crank and rod, the knee motor's rotor on hip + knee, spring cords, the arm), so this is
the check that neither depends on what the tree leaves out. Not simulated: the ropes (each drive is an ideal
ratio) and sensing (body velocity is read from the simulator). Nothing is built or measured.
Writes docs/chase-dog/capstan_hop<variant>.json and capstan_acts_trained<variant>.json (capstan_acts_open<variant>.json
for --acts open: no policy, the clips straight to the motors, as the yardstick).
"""
import argparse
import json
import math
import os
import sys

import mujoco
import numpy as np

import capstan_acts as ca
import capstan_policy as cp
from capstan_policy import KM, cm

OUT = cp.OUT
HOP_REST, HOP_TIME = 1.8, 1.2                 # as train/capstan/rewards.py
REST, AHEAD, DT = 1.0, 0.10, 0.02             # as train/capstan/acts.py
TRIAL = "" if KM.KNEES_BACK else "Earlier layout, front legs mirroring the rear. "
SIM_NOTE = "Not simulated: the ropes (each drive is an ideal ratio) and sensing (body velocity is read from the simulator)."
FOLLOW_FROM = 48                                                              # where the clip's joint angles start in what the policy sees
MAKE = cp.fresh                     # how the twin is built; --real swaps in capstan_real's, with a non-ideal drive and world


def continuous():
    return np.array([cp.CONTINUOUS_MOTOR_NM * KM.RATIO[k] * cp.EFFICIENCY for k in ("collar", "hip", "knee")])


class Watch:
    """What the feet and the motors are doing, step by step."""

    def __init__(self, m, d, r):
        self.m, self.d, self.r = m, d, r
        self.feet, self.floor = [m.geom(f"{leg}_foot_link").id for leg in cm.LEGS], m.geom("floor").id
        self.foot_r = float(m.geom_size[self.feet[0]][0])

    def look(self):
        m, d = self.m, self.d
        down, other, clash = np.zeros(4, bool), 0, 0
        for c in d.contact[:d.ncon]:
            pair = (c.geom1, c.geom2)
            if self.floor in pair:
                g = pair[0] if pair[1] == self.floor else pair[1]
                if g in self.feet:
                    down[self.feet.index(g)] = True
                else:
                    other += 1
            elif c.dist < -0.0005 and m.body_rootid[m.geom_bodyid[c.geom1]] == m.body_rootid[m.geom_bodyid[c.geom2]]:
                clash += 1
        return down, other, clash, np.array([d.geom_xpos[g].copy() for g in self.feet])

    def torques(self, tau, steps, limit0, limit1=None):
        tau = np.array(tau).reshape(len(tau), 4, 3)
        rms, pk, cont = np.sqrt((tau ** 2).mean(0)).max(0), np.abs(tau).max((0, 1)), continuous()
        return dict(share_of_time_a_motor_is_at_its_limit=round(((self.r.at_limit if limit1 is None else limit1) - limit0) / max(1, steps), 4),
                    rms_over_continuous={n: round(float(rms[i] / cont[i]), 2) for i, n in enumerate(("abduction", "hip", "knee"))},
                    peak_over_peak={n: round(float(pk[i] / self.r.torque_limit[i]), 2) for i, n in enumerate(("abduction", "hip", "knee"))})


def hop(policy, video=None, hops=3):
    """Stand, then hop `hops` times, a hop every three seconds as in training. One continuous simulation."""
    m, d, r = MAKE(policy, tiles=True)
    r.reset()
    r.policy_on = True
    w, dt = Watch(m, d, r), m.opt.timestep
    start = 2.0
    state = dict(label="standing", mood="")
    shot = ca.recorder(m, video, state, note=(TRIAL + "A hop trained in Isaac Lab + Newton on Rutgers Amarel, replayed in MuJoCo on the full model, in real time.", SIM_NOTE)) if video else None

    def phase(t):
        u = (t - start) % (HOP_REST + HOP_TIME) if t >= start else -1.0
        return min(1.0, max(0.0, u / HOP_TIME)) if 0 <= u < HOP_TIME else 0.0       # here the hop comes first in each cycle, then the rest

    r.extra = lambda: [math.sin(2 * math.pi * phase(d.time)), math.cos(2 * math.pi * phase(d.time))]
    out, fell = [], False
    z_stand, cur = None, None
    n = round((start + hops * (HOP_REST + HOP_TIME)) / dt)
    for k in range(n):
        t = d.time
        i = int((t - start) // (HOP_REST + HOP_TIME)) if t >= start else -1
        if i >= 0 and (cur is None or cur["i"] != i):
            if cur is not None:
                cur["limit1"] = r.at_limit
                out.append(cur)
            cur = dict(i=i, k0=k, limit0=r.at_limit, tau=[], flight=0, clear=0.0, apex=0.0, tilt=0.0, other=0, clash=0, xy=r.pos[:2].copy(), yaw=r.yaw,
                       z0=float(r.pos[2]), least_down=4)
        state["label"] = "standing" if phase(t) <= 0 else "hop"
        r.step()
        if shot is not None:
            shot(d)
        down, other, clash, feet = w.look()
        if t < start:
            z_stand = float(r.pos[2])
        if cur is not None:
            if "xy_landed" not in cur and len(cur["tau"]) * dt >= HOP_TIME:          # where the hop itself left it, before the standing
                cur["xy_landed"] = r.pos[:2].copy()
            cur["tau"].append(r.tau.copy())
            cur["tilt"] = max(cur["tilt"], r.tilt_deg())
            cur["other"] += other
            cur["clash"] += clash
            cur["apex"] = max(cur["apex"], float(r.pos[2]))
            cur["least_down"] = min(cur["least_down"], int(down.sum()))
            if not down.any():
                cur["flight"] += 1
                cur["clear"] = max(cur["clear"], float(feet[:, 2].min() - w.foot_r))
        if r.tilt_deg() > 60.0 or r.pos[2] < 0.15:
            fell = True
            break
    if cur is not None:
        out.append(cur)
    if shot is not None:
        shot.close()
    res = []
    for c in out:
        steps = len(c["tau"])
        last = c is out[-1]
        end_xy, end_yaw = (r.pos[:2], r.yaw) if last else (out[out.index(c) + 1]["xy"], out[out.index(c) + 1]["yaw"])
        dxy = np.asarray(end_xy) - c["xy"]
        fwd, left = math.cos(c["yaw"]) * dxy[0] + math.sin(c["yaw"]) * dxy[1], -math.sin(c["yaw"]) * dxy[0] + math.cos(c["yaw"]) * dxy[1]
        turn = math.degrees(math.atan2(math.sin(end_yaw - c["yaw"]), math.cos(end_yaw - c["yaw"])))
        landed = c.get("xy_landed", np.asarray(end_xy))
        still = np.array(c["tau"][round((HOP_TIME + 0.8) / dt):]).reshape(-1, 4, 3)        # the last second of standing, settled
        standing = {n: round(float(np.sqrt((still[:, :, k] ** 2).mean(0)).max() / continuous()[k]), 2) for k, n in enumerate(("abduction", "hip", "knee"))} if len(still) else {}
        res.append(dict(time_with_all_four_feet_off_s=round(c["flight"] * dt, 3), fewest_feet_down=c["least_down"], lowest_foot_clears_mm=round(1000 * c["clear"], 1),
                        body_rises_mm=round(1000 * (c["apex"] - c["z0"]), 1), largest_tilt_deg=round(c["tilt"], 1),
                        lands_away_mm=round(1000 * float(np.linalg.norm(r.pos[:2] - c["xy"])) if c is out[-1] else 1000 * float(np.linalg.norm(out[out.index(c) + 1]["xy"] - c["xy"])), 1),
                        lands_forward_mm=round(1000 * fwd, 1), lands_left_mm=round(1000 * left, 1), turns_deg=round(turn, 1),
                        moves_in_the_hop_mm=round(1000 * float(np.linalg.norm(landed - c["xy"])), 1), creeps_while_standing_mm=round(1000 * float(np.linalg.norm(np.asarray(end_xy) - landed)), 1),
                        standing_rms_over_continuous=standing,
                        floor_contacts_not_by_a_foot=int(c["other"]), robot_on_robot_contacts=int(c["clash"]), **w.torques(c["tau"], steps, c["limit0"], c.get("limit1"))))
    return dict(fell=fell, standing_height_m=round(z_stand, 3), cycle="one hop every 3.0 s: 1.2 s of hop, 1.8 s standing; torques are over the whole cycle", hops=res)


def follower():
    """A stand-in for a policy that only passes the clip's joint angles on to the motors: the open-loop playback,
    measured the way the trained policy is."""
    import tempfile
    import torch

    class Follow(torch.nn.Module):
        def __init__(self, first: int):
            super().__init__()
            self.first = first

        def forward(self, x):
            return x[:, self.first:self.first + 12] / 0.2          # capstan_policy.ACTION_SCALE

    path = os.path.join(tempfile.mkdtemp(), "follow.pt")
    torch.jit.script(Follow(FOLLOW_FROM)).save(path)
    return path


def acts(policy, video=None, push=None):
    """Every clip in turn through the trained policy: a second standing, the clip, half a second standing.
    push = (newtons, seconds): a sideways shove on the body at the middle of every clip."""
    z = ca.load_clips()
    open_loop = policy == "open"
    policy = follower() if open_loop else policy
    m, d, r = MAKE(policy, tiles=True)
    r.reset()
    r.policy_on = True
    w, dt, sub = Watch(m, d, r), m.opt.timestep, cp.DECIMATION
    state = dict(label="standing", mood="")
    shot = ca.recorder(m, video, state, note=(TRIAL + "Body-language clips played open loop (no policy), on the full model, in real time.", SIM_NOTE) if open_loop else
                       (TRIAL + "Body-language clips followed by one policy trained in Isaac Lab + Newton on Rutgers Amarel, replayed in MuJoCo on the full model.",
                                              SIM_NOTE)) if video else None
    clock = dict(Q=None, t0=0.0)
    trunk = int(m.jnt_bodyid[[j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE][0]])

    def frame(ahead=0.0):
        Q = clock["Q"]
        if Q is None:
            return cp.WALK
        return Q[min(len(Q) - 1, max(0, round((d.time - clock["t0"] - REST + ahead) / DT)))]

    r.extra = lambda: np.concatenate([(frame() - cp.WALK)[cp.LAB3_FROM_MJCF], (frame(AHEAD) - cp.WALK)[cp.LAB3_FROM_MJCF]])
    for _ in range(round(1.5 / dt)):                                          # settle on the policy before the first clip
        r.step()
        if shot is not None:
            shot(d)
    results = {}
    for i, name in enumerate(z["names"]):
        name = str(name)
        meta = next(c for c in ca.CLIPS if c[0] == name)
        n = int(z["frames"][i])
        Q, Z, G, D = z["q"][i][:n].astype(float), z["z"][i][:n], z["gravity"][i][:n], z["down"][i][:n]
        clock.update(Q=Q, t0=d.time)
        tau, err, zerr, gerr, slip, wrong, other, clash, start_feet, limited, fell = [], [], [], [], 0.0, 0, 0, 0, None, 0, False
        steps = round((REST + n * DT + 0.5) / dt)
        for k in range(steps):
            j = min(n - 1, max(0, round((d.time - clock["t0"] - REST) / DT)))
            playing = REST <= d.time - clock["t0"] < REST + n * DT
            state.update(label=meta[4] if playing else "standing", mood=meta[3] if playing else "")
            shoved = push is not None and 0.0 <= d.time - clock["t0"] - REST - n * DT / 2 < push[1]
            d.xfrc_applied[trunk, :3] = [0.0, push[0], 0.0] if shoved else 0.0
            if shoved:
                state["label"] = meta[4] + f": shoved sideways, {push[0]:.0f} N"
            before = r.at_limit
            r.step()
            if shot is not None:
                shot(d)
            down, o, c, feet = w.look()
            if playing:
                limited += r.at_limit - before                                # counted while the clip plays, as everything else here is
                start_feet = feet[:, :2] if start_feet is None else start_feet
                planted = D[j] > 0.5
                slip = max(slip, float((np.linalg.norm(feet[:, :2] - start_feet, axis=1) * planted).max()))
                wrong += int((down != planted).sum())
                err.append(d.qpos[r.ix.leg_q] - Q[j])
                zerr.append(float(r.pos[2]) - float(Z[j]))
                g = cp.ct.quat_rotate_inverse(r.quat, np.array([0.0, 0.0, -1.0]))
                gerr.append(math.degrees(math.acos(max(-1.0, min(1.0, float(g @ G[j] / np.linalg.norm(G[j])))))))
                tau.append(r.tau.copy())
                other += o
                clash += c
            if r.tilt_deg() > 60.0 or r.pos[2] < 0.12:
                fell = True
                break
        if fell:                                                              # stand it up again and go on with the next clip
            results[name] = dict(fell=True, at_s_into_the_clip=round(d.time - clock["t0"] - REST, 2))
            print(name, json.dumps(results[name]), flush=True)
            clock["Q"] = None
            d.xfrc_applied[trunk, :3] = 0.0
            t_now = d.time
            r.reset()
            d.time = t_now
            r.last_action = np.zeros(12)
            for _ in range(round(1.5 / dt)):
                r.step()
                if shot is not None:
                    shot(d)
            continue
        played = len(tau)
        results[name] = dict(fell=False, joint_error_rms_deg=round(float(np.degrees(np.sqrt((np.array(err) ** 2).mean()))), 2),
                             joint_error_largest_deg=round(float(np.degrees(np.abs(np.array(err)).max())), 1),
                             body_height_error_rms_mm=round(1000 * float(np.sqrt((np.array(zerr) ** 2).mean())), 1),
                             body_lean_error_rms_deg=round(float(np.sqrt((np.array(gerr) ** 2).mean())), 2), body_lean_error_largest_deg=round(float(max(gerr)), 1),
                             planted_feet_slip_mm=round(1000 * slip, 1), share_of_time_a_foot_is_not_as_the_clip_has_it=round(wrong / (4 * played), 4),
                             floor_contacts_not_by_a_foot=int(other), robot_on_robot_contacts=int(clash), **w.torques(tau, played, 0, limited))
        print(name, json.dumps(results[name]), flush=True)
        clock["Q"] = None
    if shot is not None:
        shot.close()
    return results


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--hop", default=None, help="a Capstan-Hop-v0 policy")
    ap.add_argument("--acts", default=None, help="a Capstan-Act-v0 policy, or 'open' for the clips straight to the motors, measured the same way")
    ap.add_argument("--push", type=float, nargs=2, default=None, metavar=("N", "S"), help="with --acts: shove the body sideways with N newtons for S seconds at the middle of every clip")
    ap.add_argument("--real", default=None, help="for a Capstan-*-Real policy: the world from capstan_real.py to replay it in (typical, fresh, worn, or a number "
                                                 "for a randomly drawn one): non-ideal drive, no body-speed sensor, floor friction, air")
    ap.add_argument("--video", default=None)
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    real = ""
    if a.real:
        global MAKE, SIM_NOTE, FOLLOW_FROM
        import capstan_real as cr
        w = cr.world(seed=int(a.real)) if a.real.isdigit() else cr.world(a.real)
        MAKE = cr.maker(w)
        FOLLOW_FROM = 45                                                      # no body-velocity reading ahead of the clip's angles
        SIM_NOTE = (f"Simulated: {1000 * w['delay_s']:.0f} ms latency, rope slack and stretch, drive friction, sensor noise, floor friction {w['mu']:.1f}, air. "
                    "No body-speed sensor. All estimates: nothing is built.")
        real = "_real_" + w["name"].replace(" ", "_")
    head = dict(robot="capstan dog, fifth draft (21:1 hip and knee)" + (", all four knees pointing back" if KM.KNEES_BACK else ", earlier layout with front legs mirroring the rear"),
                note="policy trained in Isaac Lab 3 + Newton on a plain tree of the robot, replayed here on the MuJoCo twin; body velocity read from the simulator; "
                     "the motor's continuous torque (0.45 N.m) is a guess; nothing built or measured")
    if a.real:
        head["note"] = ("policy trained in Isaac Lab 3 + Newton with a non-ideal drive, replayed on the MuJoCo twin with one too (capstan_real.py); "
                        "every range is an estimate; the motor's continuous torque (0.45 N.m) is a guess; nothing built or measured")
        head["world"] = cr.describe(w)
    if a.hop:
        rep = dict(**head, policy=os.path.basename(a.hop), **hop(a.hop, a.video))
        path = a.out or os.path.join(OUT, f"capstan_hop{real}{KM.VARIANT}.json")
        for h in rep["hops"]:
            print(json.dumps(h), flush=True)
    else:
        rep = dict(**head, policy=os.path.basename(a.acts), clips=acts(a.acts, a.video, a.push))
        if a.push:
            rep["shoved"] = dict(sideways_N=a.push[0], for_s=a.push[1], impulse_Ns=round(a.push[0] * a.push[1], 1), when="the middle of every clip")
        if a.acts == "open":
            rep.update(policy=None, note="no policy: the clips' joint angles go straight to the motors' position loops on the MuJoCo twin; "
                                         "the motor's continuous torque (0.45 N.m) is a guess; nothing built or measured")
        path = a.out or os.path.join(OUT, f"capstan_acts_{'open' if a.acts == 'open' else 'trained'}{'_shoved' if a.push else ''}{real}{KM.VARIANT}.json")
    if a.video:
        rep["video"] = os.path.basename(a.video)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    print("wrote", os.path.relpath(path, cp.cg.HERE))


if __name__ == "__main__":
    main()
