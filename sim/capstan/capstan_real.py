"""The capstan dog's twin with the drive and the world as they will really be, and a test of a trained policy on it.

    .venv/Scripts/python sim/capstan/capstan_real.py --policy sim/policies/kbr_trote2_1r_policy.pt
    .venv/Scripts/python sim/capstan/capstan_real.py --policy ... --history 5 --video docs/chase-dog/capstan_real.mp4

capstan_policy.py replays a gait with ideal drives, on a floor of friction 1, in a vacuum, reading the body's speed
from the simulator. This file takes each of those away:

    sensing      the policy gets no body speed: only what an IMU and the motor encoders give (turn rate, the direction
                 of gravity, joint angles and speeds), with the noise it was trained under. The joint angles are the
                 encoders': on the motor's side of the rope, so off by the zero error, the stretch and the slack
    latency      a target reaches its motor 0 to 15 ms after the policy set it
    the rope     slack (lost motion when the torque changes sign), stretch (the joint lags by torque / stiffness), and
                 a zero that is off by up to 0.02 rad. Stretch is the rope's steady deflection, not a spring with its
                 own motion; creep is what the slack and zero ranges stand for between two tensionings
    friction     dry and viscous drag at each motor's output. Here it is MuJoCo's own joint and tendon friction, which
                 sticks at rest; training used a smooth curve. A drive that hunts when standing shows up here
    the motor    torque falls with speed to nothing at the no-load speed; each motor 0.85 to 1.05 of its rated
                 strength, with 3 % ripple
    the world    floor friction 0.4 to 1.0, air (density and viscosity on: a fraction of a newton at these speeds),
                 a body 0.9 to 1.25 of its drawn mass, shoves

The ranges are the ones the policy was trained over, read from train/capstan/capstan_actuator.py so the two cannot
drift apart. They are estimates. Nothing is built and nothing here is measured on hardware.
"""
import argparse
import ast
import json
import math
import os
import sys
from collections import deque

import mujoco
import numpy as np
import torch

import capstan_policy as cp
from capstan_policy import cg, cm, ct, KM

TRAIN_DT = 0.005                                    # the physics step the drive ran at in training: latency is counted in these
KINDS = ("collar", "hip", "knee")
NOISE = dict(ang_vel=0.2, gravity=0.05, joint_pos=0.01, joint_vel=1.5)     # uniform, as in training


def ranges():
    """REAL from the training actuator, without importing Isaac Lab."""
    with open(os.path.join(cg.HERE, "train", "capstan", "capstan_actuator.py"), encoding="utf-8") as f:
        for node in ast.parse(f.read()).body:
            if isinstance(node, ast.Assign) and getattr(node.targets[0], "id", "") == "REAL":
                return {k.arg: ast.literal_eval(k.value) for k in node.value.keywords}
    raise RuntimeError("REAL not found")


REAL = ranges()
with open(os.path.join(cg.HERE, "train", "capstan" + KM.VARIANT, "model.json"), encoding="utf-8") as _f:
    _model = json.load(_f)
STALL = np.array([_model["stall_Nm"][k] for k in KINDS] * 4)
NO_LOAD = np.array([_model["no_load_rad_s"][k] for k in KINDS] * 4)


def world(name="typical", seed=None, **over):
    """One drive and one floor. at: 0 the best end of every range, 1 the worst, 0.5 the middle; seed: drawn like training."""
    rng = np.random.default_rng(None if seed is None else 7919 * seed + 11)
    at = {"ideal": None, "fresh": 0.0, "typical": 0.5, "worn": 1.0}.get(name, 0.5)

    def per_motor(spec, worst_high=True):
        out = np.zeros(12)
        for j, k in enumerate(KINDS):
            lo, hi = spec[k] if isinstance(spec, dict) else spec
            for leg in range(4):
                u = rng.random() if seed is not None else (at if worst_high else 1.0 - at)
                out[3 * leg + j] = lo + (hi - lo) * u
        return out

    def one(lo_hi, worst_high=True):
        u = rng.random() if seed is not None else (at if worst_high else 1.0 - at)
        return float(lo_hi[0] + (lo_hi[1] - lo_hi[0]) * u)

    if at is None and seed is None:
        w = dict(name=name, mu=1.0, air=False, mass_scale=1.0, delay_s=0.0, coulomb=np.zeros(12), viscous=np.zeros(12), slack=np.zeros(12),
                 zero=np.zeros(12), give=np.zeros(12), strength=np.ones(12), ripple=0.0, speed=1.0, kp=1.0, kd=1.0, noise=False, friction="stick")
    else:
        zero = per_motor(REAL["zero"])
        if seed is None:                                                  # off by the same share of the range, signs alternating leg to leg
            zero = REAL["zero"][1] * at * np.array([1, -1, 1, -1, 1, -1, -1, 1, -1, 1, -1, 1], float)
        w = dict(name=name, mu=one((1.0, 0.4)) if seed is None else float(rng.uniform(0.4, 1.0)), air=True,
                 mass_scale=one((0.9, 1.25)) if seed is not None else (1.0, 1.0, 1.25)[int(round(2 * at))],
                 delay_s=TRAIN_DT * (int(rng.integers(REAL["delay_steps"][0], REAL["delay_steps"][1] + 1)) if seed is not None
                                     else round(REAL["delay_steps"][0] + at * (REAL["delay_steps"][1] - REAL["delay_steps"][0]))),
                 coulomb=per_motor(REAL["coulomb"]), viscous=per_motor(REAL["viscous"]), slack=per_motor(REAL["slack"]), zero=zero,
                 give=1.0 / per_motor(REAL["stiffness"], worst_high=False), strength=per_motor(REAL["strength"], worst_high=False),
                 ripple=float(REAL["ripple"]), speed=one(REAL["no_load"], worst_high=False), kp=one(REAL["kp"], worst_high=False),
                 kd=one(REAL["kd"], worst_high=False), noise=True, friction="stick")
        if seed is not None:
            w["name"] = f"random {seed}"
    w.update(over)
    w["seed"] = 0 if seed is None else int(seed)
    return w


def describe(w):
    """A world as plain numbers for the report."""
    m = lambda a: [round(float(np.asarray(a).reshape(4, 3)[:, j].mean()), 4) for j in range(3)]     # noqa: E731
    return dict(floor_friction=round(w["mu"], 2), air=w["air"], body_mass_scale=round(w["mass_scale"], 2), latency_ms=round(1000 * w["delay_s"], 1),
                dry_friction_Nm=m(w["coulomb"]), viscous_Nm_s_rad=m(w["viscous"]), slack_rad=m(w["slack"]),
                zero_error_rad_abs=m(np.abs(w["zero"])), rope_stiffness_Nm_rad=[round(1 / g) if g > 0 else None for g in np.asarray(w["give"]).reshape(4, 3).mean(0)],
                motor_strength=m(w["strength"]), ripple=w["ripple"], no_load_speed_scale=round(w["speed"], 3), kp_scale=round(w["kp"], 3),
                kd_scale=round(w["kd"], 3), sensor_noise=w["noise"], friction_model=w["friction"])


def apply(m, w):
    """Put a world into a compiled twin: floor and feet, air, body mass, the drives' friction."""
    floor = m.geom("floor").id
    for g in [floor] + [m.geom(f"{leg}_foot_link").id for leg in cm.LEGS]:
        m.geom_friction[g, 0] = w["mu"]
    if w["air"]:
        m.opt.density, m.opt.viscosity = 1.2, 1.8e-5
    spring = float(os.environ.get("CAPSTAN_SPRING", "1"))              # a what-if, not the drawn robot: knee springs this many times as strong
    if spring != 1.0:
        for leg in cm.LEGS:
            m.tendon_stiffness[m.tendon(f"{leg}_knee_cord").id] *= spring
    base = m.jnt_bodyid[m.joint("base_joint").id]
    m.body_mass[base] *= w["mass_scale"]
    m.body_inertia[base] *= w["mass_scale"]
    if w["friction"] == "stick":
        for i, leg in enumerate(cm.LEGS):
            for j, kind in enumerate(("collar", "hip")):
                dof = m.joint(f"{leg}_{kind}_joint").dofadr[0]
                m.dof_frictionloss[dof] = w["coulomb"][3 * i + j]
                m.dof_damping[dof] += w["viscous"][3 * i + j]
            t = m.tendon(f"{leg}_shank").id                            # the knee motor turns hip + knee: its drag is on that sum
            m.tendon_frictionloss[t] = w["coulomb"][3 * i + 2]
            m.tendon_damping[t] += w["viscous"][3 * i + 2]


class RealRobot(cp.PolicyRobot):
    """The twin on a trained policy, with a real drive between the policy and the joints."""

    def __init__(self, m, d, policy, w, history=0, base_velocity=False):
        super().__init__(m, d, policy)
        self.w, self.history, self.base_velocity = w, int(history), base_velocity
        self.rng = np.random.default_rng(1000 + w["seed"])
        self.Ainv = np.linalg.inv(self.A)
        self.depth = int(round(w["delay_s"] / m.opt.timestep))
        self.sent = deque(maxlen=self.depth + 1)
        self.rope, self.pos_error = np.zeros(12), np.zeros(12)
        self.terms = None                                              # each observation term's last `history` values
        self.base = m.jnt_bodyid[m.joint("base_joint").id]
        self.clamped = 0
        hz = float(os.environ.get("CAPSTAN_CLOCK", "0"))              # a policy trained to the trot clock (rewards.py GAIT_HZ) reads the stride cycle's phase
        if hz > 0.0:
            self.extra = lambda: [math.sin(2.0 * math.pi * hz * self.d.time), math.cos(2.0 * math.pi * hz * self.d.time)]

    def reset(self, *a, **k):
        super().reset(*a, **k)
        self.sent.clear()
        self.rope[:], self.pos_error[:] = 0.0, 0.0
        self.terms = None

    def noise(self, n, size):
        return self.rng.uniform(-n, n, size) if self.w["noise"] else 0.0

    def observe(self):
        d, ix, q = self.d, self.ix, self.quat
        terms = [d.qvel[ix.base_v + 3:ix.base_v + 6] + self.noise(NOISE["ang_vel"], 3),
                 ct.quat_rotate_inverse(q, np.array([0.0, 0.0, -1.0])) + self.noise(NOISE["gravity"], 3), np.array(self.cmd, float),
                 (d.qpos[ix.leg_q] + self.pos_error - cp.WALK)[cp.LAB3_FROM_MJCF] + self.noise(NOISE["joint_pos"], 12),
                 d.qvel[ix.leg_v][cp.LAB3_FROM_MJCF] + self.noise(NOISE["joint_vel"], 12), np.array(self.last_action, float)]
        if self.base_velocity:
            terms.insert(0, ct.quat_rotate_inverse(q, d.qvel[ix.base_v:ix.base_v + 3]) + self.noise(0.1, 3))
        if self.extra is not None:
            terms.append(np.asarray(self.extra(), float))
        if not self.history:
            return np.concatenate(terms)
        if self.terms is None:                                         # as Isaac Lab does at a reset: the history starts full of the first reading
            self.terms = [deque([t] * self.history, maxlen=self.history) for t in terms]
        else:
            for buf, t in zip(self.terms, terms):
                buf.append(t)
        return np.concatenate([np.concatenate(list(buf)) for buf in self.terms])       # term by term, oldest first

    def step(self):
        m, d, ix, w = self.m, self.d, self.ix, self.w
        if self.policy_on and self.k % cp.DECIMATION == 0:
            with torch.no_grad():
                act = self.policy(torch.from_numpy(self.observe().astype(np.float32))[None]).numpy()[0]
            self.last_action = act
            self.leg_target = cp.WALK + cp.ACTION_SCALE * act[cp.MJCF_FROM_LAB3]
        self.sent.append(np.array(self.leg_target, float))
        target = self.sent[0]                                          # what was sent `depth` steps ago
        speed = self.A @ d.qvel[ix.leg_v]                              # each motor's speed at its output
        e = self.A @ (target - d.qpos[ix.leg_q]) - w["zero"] - w["give"] * self.rope
        half = 0.5 * w["slack"]
        grip = np.sign(e) * np.maximum(np.abs(e) - half, 0.0)
        held = np.where(half > 1e-6, np.minimum(np.abs(e) / np.maximum(half, 1e-6), 1.0), 1.0)
        u = cg.KP * w["kp"] * grip - cg.KD * w["kd"] * speed * held
        self.pos_error = self.Ainv @ (w["zero"] + w["give"] * self.rope + np.sign(e) * np.minimum(np.abs(e), half))
        no_load = NO_LOAD * w["speed"]
        hi = np.minimum(STALL * (1.0 - speed / no_load), self.torque_limit)
        lo = np.maximum(STALL * (-1.0 - speed / no_load), -self.torque_limit)
        u_c = np.maximum(np.minimum(u, hi), lo)
        self.at_limit += int(((u > hi) | (u < lo)).any())
        self.tau = u_c                                                 # what the motor is asked for: its heat goes with this
        out = w["strength"] * (1.0 + w["ripple"] * self.rng.uniform(-1.0, 1.0, 12)) * u_c
        drag = w["coulomb"] * np.tanh(speed / 0.05) + w["viscous"] * speed
        self.rope = out - drag
        d.ctrl[ix.leg_u] = out if w["friction"] == "stick" else out - drag
        step = ct.ARM_SPEED * m.opt.timestep
        self.arm_cmd += np.clip(self.arm_goal - self.arm_cmd, -step, step)
        d.ctrl[ix.arm_u] = np.clip(self.arm_cmd, ix.arm_range[:, 0], ix.arm_range[:, 1])
        mujoco.mj_step(m, d)
        self.k += 1


def maker(w, history=0, base_velocity=False):
    """A factory for capstan_policy.run and capstan_tricks: the twin in world w."""
    def make(policy, tiles=False):
        m = cp.model(tiles)
        apply(m, w)
        d = mujoco.MjData(m)
        return m, d, RealRobot(m, d, policy, w, history, base_velocity)
    return make


CASES = {"stand": (0.0, 0.0, 0.0), "forward_0.2": (0.2, 0.0, 0.0), "forward_0.4": (0.4, 0.0, 0.0), "forward_0.6": (0.6, 0.0, 0.0),
         "back_0.3": (-0.3, 0.0, 0.0), "sideways_0.2": (0.0, 0.2, 0.0), "turn_0.6_rad_s": (0.0, 0.0, 0.6), "forward_0.4_and_turn_0.4": (0.4, 0.0, 0.4)}
SHOVE = dict(at_s=5.0, for_s=0.1, newtons=(0.0, 70.0, 0.0))        # 7 N.s sideways: about the 0.4 m/s knock training gave
LIMITS = dict(speed_error_m_s=0.06, speed_error_share=0.15, turn_error_share=0.25, tilt_deg=10.0, stand_drift_m_s=0.03,
              at_limit_share=0.05)       # at its limit: asked for more than the torque it has at that speed (the line to the no-load speed, not only the peak)


def judge(name, cmd, r, seconds=6.0):
    """Why a run fails (it fell, it does not go where it is told, it tilts), and what to watch (motors at their limit or
    over the continuous torque we estimate: not failures of the gait, but of how long the drive could keep it up)."""
    if r.get("fell"):
        return ["fell"], []
    bad, watch = [], []
    lin = float(np.hypot(cmd[0], cmd[1]))
    if lin > 0 and cmd[2]:                                             # speed is measured start to end in a straight line: on an arc that is the chord
        half = 0.5 * abs(cmd[2]) * seconds
        lin *= abs(np.sin(half) / half)
    if lin > 0 and abs(r["speed_m_s"] - lin) > max(LIMITS["speed_error_m_s"], LIMITS["speed_error_share"] * lin):
        bad.append(f"speed {r['speed_m_s']} for {lin:.3f}")
    if lin == 0 and cmd[2] == 0 and r["speed_m_s"] > LIMITS["stand_drift_m_s"]:
        bad.append(f"drifts {r['speed_m_s']} m/s standing")
    if cmd[2] and abs(np.radians(r["turn_deg_s"]) - cmd[2]) > LIMITS["turn_error_share"] * abs(cmd[2]):
        bad.append(f"turn {r['turn_deg_s']} deg/s for {np.degrees(cmd[2]):.0f}")
    if r["max_tilt_deg"] > LIMITS["tilt_deg"]:
        bad.append(f"tilt {r['max_tilt_deg']} deg")
    if r["share_of_time_a_motor_is_at_its_limit"] > LIMITS["at_limit_share"]:
        watch.append(f"at limit {100 * r['share_of_time_a_motor_is_at_its_limit']:.1f} %")
    hot = max(r[k]["rms_over_continuous"] for k in ("abduction", "hip", "knee"))
    if hot > 1.0:
        watch.append(f"RMS torque {hot} of continuous")
    return bad, watch


def worlds(n_random):
    return ([world("ideal"), world("fresh"), world("typical"), world("typical, slippery floor", mu=0.4), world("typical, smooth friction", friction="smooth"),
             world("worn")] + [world(seed=s) for s in range(1, n_random + 1)])


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--policy", required=True)
    ap.add_argument("--history", type=int, default=0, help="steps of history the policy was trained with (Capstan-Walk-Real-H: 5)")
    ap.add_argument("--base-velocity", action="store_true", help="the policy was trained seeing the body's speed (the 48-number ones)")
    ap.add_argument("--random", type=int, default=4, help="how many randomly drawn worlds to add")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--only", default=None, help="comma list of world names to run")
    ap.add_argument("--video", default=None)
    ap.add_argument("--video-world", default="typical")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    tag = os.path.basename(a.policy).replace("_policy.pt", "")
    out = a.out or os.path.join(cp.OUT, f"capstan_real_{tag}.json")
    rep = dict(robot="capstan dog, fifth draft (21:1 hip and knee), knees " + ("all back" if KM.KNEES_BACK else "mirrored"), policy=os.path.basename(a.policy),
               note="policy trained in Isaac Lab 3 + Newton, replayed on the MuJoCo twin with a non-ideal drive and world (sim/capstan/capstan_real.py); "
                    "every range is an estimate; the motor's continuous torque (0.45 N.m) is a guess; nothing built or measured",
               limits=LIMITS, shove=SHOVE, worlds={})
    failures, runs, watched = [], 0, 0
    for w in worlds(a.random):
        if a.only and w["name"] not in a.only.split(","):
            continue
        make = maker(w, a.history, a.base_velocity)
        entry = dict(world=describe(w), cases={})
        for name, cmd in CASES.items():
            r = cp.run(a.policy, cmd, seconds=a.seconds, make=make)
            r["fails"], r["watch"] = judge(name, cmd, r, a.seconds - 2.0)
            entry["cases"][name] = r
        r = cp.run(a.policy, (0.4, 0.0, 0.0), seconds=a.seconds + 2.0, make=make, push=(SHOVE["at_s"], SHOVE["newtons"], SHOVE["for_s"]))
        r["fails"], r["watch"] = judge("shoved", (0.4, 0.0, 0.0), r)
        entry["cases"]["forward_0.4_shoved"] = r
        rep["worlds"][w["name"]] = entry
        bad = {k: v["fails"] for k, v in entry["cases"].items() if v["fails"]}
        runs += len(entry["cases"])
        failures += [f"{w['name']}: {k}: {', '.join(v)}" for k, v in bad.items()]
        watched += sum(1 for v in entry["cases"].values() if v["watch"])
        f4 = entry["cases"]["forward_0.4"]
        line = "fell" if f4.get("fell") else (f"0.4 -> {f4['speed_m_s']} m/s, tilt {f4['max_tilt_deg']}, rock {f4['smoothness']['body_roll_pitch_rate_rms_deg_s']} deg/s, "
                                               f"a/h/k {f4['abduction']['rms_over_continuous']}/{f4['hip']['rms_over_continuous']}/{f4['knee']['rms_over_continuous']}, "
                                               f"limit {100 * f4['share_of_time_a_motor_is_at_its_limit']:.1f} %")
        print(f"{w['name']:28s} mu {w['mu']:.2f} delay {1000 * w['delay_s']:4.1f} ms | {line} | fails {len(bad)}: {'; '.join(k + ' (' + ', '.join(v) + ')' for k, v in bad.items())}", flush=True)
    rep["summary"] = dict(runs=runs, failed=len(failures), failures=failures, runs_with_a_motor_over_its_limits=watched)
    if a.video:
        w = next(x for x in worlds(a.random) if x["name"] == a.video_world)
        rep["video"] = dict(file=os.path.basename(a.video), world=w["name"], **cp.video(a.policy, a.video, make=maker(w, a.history, a.base_velocity),
                            notes=("All four knees point back. Gait trained in Isaac Lab + Newton on Rutgers Amarel, replayed in MuJoCo, in real time." if KM.KNEES_BACK else
                                   "Gait trained in Isaac Lab + Newton on Rutgers Amarel, replayed in MuJoCo, in real time.",
                                   f"Simulated: {1000 * w['delay_s']:.0f} ms latency, rope slack and stretch, drive friction, sensor noise, floor friction {w['mu']:.1f}, air. "
                                   "No body-speed sensor. All estimates: nothing is built.")))
    with open(out, "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    print(f"{runs} runs, {len(failures)} failed, {watched} with a motor at its limit over 5 % of the time or over its continuous torque; wrote {out}")


if __name__ == "__main__":
    main()
