"""A walking controller for the capstan dog's twin, and the glue that lets sim/chase's demonstration, camera and
still-image scripts run on it without changing them.

The gait is a scripted trot, not a trained policy: diagonal pairs of feet swing in turn, each foot's path is set by
inverse kinematics from the commanded forward, sideways and turning speed, and two feedback terms keep it upright (the
swing foot is placed further out in the direction the body is drifting, and the feet on the floor push the body back
level). It reads the body's speed and attitude from the simulator, as the navigation does its position. Each motor
follows its target through the same position loop and the same torque limits the twin's strength tests use. A gait
trained for this robot (on Amarel, through SLURM) would replace it; none has been trained.

    from capstan_gait import cm, ct, sc, dm, rd      # cm: sim/chase/chase_model's names, with the capstan dog's model in place of CHASE's
"""
import math
import os
import sys
import types

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(ROOT, "sim", "chase"))
import capstan_model as KM  # noqa: E402
import chase_model as _CM  # noqa: E402

# sim/chase's scripts say `cm.` for the robot model. Give them the capstan dog under the same names; nothing in sim/chase is edited.
cm = types.SimpleNamespace(**{k: v for k, v in vars(_CM).items() if not k.startswith("__")})
cm.build_spec, cm.STAND, cm.TORQUE_LIMIT, cm.sync_linkage, cm.HERE = KM.build_spec, KM.STAND, KM.TORQUE_LIMIT, KM.sync_linkage, HERE
import control as ct  # noqa: E402
import demo as dm  # noqa: E402
import render as rd  # noqa: E402
import scene as sc  # noqa: E402

for _mod in (ct, dm, rd, sc):
    _mod.cm = cm

LAY = KM._dog["layout"]
L1, L2 = LAY["thigh_mm"] / 1000.0, LAY["calf_mm"] / 1000.0
H_STAND, H_WALK = LAY["hip_height_standing_mm"] / 1000.0, LAY["hip_height_walking_mm"] / 1000.0
REACH = H_WALK + LAY["collar"][2] / 1000.0                 # abduction axis above the foot: what turns a sideways step into an abduction angle
SX = np.array([KM.SIGN[leg][0] for leg in cm.LEGS], float)      # +1 front, -1 rear
SY = np.array([KM.SIGN[leg][1] for leg in cm.LEGS], float)      # +1 left, -1 right
FOOT_X = SX * LAY["wheelbase_mm"] / 2000.0
FOLD = np.array([KM.FOLD[leg] for leg in cm.LEGS], float)       # which way each leg's hip and knee turn (capstan_model.FOLD)
FOOT_Y = SY * LAY["track_mm"] / 2000.0
PAIR = np.array([0.0 if leg in ("FR", "BL") else 0.5 for leg in cm.LEGS])
KP, KD = 150.0, 5.0                # the twin's position loop, at each motor's output (sim/capstan/capstan_twin.py)
PERIOD = 0.44                      # s for one stride (two steps)
LIFT = 0.045                       # m the swinging foot is raised
ACCEL = np.array([0.8, 0.6, 2.0])  # how fast the commanded speed may change: m/s2, m/s2, rad/s2
K_PLACE = 0.10                     # s: the swing foot lands this much further out per m/s of speed error
K_LEVEL = 0.35                     # of the tilt's height error at each hip, pushed back by the feet on the floor


def leg_ik(u, h):
    """Hip and knee angles that put the foot u ahead of the hip (towards the leg's own end of the body) and h below it."""
    d = min(math.hypot(u, h), L1 + L2 - 1e-4)
    alpha = math.atan2(u, h)
    beta = math.acos((L1 * L1 + d * d - L2 * L2) / (2 * L1 * d))
    gamma = math.acos((L2 * L2 + d * d - L1 * L1) / (2 * L2 * d))
    return alpha + beta, -(beta + gamma)


class Robot(ct.Robot):
    """The capstan dog under sim/chase's Robot interface: the same commands, arm and navigation, another way of walking."""

    def __init__(self, m, d, torque_limit=None):
        self.m, self.d = m, d
        self.ix = cm.Index(m)
        self.torque_limit = np.asarray(KM.TORQUE_LIMIT if torque_limit is None else torque_limit, float)
        self.A = KM.to_motors(m)
        self.last_action = np.zeros(12)
        self.leg_target = KM.STAND.copy()
        self.cmd = np.zeros(3)
        self.policy_on = False
        self.k = 0
        self.arm_goal = ct.ARM_STOW.copy()
        self.arm_cmd = ct.ARM_STOW.copy()
        self.tau = np.zeros(12)
        self.log = []
        self.v = np.zeros(3)               # the speed the gait is stepping at: the command, rate limited
        self.phase, self.go, self.h = 0.0, 0.0, H_STAND
        self.at_limit = 0
        self.foot, self.left, self.land = np.zeros((4, 2)), np.zeros((4, 2)), np.zeros((4, 2))     # each foot from under its hip: now, when it left the floor, where it lands
        self.swinging = [False] * 4

    # the demonstration script sets the trained policy's gains; this robot keeps its own
    kp = property(lambda self: KP, lambda self, v: None)
    kd = property(lambda self: KD, lambda self, v: None)

    def reset(self, xy=(0.0, 0.0), yaw=0.0, arm=ct.ARM_STOW):
        super().reset(xy, yaw, arm)
        self.d.qpos[self.ix.base_q + 2] = KM.STAND_Z + 0.003
        mujoco.mj_forward(self.m, self.d)
        self.v[:] = 0
        self.phase, self.go, self.h = 0.0, 0.0, H_STAND

    def gait(self):
        """Leg joint targets for this instant of the trot."""
        m, d, ix = self.m, self.d, self.ix
        dt = m.opt.timestep
        self.v += np.clip(self.cmd - self.v, -ACCEL * dt, ACCEL * dt)
        moving = bool(np.abs(self.cmd).max() > 1e-3 or np.abs(self.v).max() > 0.02)
        self.go = float(np.clip(self.go + (dt / 0.25 if moving else -dt / 0.25), 0.0, 1.0))
        self.h += float(np.clip(H_WALK - self.h, -0.08 * dt, 0.08 * dt))
        if self.go > 0.0:
            self.phase = (self.phase + dt / PERIOD) % 1.0
        q = self.quat
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, q)
        R = R.reshape(3, 3)
        vb = R.T @ d.qvel[ix.base_v:ix.base_v + 3]                       # the body's speed in its own frame
        roll, pitch = math.atan2(R[2, 1], R[2, 2]), -math.asin(max(-1.0, min(1.0, R[2, 0])))
        out = np.zeros(12)
        for i in range(4):
            p = (self.phase + PAIR[i]) % 1.0
            # how far this foot travels under the body in one stance: the body's speed there, for half a stride
            stride = np.array([self.v[0] - self.v[2] * FOOT_Y[i], self.v[1] + self.v[2] * FOOT_X[i]]) * PERIOD / 2
            if p < 0.5:                                                   # swinging forward
                s = p / 0.5
                if not self.swinging[i]:                                  # it has just left the floor: it starts from where it stood
                    self.swinging[i], self.left[i] = True, self.foot[i]
                if s < 0.75:                                              # where it will land: half a stride ahead, and further out the way the body is drifting
                    self.land[i] = 0.5 * stride + K_PLACE * (vb[:2] - self.v[:2]) * self.go
                c = min(1.0, max(0.0, (s - 0.15) / 0.7))                  # the foot is off the floor before it travels, and still when it lands
                at = self.left[i] + (self.land[i] - self.left[i]) * 0.5 * (1 - math.cos(math.pi * c))
                up = LIFT * self.go * math.sin(math.pi * s)
                level = 0.0
            else:                                                         # on the floor, pushing back from where it landed
                s = (p - 0.5) / 0.5
                if self.swinging[i]:
                    self.swinging[i], self.land[i] = False, self.foot[i]
                at = self.land[i] - stride * s
                up = 0.0
                level = K_LEVEL * (FOOT_X[i] * pitch - FOOT_Y[i] * roll)        # pitch: nose down positive; a low corner's leg lengthens, a high one's gives
            h = self.h - up + level
            hip, knee = leg_ik(FOLD[i] * at[0], h)
            self.foot[i] = at
            out[3 * i:3 * i + 3] = [math.atan2(at[1], REACH), hip, knee]
        return out

    def step(self):
        m, d, ix = self.m, self.d, self.ix
        before = self.leg_target.copy()
        if self.policy_on:
            self.leg_target = self.gait()
        else:
            self.v[:] = 0
            self.go, self.phase, self.h = 0.0, 0.0, H_STAND
            self.foot[:], self.left[:], self.land[:] = 0.0, 0.0, 0.0
            self.swinging = [False] * 4
        rate = np.clip((self.leg_target - before) / m.opt.timestep, -12.0, 12.0)       # the target's own speed: the loop damps the error, not the motion
        tau = KP * (self.A @ (self.leg_target - d.qpos[ix.leg_q])) + KD * (self.A @ (rate - d.qvel[ix.leg_v]))
        self.tau = np.clip(tau, -self.torque_limit, self.torque_limit)
        self.at_limit += int((np.abs(tau) >= self.torque_limit).any())
        d.ctrl[ix.leg_u] = self.tau
        step = ct.ARM_SPEED * m.opt.timestep
        self.arm_cmd += np.clip(self.arm_goal - self.arm_cmd, -step, step)
        d.ctrl[ix.arm_u] = np.clip(self.arm_cmd, ix.arm_range[:, 0], ix.arm_range[:, 1])
        mujoco.mj_step(m, d)
        self.k += 1


ct.Robot = Robot
