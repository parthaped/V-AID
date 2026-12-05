"""The capstan dog's leg motors as one Isaac Lab actuator model.

A stock actuator model drives each joint by itself. This robot's knee motor sits in the carriage beside the hip motor
and sets the shank's angle to the carriage through a crank and a rod, so it turns hip + knee, and its torque comes
out at both joints. For every leg, with q the joint angles and u the motors' torques at their outputs:

    abduction motor   follows q_collar                 torque at the collar joint  u_a
    hip motor         follows q_hip                    torque at the hip joint     u_h + u_k
    knee motor        follows q_hip + q_knee           torque at the knee joint    u_k

Each motor has its own position loop (the twin's: sim/capstan/capstan_gait.py) and its own limit: its peak torque,
falling in a straight line from the stall torque to nothing at its no-load speed (the DC-motor line Isaac Lab's
DCMotor uses, here on the motor's own speed). Two more things a plain tree of the robot cannot hold are added at the
joints: the helper spring at each knee, and the stop on hip + knee (the knee drum's travel).

With cfg.real set (the Capstan-*-Real tasks) the drive is not ideal. Every robot draws its own drive at each reset,
inside the ranges given, and the policy has to work on all of them:

    latency       the target a motor follows is the one sent 0 to 3 physics steps ago (0 to 15 ms: computing, the
                  CAN bus, the driver's loop)
    friction      each motor's output drags: a constant torque against its motion (bearings, cogging and the rope
                  bending round its drums, times the ratio) and a damping torque that grows with its speed
    rope          the encoder is on the motor, the load is on the far side of the rope. Three things separate them:
                    slack     lost motion once a rope has bedded in or lost preload (creep): inside it the motor
                              does not hold the joint at all
                    stretch   the rope is a stiff spring, so the joint lags the motor by torque / stiffness
                    zero      the joint's zero is wherever the rope was last tensioned: a fixed error
                  The position loop and the policy both see the motor's side (pos_error below), as on the robot.
    motor         it gives a share of the torque it is asked for (winding, magnet and current-sense tolerance),
                  with a little ripple, its no-load speed falls with the battery, and the loop gains are not exact
"""
from __future__ import annotations

from dataclasses import MISSING

import torch

from isaaclab.actuators import IdealPDActuator, IdealPDActuatorCfg
from isaaclab.utils import configclass

KINDS = ("collar", "hip", "knee")


class CapstanLegs(IdealPDActuator):
    cfg: "CapstanLegsCfg"
    last = None                       # the robot's one actuator group, so a reward term can read the motors' own torques

    def __init__(self, cfg, *args, **kwargs):
        super().__init__(cfg, *args, **kwargs)
        names = list(self.joint_names)
        dev = self.computed_effort.device
        legs = sorted({n.split("_")[0] for n in names})
        assert len(names) == 3 * len(legs), f"expected collar, hip and knee joints for each leg, got {names}"
        pick = lambda kind: torch.tensor([names.index(f"{leg}_{kind}_joint") for leg in legs], device=dev, dtype=torch.long)   # noqa: E731
        self._a, self._h, self._k = pick("collar"), pick("hip"), pick("knee")
        self._n = n = len(names)
        self._E = E = self.computed_effort.shape[0]
        self._dev = dev
        self._peak, self._stall, self._no_load = self.per_motor(cfg.peak), self.per_motor(cfg.stall), self.per_motor(cfg.no_load)
        self._kp, self._kd = float(cfg.stiffness), float(cfg.damping)
        self.continuous = self.per_motor(cfg.continuous)                # N.m each motor can hold for good (an estimate)
        self.motor_effort = torch.zeros_like(self.computed_effort)      # what each motor was asked for on the last physics step
        self.motor_speed = torch.zeros_like(self.computed_effort)       # and how fast its output was turning, rad/s
        # the drive each robot has; these values are the ideal drive, and sample() draws real ones
        self.real = cfg.real
        self.strength = torch.ones(E, n, device=dev)
        self.speed = torch.ones(E, 1, device=dev)
        self.kp_scale, self.kd_scale = torch.ones(E, 1, device=dev), torch.ones(E, 1, device=dev)
        self.coulomb, self.viscous = torch.zeros(E, n, device=dev), torch.zeros(E, n, device=dev)
        self.slack, self.zero, self.give = torch.zeros(E, n, device=dev), torch.zeros(E, n, device=dev), torch.zeros(E, n, device=dev)
        self.delay = torch.zeros(E, device=dev, dtype=torch.long)
        self.pos_error = torch.zeros(E, n, device=dev)                  # what the encoders read minus the joints' true angles, as joint angles
        self._rope = torch.zeros(E, n, device=dev)                      # torque each rope carried on the last step (motor order)
        self._sent = None                                               # the last targets, newest first
        self._fresh = torch.ones(E, device=dev, dtype=torch.bool)
        self._rows = torch.arange(E, device=dev)
        self._reset_seen = False
        if self.real is not None:
            self.sample(None)
        CapstanLegs.last = self
        print(f"[capstan] actuator over {n} joints {names}; hip + knee coupled for legs {legs}; peaks {cfg.peak}; "
              f"{'real drive ' + str(self.real) if self.real is not None else 'ideal drive'}", flush=True)

    def per_motor(self, values, lo_hi=None, rows=None):
        """A value for each motor from {collar, hip, knee: value}. With rows, a random draw for each of those robots
        from {kind: (low, high)} (or one (low, high) for every kind)."""
        if rows is None:
            out = torch.zeros(self._n, device=self._dev)
            for idx, kind in ((self._a, "collar"), (self._h, "hip"), (self._k, "knee")):
                out[idx] = float(values[kind])
            return out
        out = torch.zeros(rows, self._n, device=self._dev)
        for idx, kind in ((self._a, "collar"), (self._h, "hip"), (self._k, "knee")):
            lo, hi = values[kind] if isinstance(values, dict) else values
            out[:, idx] = lo + (hi - lo) * torch.rand(rows, len(idx), device=self._dev)
        return out

    def sample(self, env_ids):
        """Draw a drive for these robots (all of them for None)."""
        r = self.real
        ids = self._rows if env_ids is None or isinstance(env_ids, slice) else torch.as_tensor(env_ids, device=self._dev, dtype=torch.long)
        m = len(ids)
        if m == 0:
            return
        one = lambda lo_hi: lo_hi[0] + (lo_hi[1] - lo_hi[0]) * torch.rand(m, 1, device=self._dev)   # noqa: E731
        self.strength[ids] = self.per_motor(r["strength"], rows=m)
        self.speed[ids] = one(r["no_load"])
        self.kp_scale[ids], self.kd_scale[ids] = one(r["kp"]), one(r["kd"])
        self.coulomb[ids] = self.per_motor(r["coulomb"], rows=m)
        self.viscous[ids] = self.per_motor(r["viscous"], rows=m)
        self.slack[ids] = self.per_motor(r["slack"], rows=m)
        self.zero[ids] = self.per_motor(r["zero"], rows=m)
        self.give[ids] = 1.0 / self.per_motor(r["stiffness"], rows=m)
        self.delay[ids] = torch.randint(int(r["delay_steps"][0]), int(r["delay_steps"][1]) + 1, (m,), device=self._dev)

    def reset(self, env_ids=None, *args, **kwargs):
        if env_ids is not None and not isinstance(env_ids, (slice, torch.Tensor, list, tuple)):
            env_ids = torch.as_tensor(env_ids.numpy() if hasattr(env_ids, "numpy") else list(env_ids), device=self._dev, dtype=torch.long)
        if not self._reset_seen:
            self._reset_seen = True
            print(f"[capstan] actuator reset is called (first with {type(env_ids).__name__}): each robot draws a new drive at each reset", flush=True)
        ids = slice(None) if env_ids is None else env_ids
        self._fresh[ids] = True
        self._rope[ids] = 0.0
        self.pos_error[ids] = 0.0
        if self.real is not None:
            self.sample(env_ids)

    def _to_motors(self, x):
        """Joint angles or speeds to what the motors turn through: the knee motor turns hip + knee."""
        y = x.clone()
        y[:, self._k] = x[:, self._h] + x[:, self._k]
        return y

    def _from_motors(self, x):
        """Motor angles back to joint angles: the knee joint is the knee motor's angle less the hip motor's."""
        y = x.clone()
        y[:, self._k] = x[:, self._k] - x[:, self._h]
        return y

    def _to_joints(self, m):
        """Motor torques to joint torques: the hip joint carries both motors."""
        t = m.clone()
        t[:, self._h] = m[:, self._h] + m[:, self._k]
        return t

    def compute(self, control_action, joint_pos, joint_vel):
        q, qd = joint_pos, joint_vel
        q_t = control_action.joint_positions if control_action.joint_positions is not None else q
        qd_t = control_action.joint_velocities if control_action.joint_velocities is not None else torch.zeros_like(qd)
        w = self._to_motors(qd)                                         # each motor's own speed at its output
        if self.real is None:
            u = self._kp * self._to_motors(q_t - q) + self._kd * (self._to_motors(qd_t) - w)
            no_load = self._no_load
        else:
            # latency: follow the target sent `delay` physics steps ago
            depth = int(self.real["delay_steps"][1]) + 1
            if self._sent is None:
                self._sent = q_t.unsqueeze(0).repeat(depth, 1, 1)
            self._sent = torch.roll(self._sent, 1, dims=0)
            self._sent[0] = q_t
            if self._fresh.any():
                self._sent[:, self._fresh] = q_t[self._fresh]
                self._fresh[:] = False
            q_t = self._sent[self.delay, self._rows]
            # the rope: the motor's side of it is ahead of the joint by the zero error and the stretch, and free inside the slack
            e = self._to_motors(q_t - q) - self.zero - self.give * self._rope
            half = 0.5 * self.slack
            grip = torch.sign(e) * torch.relu(e.abs() - half)
            held = torch.where(half > 1.0e-6, torch.clamp(e.abs() / half.clamp(min=1.0e-6), max=1.0), torch.ones_like(e))
            u = self._kp * self.kp_scale * grip + self._kd * self.kd_scale * (self._to_motors(qd_t) - w) * held
            self.pos_error = self._from_motors(self.zero + self.give * self._rope + torch.sign(e) * torch.minimum(e.abs(), half))
            no_load = self._no_load * self.speed
        if control_action.joint_efforts is not None:
            u = u + control_action.joint_efforts
        hi = torch.clamp(self._stall * (1.0 - w / no_load), max=self._peak)
        lo = torch.clamp(self._stall * (-1.0 - w / no_load), min=-self._peak)
        u_c = torch.max(torch.min(u, hi), lo)
        self.motor_effort = u_c
        self.motor_speed = w
        if self.real is None:
            out = u_c
        else:
            ripple = 1.0 + float(self.real["ripple"]) * (2.0 * torch.rand_like(u_c) - 1.0)
            out = self.strength * ripple * u_c - self.coulomb * torch.tanh(w / 0.05) - self.viscous * w
            self._rope = out
        tau = self._to_joints(out)
        tau[:, self._k] += self.cfg.knee_spring_stiffness * (self.cfg.knee_spring_ref - q[:, self._k])
        s, sd = q[:, self._h] + q[:, self._k], qd[:, self._h] + qd[:, self._k]
        s_lo, s_hi = self.cfg.shank_range
        below, above = torch.relu(s_lo - s), torch.relu(s - s_hi)
        stop = self.cfg.stop_stiffness * (below - above) - self.cfg.stop_damping * sd * ((below > 0) | (above > 0))
        tau[:, self._h] += stop
        tau[:, self._k] += stop
        self.computed_effort[:] = self._to_joints(u)
        self.applied_effort[:] = tau
        control_action.joint_efforts = tau
        control_action.joint_positions = None
        control_action.joint_velocities = None
        return control_action


# The real drive's ranges. Estimates, none measured: nothing is built.
#   friction    0.02 N.m of drag at a 5008 motor is 0.24 N.m behind 12:1 and 0.42 N.m behind 21:1
#   slack       1 mm of slack rope is 0.009 rad on a hip or knee drum (217 mm) and 0.017 rad on an abduction drum
#   stiffness   1 mm Dyneema DM20 rope, about 36 kN per unit of strain when worked in; 0.1 m of it a side on a 217 mm
#               drum is about 8,500 N.m/rad with both ropes tight, half with one slack, a third while new
REAL = dict(
    delay_steps=(0, 3),
    coulomb={"collar": (0.0, 0.25), "hip": (0.0, 0.45), "knee": (0.0, 0.45)},        # N.m at the output
    viscous={"collar": (0.0, 0.15), "hip": (0.0, 0.30), "knee": (0.0, 0.30)},        # N.m.s/rad at the output
    slack={"collar": (0.0, 0.015), "hip": (0.0, 0.010), "knee": (0.0, 0.010)},       # rad of lost motion
    zero=(-0.02, 0.02),                                                              # rad
    stiffness={"collar": (1200.0, 5500.0), "hip": (2000.0, 9000.0), "knee": (2000.0, 9000.0)},   # N.m/rad
    strength=(0.85, 1.05), ripple=0.03, no_load=(0.85, 1.0), kp=(0.9, 1.1), kd=(0.9, 1.1),
)


@configclass
class CapstanLegsCfg(IdealPDActuatorCfg):
    class_type: type = CapstanLegs
    peak: dict = MISSING              # N.m at each motor's output: collar, hip, knee
    stall: dict = MISSING             # N.m, where the DC-motor line starts at zero speed
    no_load: dict = MISSING           # rad/s at each motor's output
    continuous: dict = MISSING        # N.m at each motor's output it can hold without overheating (estimated)
    knee_spring_stiffness: float = 0.0
    knee_spring_ref: float = 0.0
    shank_range: tuple = (-3.14, 3.14)
    stop_stiffness: float = 300.0     # N.m/rad once hip + knee leaves the knee drum's travel
    stop_damping: float = 5.0
    real: dict | None = None          # the ranges of a real drive (REAL above); None is the ideal drive
    # the joints' own limits are not what limits this robot: the motors' are, above
    actuator_effort_limit: float = 80.0
    actuator_velocity_limit: float = 100.0
    friction: float = 0.0
