"""The five clips for the Round I deck, rendered from one recorded physics run (sim/chase/demo.py).

    .venv/Scripts/python sim/chase/shots.py --stills          # one test frame per shot, half size
    .venv/Scripts/python sim/chase/shots.py                   # all clips, 1920 x 1080
    .venv/Scripts/python sim/chase/shots.py --only grab

Clips (docs/assignments/round1/media/): request.mp4, go.mp4, grab.mp4, identify.mp4, bring.mp4, and full.mp4
(all five in order, joined by --join). Each frame is a recorded simulator state. The speed of each clip is printed
on it. The dialogue bubbles are drawn on top: speech is not simulated, and the note on every frame says so.
"""
import argparse
import os
import sys

import mujoco
import numpy as np
from PIL import Image, ImageDraw

import chase_model as cm
import render as rd
import scene as sc

OUT = os.path.join(cm.ROOT, "docs", "assignments", "round1", "media")
SCARLET = (204, 0, 51)
INK = (24, 26, 30)
NOTE = "MuJoCo physics simulation: trained walking policy, built-joint torque limits, friction grasp. Perception and speech are not simulated."
ASK = "CHASE, please bring me my medicine."
ANSWER = "On it, {name}. It was last on the side table."
DELIVERED = "Your medicine is on the table, {name}."


# the opening two-shot: look-at point, distance and azimuth at the start and the end of the clip
REQ_LOOK = ([2.25, -0.30, 0.80], [2.30, -0.30, 0.80])
REQ_DIST = (5.0, 4.75)
REQ_AZ = (55, 56)
REQ_EL = -8


def ease(a):
    a = np.clip(a, 0.0, 1.0)
    return a * a * (3 - 2 * a)


def lerp(a, b, t):
    return np.asarray(a, float) + (np.asarray(b, float) - np.asarray(a, float)) * t


class Shots:
    def __init__(self, run, scale=1.0, clean=False):
        self.run = run
        self.clean = clean          # no captions or insets: for stills used inside documents
        self.W, self.H = int(1920 * scale), int(1080 * scale)
        self.s = scale
        self.R = rd.Renderer(self.W, self.H)
        self.pipW, self.pipH = int(640 * scale), int(480 * scale)
        self.P = None
        # smoothed robot position for camera targets
        bq = cm.Index(self.R.m).base_q
        self.track = rd.smooth(run.qpos[:, bq:bq + 3].copy(), 31)
        self.f_title = rd.font(int(46 * scale), True)
        self.f_cap = rd.font(int(30 * scale))
        self.f_small = rd.font(int(21 * scale))
        self.f_tag = rd.font(int(24 * scale), True)
        self.f_say = rd.font(int(2 * 34 * scale))             # bubbles are drawn at twice the size, then reduced
        self.f_who = rd.font(int(2 * 21 * scale), True)

    def pip_renderer(self):
        if self.P is None:
            self.P = mujoco.Renderer(self.R.m, self.pipH, self.pipW)
        return self.P

    # ---- overlays
    def chrome(self, img, title, caption, t, speed):
        s = self.s
        im = Image.fromarray(img).convert("RGBA")
        if self.clean:
            return im
        ov = Image.new("RGBA", im.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        pad = int(36 * s)
        tw = dr.textlength(title, font=self.f_title)
        cw = dr.textlength(caption, font=self.f_cap)
        bw = int(max(tw, cw) + 2 * 28 * s)
        y0 = self.H - int(214 * s)
        dr.rounded_rectangle((pad, y0, pad + bw, y0 + int(128 * s)), radius=int(18 * s), fill=(255, 255, 255, 232))
        dr.text((pad + int(28 * s), y0 + int(12 * s)), title, font=self.f_title, fill=SCARLET + (255,))
        dr.text((pad + int(28 * s), y0 + int(74 * s)), caption, font=self.f_cap, fill=INK + (255,))
        tag = f"t = {t:4.1f} s   {speed}"
        gw = dr.textlength(tag, font=self.f_tag) + 2 * 18 * s
        dr.rounded_rectangle((pad, pad, pad + gw, pad + int(46 * s)), radius=int(12 * s), fill=(24, 26, 30, 200))
        dr.text((pad + int(18 * s), pad + int(7 * s)), tag, font=self.f_tag, fill=(255, 255, 255, 255))
        nw = dr.textlength(NOTE, font=self.f_small)
        dr.rounded_rectangle((pad, self.H - int(66 * s), pad + nw + 2 * 16 * s, self.H - int(26 * s)), radius=int(10 * s), fill=(255, 255, 255, 205))
        dr.text((pad + int(16 * s), self.H - int(60 * s)), NOTE, font=self.f_small, fill=(60, 64, 70, 255))
        return Image.alpha_composite(im, ov)

    def inset(self, im, pip, label, alpha=1.0):
        s = self.s
        if alpha <= 0 or self.clean:
            return im
        pad, b = int(36 * s), int(5 * s)
        x1 = self.W - pad
        x0, y0 = x1 - self.pipW, pad + int(44 * s)
        ov = Image.new("RGBA", im.size, (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        a = int(255 * alpha)
        dr.rounded_rectangle((x0 - b, pad - b, x1 + b, y0 + self.pipH + b), radius=int(14 * s), fill=(255, 255, 255, a))
        dr.text((x0 + int(12 * s), pad + int(6 * s)), label, font=self.f_tag, fill=INK + (a,))
        p = pip.convert("RGBA")
        p.putalpha(a)
        ov.paste(p, (x0, y0))
        return Image.alpha_composite(im, ov)

    def to_pixel(self, p):
        """Pixel position of a world point in the view the main renderer last drew."""
        c = self.R.r.scene.camera
        pos = (np.array(c[0].pos) + np.array(c[1].pos)) / 2
        fwd, up = np.array(c[0].forward), np.array(c[0].up)
        v = np.asarray(p, float) - pos
        f = (self.H / 2) / np.tan(np.radians(self.R.m.vis.global_.fovy) / 2)
        z = max(v @ fwd, 1e-6)
        return self.W / 2 + f * (v @ np.cross(fwd, up)) / z, self.H / 2 - f * (v @ up) / z

    def person_mouth(self):
        return self.R.d.site_xpos[self.R.m.site("person_face").id] + np.array([0.0, 0.0, 0.16])

    def robot_speaker(self):
        d = self.R.d
        return d.xpos[self.R.base] + d.xmat[self.R.base].reshape(3, 3) @ np.array([0.20, 0.0, 0.30])

    def bubble(self, im, anchor, who, text, age, robot=False, side=1, rise=150, wrap=560):
        """A speech bubble above `anchor` (pixels), leaning to `side`. `age` is seconds since it appeared: it fades in
        and the words arrive at speaking pace, so the frame shows speech in progress. Robot bubbles are dark."""
        if age < 0 or self.clean:
            return im
        s, k = self.s, 2                                   # k: supersampling
        dr0 = ImageDraw.Draw(Image.new("RGBA", (8, 8)))
        words, lines, cur = text.split(), [], ""
        for w in words:
            trial = (cur + " " + w).strip()
            if dr0.textlength(trial, font=self.f_say) > wrap * s * k and cur:
                lines.append(cur)
                cur = w
            else:
                cur = trial
        lines.append(cur)
        shown = int(np.clip(np.ceil(age * 4.2), 1, len(words)))          # about 4 words a second
        lh, padx, pady = 46 * s * k, 30 * s * k, 20 * s * k
        tw = max(dr0.textlength(ln, font=self.f_say) for ln in lines)
        bw, bh = tw + 2 * padx, len(lines) * lh + 2 * pady + 34 * s * k
        ax, ay = anchor[0] * k, anchor[1] * k
        x0 = ax + side * 60 * s * k - (bw if side < 0 else 0)
        x0 = float(np.clip(x0, 40 * s * k, self.W * k - bw - 40 * s * k))
        y0 = float(np.clip(ay - rise * s * k - bh, 30 * s * k, self.H * k - bh - 260 * s * k))
        fill, ink, edge = ((24, 26, 30), (255, 255, 255), (24, 26, 30)) if robot else ((255, 255, 255), INK, SCARLET)
        a = int(255 * ease(age / 0.25))
        ov = Image.new("RGBA", (self.W * k, self.H * k), (0, 0, 0, 0))
        dr = ImageDraw.Draw(ov)
        tail_x = float(np.clip(ax + side * 90 * s * k, x0 + 40 * s * k, x0 + bw - 90 * s * k))
        tail = [(tail_x, y0 + bh - 4 * k), (tail_x + 54 * s * k, y0 + bh - 4 * k), (ax + side * 16 * s * k, ay - 14 * s * k)]
        lw = int(3 * s * k)
        dr.polygon(tail, fill=edge + (a,))
        dr.rounded_rectangle((x0, y0, x0 + bw, y0 + bh), radius=int(26 * s * k), fill=fill + (a,), outline=edge + (a,), width=lw)
        inner = [(tail[0][0] + 1.6 * lw, tail[0][1] - lw), (tail[1][0] - 1.6 * lw, tail[1][1] - lw),
                 (tail[2][0] + (tail_x + 27 * s * k - tail[2][0]) * 0.12, tail[2][1] + (y0 + bh - tail[2][1]) * 0.12)]
        dr.polygon(inner, fill=fill + (a,))
        dr.text((x0 + padx, y0 + pady - 4 * s * k), who, font=self.f_who, fill=((255, 120, 140) if robot else SCARLET) + (a,))
        n = 0
        for j, ln in enumerate(lines):
            part = []
            for w in ln.split():
                if n < shown:
                    part.append(w)
                n += 1
            dr.text((x0 + padx, y0 + pady + 30 * s * k + j * lh), " ".join(part), font=self.f_say, fill=ink + (a,))
        return Image.alpha_composite(im, ov.resize((self.W, self.H), Image.LANCZOS))

    def frustum(self, scene, length=3.9):
        """Draw the OAK-D colour camera's field of view as four edge lines and a far rectangle."""
        m, d = self.R.m, self.R.d
        cid = m.camera("oakd_rgb").id
        R = d.cam_xmat[cid].reshape(3, 3)
        o = d.cam_xpos[cid]
        ty = np.tan(np.radians(m.cam_fovy[cid]) / 2)
        tx = ty * 4 / 3
        corners = [o + R @ (np.array([sx * tx, sy * ty, -1.0]) * length) for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        segs = [(o, c) for c in corners] + [(corners[i], corners[(i + 1) % 4]) for i in range(4)]
        for a, b in segs:
            if scene.ngeom >= scene.maxgeom:
                break
            g = scene.geoms[scene.ngeom]
            mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_LINE, np.zeros(3), np.zeros(3), np.zeros(9), np.array([0.8, 0.0, 0.2, 0.9], np.float32))
            mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, 2.5, np.asarray(a, float), np.asarray(b, float))
            scene.ngeom += 1

    # ---- cameras: each returns a finished PIL frame for recorded frame i
    def shot_request(self, i, a):
        """The person asks, the robot answers. Both are in frame so each bubble points at its speaker."""
        self.R.state(self.run.qpos[i])
        t = self.run.t[i]
        k = ease(a)
        img = self.R.free(lerp(REQ_LOOK[0], REQ_LOOK[1], k), lerp(REQ_DIST[0], REQ_DIST[1], k), lerp(REQ_AZ[0], REQ_AZ[1], k), REQ_EL)
        mouth, speaker = self.to_pixel(self.person_mouth()), self.to_pixel(self.robot_speaker())
        im = self.chrome(img, "Spoken request", "Dialogue is drawn on: hearing and understanding it is this year's work", t, "real time")
        name = sc.PERSON["name"]
        im = self.bubble(im, mouth, name, ASK, t - 0.35, side=-1)
        return self.bubble(im, speaker, "CHASE", ANSWER.format(name=name), t - 2.2, robot=True, side=1)

    def shot_go(self, i, a):
        p = self.track[i]
        self.R.state(self.run.qpos[i])
        img = self.R.free([p[0] + 0.25, p[1] + 0.05, 0.42], 2.75, lerp(62, 104, ease(a)), -13)
        return self.chrome(img, "Go from A to B", "Walks to where the medicine was last seen", self.run.t[i], "real time")

    def shot_grab(self, i, a):
        self.R.state(self.run.qpos[i])
        look = lerp([2.08, 0.16, 0.62], [2.10, 0.12, 0.66], ease(a))
        img = self.R.free(look, lerp(1.75, 1.6, ease(a)), lerp(128, 142, ease(a)), -24)
        im = self.chrome(img, "Grab at A", "Reach, close the jaws, lift: the medicine bottle is held by friction alone", self.run.t[i], "real time")
        P = self.pip_renderer()
        c = self.R.cam
        c.type = mujoco.mjtCamera.mjCAMERA_FREE
        b = self.R.d.xpos[self.R.m.body("bottle").id]
        c.lookat[:] = [b[0], b[1] - 0.03, b[2] + 0.005]
        c.distance, c.azimuth, c.elevation = 0.42, 172, -16
        P.update_scene(self.R.d, camera=c, scene_option=self.R.opt)
        return self.inset(im, Image.fromarray(P.render()), "Gripper close-up")

    def shot_identify(self, i, a):
        self.R.state(self.run.qpos[i])
        r = self.R.r
        c = self.R.cam
        c.type = mujoco.mjtCamera.mjCAMERA_FREE
        c.lookat[:] = [3.75, -0.25, 0.80]
        c.distance, c.azimuth, c.elevation = 4.6, lerp(66, 78, ease(a)), -17
        r.update_scene(self.R.d, camera=c, scene_option=self.R.opt)
        self.frustum(r.scene)
        im = self.chrome(r.render(), "Identify", "Who asked? The camera's real position and field of view decide who it can see", self.run.t[i], "real time")
        P = self.pip_renderer()
        P.update_scene(self.R.d, camera="oakd_rgb", scene_option=self.R.opt)
        pip = Image.fromarray(P.render())
        # face box from the projected head, only once the robot has stopped turning and the head is in view
        m, d = self.R.m, self.R.d
        cid = m.camera("oakd_rgb").id
        Rc = d.cam_xmat[cid].reshape(3, 3)
        v = Rc.T @ (d.site_xpos[m.site("person_face").id] - d.cam_xpos[cid])
        f = 0.5 * self.pipH / np.tan(np.radians(m.cam_fovy[cid]) / 2)
        if v[2] < 0:
            u, w, dist = self.pipW / 2 + f * v[0] / -v[2], self.pipH / 2 - f * v[1] / -v[2], -v[2]
            half = f * 0.125 / dist
            inside = half < u < self.pipW - half and half < w < self.pipH - half
            t_in = self.run.t[i] - self.t_identify_still
            if inside and t_in > 0.5:
                dr = ImageDraw.Draw(pip)
                lw = max(2, int(3 * self.s))
                dr.rectangle((u - half, w - half * 1.25, u + half, w + half * 1.25), outline=SCARLET, width=lw)
                if t_in > 1.1:
                    label = f"{sc.PERSON['name']}  ·  enrolled, owner"
                    tw = dr.textlength(label, font=self.f_small)
                    bx, by = u + half + 10 * self.s, w - 15 * self.s
                    dr.rectangle((bx, by, bx + tw + 16 * self.s, by + 30 * self.s), fill=SCARLET)
                    dr.text((bx + 8 * self.s, by + 3 * self.s), label, font=self.f_small, fill=(255, 255, 255))
                    dr.text((10 * self.s, self.pipH - 30 * self.s), f"range {dist:.1f} m   label illustrative", font=self.f_small, fill=(255, 255, 255))
        return self.inset(im, pip, "OAK-D Lite colour view, 69° × 54.5°")

    def shot_bring(self, i, a):
        p = self.track[i]
        self.R.state(self.run.qpos[i])
        t = self.run.t[i]
        cap = "Carried while walking, then set down where the person can reach it"
        if p[0] < 3.35:      # travelling: from the open side of the room
            img = self.R.free([p[0] + 0.35, p[1], 0.50], 2.9, 98, -15)
        else:                # arriving and placing: from the back wall, so the table is beyond the robot
            k = ease((t - self.t_place + 1.0) / 3.0)
            img = self.R.free(lerp([4.25, -1.02, 0.58], [4.42, -1.14, 0.64], k), lerp(2.6, 2.05, k), lerp(-80, -72, k), lerp(-20, -25, k))
        speaker = self.to_pixel(self.robot_speaker())
        im = self.chrome(img, "Bring to B", cap, t, "2× speed")
        # said once the bottle stands on the table and the jaws have let go; the clip runs at twice real time
        return self.bubble(im, speaker, "CHASE", DELIVERED.format(name=sc.PERSON["name"]), (t - self.t_released) / 2 - 0.2, robot=True, side=-1, rise=210)

    PLAN = {   # name -> (first phase, last phase, frame step, lead-in s, tail s)
        "request": ("request", "ready", 1, 0.0, 0.0),
        "go": ("go", "go", 1, 0.0, 0.0),
        "grab": ("grab", "tuck", 1, 0.3, 0.0),
        "identify": ("identify", "identify", 1, 0.0, 0.0),
        "bring": ("bring", "done", 2, 0.0, 0.0),
    }

    def frames(self, name, only_fraction=None):
        first, last, step, pad0, pad1 = self.PLAN[name]
        i0, i1 = self.run.span(first, last, pad0, pad1)
        keys = [p[1] for p in self.run.phases]
        self.t_place = self.run.phases[keys.index("place")][0]
        # the moment the bottle is let go: the last frame in which it is still above its resting height on table B
        bid = self.R.m.body("bottle").id
        zq = self.R.m.jnt_qposadr[self.R.m.body_jntadr[bid]] + 2
        p0, p1 = self.run.span("place", "done")
        z = self.run.qpos[p0:p1, zq]
        up = np.where(z > z[-1] + 0.004)[0]
        self.t_released = self.run.t[p0 + (up[-1] if len(up) else 0)] + 0.8
        j0, j1 = self.run.span("identify")
        # the moment the robot stops turning in the identify phase: yaw rate below 3 deg/s from then on
        bq = cm.Index(self.R.m).base_q
        qw, qz = self.run.qpos[j0:j1, bq + 3], self.run.qpos[j0:j1, bq + 6]
        yaw = 2 * np.arctan2(qz, qw)
        rate = np.abs(np.gradient(yaw, self.run.t[j0:j1]))
        moving = np.where(rate > np.radians(3))[0]
        self.t_identify_still = self.run.t[j0 + (moving[-1] if len(moving) else 0)]
        fn = getattr(self, "shot_" + name)
        idx = list(range(i0, i1, step))
        if only_fraction is not None:
            idx = [idx[int(only_fraction * (len(idx) - 1))]]
        for n, i in enumerate(idx):
            yield fn(i, n / max(1, len(idx) - 1) if only_fraction is None else only_fraction).convert("RGB")


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default=os.path.join(cm.HERE, "out", "run.npz"))
    ap.add_argument("--only")
    ap.add_argument("--stills", action="store_true")
    ap.add_argument("--at", default="0.5", help="with --stills: fractions through each clip, comma separated")
    ap.add_argument("--out", default=OUT)
    ap.add_argument("--cards", action="store_true", help="clean stills for the capability cards: cap_go.png, cap_grab.png, cap_identify.png")
    ap.add_argument("--join", action="store_true", help="only join the clips already rendered into full.mp4")
    a = ap.parse_args()
    if a.join:
        return join(a.out)
    run = rd.Run(a.run)
    names = [a.only] if a.only else list(Shots.PLAN)
    os.makedirs(a.out, exist_ok=True)
    if a.cards:
        S = Shots(run, scale=0.5, clean=True)
        for n, fr in (("go", 0.55), ("grab", 0.62), ("identify", 0.9)):
            im = next(S.frames(n, only_fraction=fr))
            im.save(os.path.join(a.out, f"cap_{n}.png"))
            print("wrote", f"cap_{n}.png")
        return
    if a.stills:
        S = Shots(run, scale=0.5)
        for n in names:
            for fr in [float(x) for x in a.at.split(",")]:
                im = next(S.frames(n, only_fraction=fr))
                fn = os.path.join(cm.HERE, "out", f"still_{n}_{fr:.2f}.png")
                im.save(fn)
                print("wrote", fn)
        return
    S = Shots(run)
    for n in names:
        path = os.path.join(a.out, n + ".mp4")
        count = rd.write_video(path, S.frames(n), run.fps)
        print(f"wrote {path}: {count} frames, {count / run.fps:.1f} s")


def join(out):
    """full.mp4: the clips in order, joined without re-encoding (they share one encoder setting)."""
    import subprocess

    import imageio_ffmpeg
    lst = os.path.join(out, "_join.txt")
    with open(lst, "w", encoding="utf-8") as f:
        for n in Shots.PLAN:
            f.write(f"file '{n}.mp4'\n")
    subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", lst,
                    "-c", "copy", "-movflags", "+faststart", os.path.join(out, "full.mp4")], check=True)
    os.remove(lst)
    print("wrote", os.path.join(out, "full.mp4"))


if __name__ == "__main__":
    main()
