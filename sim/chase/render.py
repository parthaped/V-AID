"""Render a recorded demonstration (sim/chase/demo.py) to video. Every frame is a recorded physics state.

    .venv/Scripts/python sim/chase/render.py --run sim/chase/out/run.npz --shot preview --out sim/chase/out/preview.mp4
"""
import argparse
import json
import os
import sys

import imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

import chase_model as cm
import scene as sc


def font(size, bold=False):
    for name in (("segoeuib.ttf", "arialbd.ttf") if bold else ("segoeui.ttf", "arial.ttf")):
        try:
            return ImageFont.truetype(os.path.join(r"C:\Windows\Fonts", name), size)
        except OSError:
            pass
    return ImageFont.load_default()


def smooth(x, k):
    """Moving average with edge padding, for camera targets."""
    if k <= 1:
        return x
    pad = np.concatenate([np.repeat(x[:1], k // 2, 0), x, np.repeat(x[-1:], k - k // 2 - 1, 0)])
    c = np.cumsum(np.concatenate([np.zeros((1,) + x.shape[1:]), pad]), 0)
    return (c[k:] - c[:-k]) / k


class Run:
    def __init__(self, path):
        z = np.load(path, allow_pickle=False)
        self.qpos, self.t, self.phase = z["qpos"], z["t"], z["phase"]
        self.meta = json.loads(str(z["meta"]))
        self.fps = self.meta["fps"]
        self.phases = self.meta["phases"]

    def span(self, first, last=None, pad0=0.0, pad1=0.0):
        """Frame range from the start of phase `first` to the end of phase `last`."""
        keys = [p[1] for p in self.phases]
        a = self.phases[keys.index(first)][0] - pad0
        j = keys.index(last or first)
        b = (self.phases[j + 1][0] if j + 1 < len(self.phases) else self.t[-1]) + pad1
        i0 = int(np.searchsorted(self.t, max(a, 0.0)))
        i1 = int(np.searchsorted(self.t, min(b, self.t[-1])))
        return i0, i1


class Renderer:
    def __init__(self, width=1920, height=1080):
        spec = cm.build_spec()
        sc.add_room(spec)
        spec.visual.global_.offwidth, spec.visual.global_.offheight = width, height
        self.m = cm.compile_model(spec)
        self.d = mujoco.MjData(self.m)
        self.w, self.h = width, height
        self.r = mujoco.Renderer(self.m, height, width)
        self.opt = mujoco.MjvOption()
        self.cam = mujoco.MjvCamera()
        self.base = self.m.body("base_link").id
        self.ix = cm.Index(self.m)

    def state(self, q):
        self.d.qpos[:] = q
        mujoco.mj_forward(self.m, self.d)

    def free(self, lookat, distance, azimuth, elevation):
        c = self.cam
        c.type = mujoco.mjtCamera.mjCAMERA_FREE
        c.lookat[:] = lookat
        c.distance, c.azimuth, c.elevation = distance, azimuth, elevation
        self.r.update_scene(self.d, camera=c, scene_option=self.opt)
        return self.r.render()

    def fixed(self, name):
        self.r.update_scene(self.d, camera=name, scene_option=self.opt)
        return self.r.render()

    def project(self, cam_name, p_world):
        """Pixel position of a world point in a named model camera (None if behind it)."""
        cid = self.m.camera(cam_name).id
        R = self.d.cam_xmat[cid].reshape(3, 3)
        v = R.T @ (np.asarray(p_world) - self.d.cam_xpos[cid])
        if v[2] >= -1e-6:
            return None
        f = 0.5 * self.h / np.tan(np.radians(self.m.cam_fovy[cid]) / 2)
        return np.array([self.w / 2 + f * v[0] / -v[2], self.h / 2 - f * v[1] / -v[2]]), -v[2]


def write_video(path, frames, fps):
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    w = imageio.get_writer(path, fps=fps, codec="libx264", quality=None, macro_block_size=2,
                           ffmpeg_params=["-crf", "19", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart"])
    n = 0
    for f in frames:
        w.append_data(np.asarray(f))
        n += 1
    w.close()
    return n


def preview(run, R, i0, i1, step=3):
    """Two views side by side at low cost, for checking a run."""
    for i in range(i0, i1, step):
        R.state(run.qpos[i])
        p = R.d.xpos[R.base]
        a = R.free([p[0], p[1], 0.5], 2.4, 90, -18)
        b = R.free([p[0], p[1], 0.55], 1.7, 0, -35)
        im = Image.fromarray(np.concatenate([a, b], 1))
        dr = ImageDraw.Draw(im)
        dr.text((20, 16), f"t = {run.t[i]:5.2f} s   {run.phases[run.phase[i]][1]}", fill=(20, 20, 20), font=font(26, True))
        yield im


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", default=os.path.join(cm.HERE, "out", "run.npz"))
    ap.add_argument("--shot", default="preview")
    ap.add_argument("--out", default=os.path.join(cm.HERE, "out", "preview.mp4"))
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--frames", help="write PNG frames at these times instead of a video, comma separated")
    a = ap.parse_args()
    run = Run(a.run)
    if a.shot == "preview":
        R = Renderer(640, 480)
        if a.frames:
            for ts in a.frames.split(","):
                i = int(np.searchsorted(run.t, float(ts)))
                im = next(preview(run, R, i, i + 1))
                fn = os.path.splitext(a.out)[0] + f"_{float(ts):05.1f}.png"
                im.save(fn)
                print("wrote", fn)
            return
        i0 = 0 if a.t0 is None else int(np.searchsorted(run.t, a.t0))
        i1 = len(run.t) if a.t1 is None else int(np.searchsorted(run.t, a.t1))
        n = write_video(a.out, preview(run, R, i0, i1), run.fps / 3)
        print("wrote", a.out, n, "frames")


if __name__ == "__main__":
    main()
