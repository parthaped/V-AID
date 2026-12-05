"""Still images of the CHASE model for documents: the robot cut out on a transparent background with its own
shadow, an x-ray view of what is inside the body, and the pixel positions of the fitted parts for callouts.

    .venv/Scripts/python sim/chase/stills.py            # writes docs/assignments/round1/media/*.png and callouts.json
"""
import json
import os
import sys

import mujoco
import numpy as np
from PIL import Image, ImageFilter

import chase_model as cm

OUT = os.path.join(cm.ROOT, "docs", "assignments", "round1", "media")
W, H = 2880, 1620
READY = [0.30, -0.55, 0.80, 0.30, 0.0, 0.70]      # arm raised, jaws part open
BG = np.array([1.0, 1.0, 1.0])

# where the callouts point, in the base_link frame (metres)
POINTS = {
    "oakd": (0.418, 0.0, 0.036), "mic": (0.258, 0.0, 0.135), "speaker": (0.200, 0.0, 0.146), "estop": (-0.120, 0.0, 0.150),
    "arm_base": (0.0, -0.045, 0.165), "jetson": (0.0785, -0.0785, 0.056), "battery": (-0.084, 0.0, 0.028),
    "safety_mcu": (0.005, -0.045, 0.041), "body": (-0.06, -0.142, 0.07),
}


def build(xray=False):
    spec = cm.build_spec()
    spec.visual.global_.offwidth, spec.visual.global_.offheight = W, H
    spec.visual.quality.shadowsize = 8192
    spec.visual.quality.offsamples = 8
    spec.visual.headlight.ambient = [0.34, 0.34, 0.35]
    spec.visual.headlight.diffuse = [0.20, 0.20, 0.20]
    spec.visual.headlight.specular = [0, 0, 0]
    spec.visual.map.znear = 0.01
    spec.add_texture(name="sky", type=mujoco.mjtTexture.mjTEXTURE_SKYBOX, builtin=mujoco.mjtBuiltin.mjBUILTIN_FLAT,
                     rgb1=BG.tolist(), rgb2=BG.tolist(), width=64, height=384)
    m_ = spec.add_material(name="floor", rgba=[1, 1, 1, 1])
    m_.specular, m_.shininess, m_.reflectance = 0, 0, 0
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05], material="floor",
                            contype=cm.C_GEN | cm.C_HULL, conaffinity=cm.C_GEN | cm.C_HULL)
    spec.worldbody.add_light(name="key", pos=[1.5, -2.0, 3.5], dir=[-0.35, 0.5, -1.0], diffuse=[0.60, 0.60, 0.58],
                             specular=[0.3, 0.3, 0.3], castshadow=True, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    spec.worldbody.add_light(name="fill", pos=[-2.0, 2.0, 2.5], dir=[0.6, -0.5, -0.7], diffuse=[0.22, 0.23, 0.26],
                             specular=[0, 0, 0], castshadow=False, type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL)
    if xray:
        for mat in spec.materials:
            if mat.name in ("pla", "pla_cover"):
                mat.rgba = [0.80, 0.82, 0.85, 0.16]
            if mat.name == "metal":
                mat.rgba = [0.3, 0.32, 0.35, 0.10]
    m = cm.compile_model(spec)
    d = mujoco.MjData(m)
    ix = cm.Index(m)
    d.qpos[ix.leg_q] = cm.STAND
    cm.sync_linkage(m, d)
    d.qpos[ix.arm_q] = READY
    d.qpos[2] = 0.45
    mujoco.mj_forward(m, d)
    low = min(d.geom_xpos[m.geom(f"{leg}_foot_link").id][2] for leg in cm.LEGS) - 0.031
    d.qpos[2] -= low
    mujoco.mj_forward(m, d)
    return m, d


def cutout(m, d, r, cam, opt):
    """RGBA image: the robot opaque, its shadow on the floor as translucent black, everything else clear."""
    r.update_scene(d, camera=cam, scene_option=opt)
    rgb = r.render().astype(np.float32) / 255.0
    r.enable_segmentation_rendering()
    r.update_scene(d, camera=cam, scene_option=opt)
    seg = r.render()
    r.disable_segmentation_rendering()
    floor_id = m.geom("floor").id
    is_floor = (seg[:, :, 0] == floor_id) & (seg[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM))
    is_bg = seg[:, :, 0] < 0
    lum = rgb.mean(2)
    lit = np.percentile(lum[is_floor], 99) if is_floor.any() else 1.0
    shadow = np.clip((lit - lum) / max(lit, 1e-6), 0, 1) * 0.55
    alpha = np.ones(lum.shape, np.float32)
    alpha[is_floor] = shadow[is_floor]
    alpha[is_bg] = 0
    out = np.zeros(rgb.shape[:2] + (4,), np.float32)
    out[:, :, :3] = rgb
    out[is_floor, :3] = 0.10
    out[:, :, 3] = alpha
    im = Image.fromarray((out * 255).astype(np.uint8), "RGBA")
    return im


def project(r, m, p):
    c = r.scene.camera
    pos = (np.array(c[0].pos) + np.array(c[1].pos)) / 2
    fwd = np.array(c[0].forward)
    up = np.array(c[0].up)
    right = np.cross(fwd, up)
    v = np.asarray(p, float) - pos
    f = (H / 2) / np.tan(np.radians(m.vis.global_.fovy) / 2)
    z = v @ fwd
    return float(W / 2 + f * (v @ right) / z), float(H / 2 - f * (v @ up) / z)


def crop_box(im, margin=40):
    a = np.asarray(im)[:, :, 3]
    ys, xs = np.where(a > 8)
    return (max(0, xs.min() - margin), max(0, ys.min() - margin), min(im.width, xs.max() + margin), min(im.height, ys.max() + margin))


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    os.makedirs(OUT, exist_ok=True)
    cam = mujoco.MjvCamera()
    opt = mujoco.MjvOption()
    views = {"hero": ([0.08, 0.0, 0.40], 1.75, 146, -13), "callout": ([0.10, 0.0, 0.42], 1.55, 128, -24), "side": ([0.08, 0, 0.38], 1.9, 90, -3)}
    info = {}
    m, d = build()
    r = mujoco.Renderer(m, H, W)
    base = m.body("base_link").id
    Rb, pb = d.xmat[base].reshape(3, 3), d.xpos[base]
    for name, (look, dist, az, el) in views.items():
        cam.lookat[:] = look
        cam.distance, cam.azimuth, cam.elevation = dist, az, el
        im = cutout(m, d, r, cam, opt)
        box = crop_box(im)
        im.crop(box).save(os.path.join(OUT, f"robot_{name}.png"))
        pts = {k: project(r, m, pb + Rb @ np.array(v)) for k, v in POINTS.items()}
        pts["gripper"] = project(r, m, d.site_xpos[m.site("arm_gripperframe").id])
        pts["knee"] = project(r, m, d.xanchor[m.joint("FR_knee_joint").id])
        pts["hip"] = project(r, m, d.xanchor[m.joint("FR_hip_joint").id] + Rb @ np.array([0, -0.09, 0]))
        pts["foot"] = project(r, m, d.geom_xpos[m.geom("FR_foot_link").id])
        info[name] = dict(size=[int(box[2] - box[0]), int(box[3] - box[1])],
                          points={k: [round((x - box[0]) / (box[2] - box[0]), 4), round((y - box[1]) / (box[3] - box[1]), 4)] for k, (x, y) in pts.items()})
        print("wrote", name, info[name]["size"])
    r.close()
    # x-ray: the same callout view with the printed body see-through and the inside parts shown
    m, d = build(xray=True)
    r = mujoco.Renderer(m, H, W)
    opt.geomgroup[4] = 1
    opt.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = 0
    look, dist, az, el = views["callout"]
    cam.lookat[:] = look
    cam.distance, cam.azimuth, cam.elevation = dist, az, el
    im = cutout(m, d, r, cam, opt)
    box = crop_box(im)
    im.crop(box).save(os.path.join(OUT, "robot_xray.png"))
    pts = {k: project(r, m, pb + Rb @ np.array(v)) for k, v in POINTS.items()}
    info["xray"] = dict(size=[int(box[2] - box[0]), int(box[3] - box[1])],
                        points={k: [round((x - box[0]) / (box[2] - box[0]), 4), round((y - box[1]) / (box[3] - box[1]), 4)] for k, (x, y) in pts.items()})
    with open(os.path.join(OUT, "callouts.json"), "w", encoding="utf-8") as f:
        json.dump(info, f, indent=1)
    print("wrote xray and callouts.json")


if __name__ == "__main__":
    main()
