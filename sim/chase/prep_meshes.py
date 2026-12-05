"""Prepare the SO-101 arm's model and meshes for MuJoCo.

Input: <so101 dir>/assets/*.stl and so101_new_calib.xml from TheRobotStudio/SO-ARM100 (Apache-2.0), Simulation/SO101.
Output in sim/chase/assets/so101/ (not committed): the meshes decimated so MuJoCo loads them quickly, and the model.

    .venv/Scripts/python sim/chase/prep_meshes.py --so101 <path to SO-ARM100/Simulation/SO101>
"""
import argparse
import os
import shutil
import sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", ".."))
OUT = os.path.join(HERE, "assets")

# target face count of an arm mesh
ARM_FACES = 12000


def decimate(m, faces):
    if faces is None or len(m.faces) <= faces:
        return m
    import fast_simplification
    v, f = fast_simplification.simplify(np.asarray(m.vertices, np.float32), np.asarray(m.faces), target_count=faces)
    return trimesh.Trimesh(v, f, process=True)


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--so101", required=True, help="SO-ARM100/Simulation/SO101 directory")
    a = ap.parse_args()
    os.makedirs(os.path.join(OUT, "so101"), exist_ok=True)

    src = os.path.join(a.so101, "assets")
    for fn in sorted(os.listdir(src)):
        if not fn.lower().endswith(".stl"):
            continue
        m = trimesh.load(os.path.join(src, fn), force="mesh")
        n0 = len(m.faces)
        m = decimate(m, ARM_FACES)
        m.export(os.path.join(OUT, "so101", fn))
        print(f"so101/{fn}: {n0} -> {len(m.faces)} faces")
    for fn in ("so101_new_calib.xml",):
        shutil.copy(os.path.join(a.so101, fn), os.path.join(OUT, "so101", fn))
    with open(os.path.join(OUT, "so101", "SOURCE.txt"), "w", encoding="utf-8") as f:
        f.write("SO-101 arm model and meshes from https://github.com/TheRobotStudio/SO-ARM100 (Simulation/SO101), "
                "Apache License 2.0. Meshes decimated by sim/chase/prep_meshes.py; the model file is unchanged.\n")


if __name__ == "__main__":
    main()
