# Shared simulation helpers: the room, the arm, the demonstration, rendering

These scripts are used by the robot's model in [../capstan/](../capstan/README.md). They are not run from here: `capstan_gait.py` points them at the dog's model, and `capstan_demo.py`, `capstan_shots.py` and `capstan_stills.py` drive them.

| File | What it does |
|---|---|
| [prep_meshes.py](prep_meshes.py) | copies the SO-101 arm's model and meshes into `assets/` (not committed) |
| [chase_model.py](chase_model.py) | helpers the dog's model borrows: materials, visual and collision geoms, inertia, the SO-101 arm with its grip pads, the studio floor and lights, model compiling and joint indexing |
| [control.py](control.py) | the robot's control loop: the walking policy, the arm's servos, arm inverse kinematics |
| [scene.py](scene.py) | the room: two side tables, a sofa, a static mannequin, the 80 g bottle |
| [demo.py](demo.py) | the fetch storyline in physics; records every state to `out/run.npz` |
| [shots.py](shots.py), [render.py](render.py) | camera work, captions, the dialogue bubbles and video encoding |
| [stills.py](stills.py) | cut-out stills of the robot, the x-ray view and callout positions |

```bash
git clone --depth 1 https://github.com/TheRobotStudio/SO-ARM100.git <somewhere>      # Apache-2.0
.venv/Scripts/python sim/chase/prep_meshes.py --so101 <somewhere>/Simulation/SO101
```

Needs `mujoco`, `torch`, `trimesh`, `manifold3d`, `imageio-ffmpeg`, `pillow`, `rtree`.

`chase_model.py` also still contains the builder for the project's first model (printed gearbox joints on another frame). That robot is no longer in this repository and that code path is not used; separating it out is a clean-up still to do.
