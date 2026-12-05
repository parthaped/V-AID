# Isaac Lab 3 + Newton on Rutgers Amarel: the training set-up and the base task package

CHASE's gaits are trained by the task package in [../capstan/train/](../capstan/train/). This folder is what that package stands on: the paths and job scripts that run Isaac Lab on Amarel, and a base velocity-task package (`mevius2/`) whose flat-floor task, reward set and PPO settings the dog's tasks inherit.

## Why Isaac Lab 3 with Newton

Isaac Sim cannot start on Amarel's GPU nodes: Kit needs a Vulkan device and the nodes carry only the CUDA side of the driver, so an Isaac Lab 2.3 + Isaac Sim 5.1 smoke test hung at device set-up until its time limit (13 Nov 2026). Isaac Lab 3 (main) with the Newton MJWarp physics backend needs no Kit, no renderer and no Isaac Sim. A packed environment (Isaac Lab main @ b03345b, Newton, rsl_rl, importers; 11 GB) is unpacked to node-local `/tmp` by each job.

## Files

| File | What it is |
|---|---|
| [amarel/config.sh](amarel/config.sh) | paths, caches, and the per-node unpack of the packed environment; links the base package into `isaaclab_tasks/contrib/mevius2` |
| [amarel/setup.sbatch](amarel/setup.sbatch) | GPU check, MJCF to USD conversion, rigid-body listing ([amarel/inspect_usd.py](amarel/inspect_usd.py)), task listing |
| [amarel/train.sbatch](amarel/train.sbatch), [amarel/play.sbatch](amarel/play.sbatch) | training and headless export of a checkpoint for the base package's own tasks |
| [mevius2/flat_env_cfg.py](mevius2/flat_env_cfg.py), [rough_env_cfg.py](mevius2/rough_env_cfg.py) | velocity tasks after Isaac Lab 3's Go2 config; feet are read on the calf bodies. CHASE's tasks subclass these |
| [mevius2/agents/rsl_rl_ppo_cfg.py](mevius2/agents/rsl_rl_ppo_cfg.py) | PPO settings CHASE's runner subclasses |
| the rest of `mevius2/`, `clips/`, `make_chase_mjcf.py` | the tasks, models and motion clips of the project's first model, built on the open MEVIUS2 frame (JSK Lab, MIT licence). CHASE does not use them, but the package imports them and `setup.sbatch` still converts their models, so they stay until that is cut and tested on Amarel |

## Rules on Amarel

Everything runs as SLURM jobs on the `gpu` partition. Login nodes are only for `sbatch`, `squeue`, `sacct`, reading logs and copying small files. Jobs write to the home directory, because `/scratch` on the GPU nodes refused writes in October 2026.

```bash
# from the laptop: sync this folder's package and scripts to /scratch/<netid>/isaac/vaid/lab3/
scp -r sim/isaaclab3/mevius2 sim/isaaclab3/amarel sim/isaaclab3/clips <netid>@amarel.rutgers.edu:/scratch/<netid>/isaac/vaid/lab3/
ssh <netid>@amarel.rutgers.edu sbatch /scratch/<netid>/isaac/vaid/lab3/amarel/setup.sbatch
```

Then follow [../capstan/README.md](../capstan/README.md) for the dog's own tasks.

## Things that cost time

- The kit-less converter nests the rigid bodies as `Robot/Geometry/base_link/<leg>_scapula_link/<leg>_thigh_link/<leg>_calf_link` (the feet are sphere geoms on the calves, not bodies), so contact sensors and height scanners use those paths; Isaac Lab's stock `Robot/[^/]*` matches nothing there.
- Nucleus-hosted assets (ground-plane USD, ground material, sky texture) are replaced by a generated flat mesh and untextured lights, because the packed environment has no `omni.client`.
- Generated terrains are finite. Early runs learned to walk, then diverged when robots walked off the world and fell for ever. The flat task uses 40 m patches with a 20 m border, every task ends an episode whose base drops below the terrain, and the runner clips raw actions at 10.
- Job logs are buffered: iteration lines appear only at the end. Progress shows in the run folder's `model_*.pt` files.
