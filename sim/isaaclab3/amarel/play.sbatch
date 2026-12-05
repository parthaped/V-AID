#!/bin/bash
#SBATCH -J vaid-play
#SBATCH -p gpu
#SBATCH --constraint="adalovelace|ampere"
#SBATCH --gres=gpu:1
#SBATCH --exclude=gpuk[001-018],gpu029
#SBATCH -c 2
#SBATCH --mem=16G
#SBATCH -t 00:20:00
#SBATCH -o /home/%u/vaid-work/slurm/%x-%j.out
# Export a trained checkpoint as TorchScript + ONNX by running Isaac Lab's play entry point headless
# (it exports <run>/exported/policy.pt and policy.onnx before stepping). There is no renderer on these
# nodes, so no video here: the exported policy is replayed in MuJoCo on the laptop (sim/mujoco/play_policy.py).
#   sbatch --export=ALL,TASK=Mevius2-Velocity-Flat-Play-v0,CKPT=$HOME/vaid-work/runs/rsl_rl/mevius2_flat/<run>/model_1499.pt play.sbatch
#   sbatch --export=ALL,TASK=Mevius2-Imitate-Play-v0,VAID_CLIP=pace,CKPT=... play.sbatch
#   sbatch --export=ALL,TASK=Chase-P1-Flat-Play-v0,CKPT=$HOME/vaid-work/runs/rsl_rl/chase_flat/<run>/model_1499.pt play.sbatch
#   sbatch --dependency=afterok:<train job> --export=ALL,TASK=Chase-P1-Flat-Play-v0,RUN_NAME=Chase-P1-Flat-v0 play.sbatch
set -euo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source /scratch/$USER/isaac/vaid/lab3/amarel/config.sh
TASK=${TASK:-Mevius2-Velocity-Flat-Play-v0}
# RUN_NAME instead of CKPT: the newest checkpoint of that run (lets an export job be queued behind its training job)
if [ -z "${CKPT:-}" ] && [ -n "${RUN_NAME:-}" ]; then CKPT=$(ls -t "$RUNS"/rsl_rl/*/*_"$RUN_NAME"/model_*.pt | head -1); fi
test -f "${CKPT:?set CKPT=/path/model_N.pt or RUN_NAME=<run name>}"
export VAID_CLIP=${VAID_CLIP:-pace} VAID_TORQUE_LIMIT=${VAID_TORQUE_LIMIT:-60}
echo "== $(date) $(hostname) job $SLURM_JOB_ID: $TASK from $CKPT"
unpack_env
cd "$ISAACLAB"
# the playback loop never ends headless; the export happens first, so cut it off after a few minutes
timeout --signal=INT 240 uv run isaaclab play --rl_library rsl_rl --task "$TASK" --num_envs 16 --checkpoint "$CKPT" || echo "play exited with $? (timeout = expected)"
echo "== exported"
ls -la "$(dirname "$CKPT")/exported"
echo PLAY DONE
