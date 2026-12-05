#!/bin/bash
#SBATCH -J vaid-train
#SBATCH -p gpu
#SBATCH --constraint="adalovelace|ampere"
#SBATCH --gres=gpu:1
#SBATCH --exclude=gpuk[001-018],gpu029
#SBATCH -c 2
#SBATCH --mem=24G
#SBATCH -t 08:00:00
#SBATCH --signal=B:USR1@600
#SBATCH --requeue
#SBATCH -o /home/%u/vaid-work/slurm/%x-%j.out
# Train one MEVIUS2 task on one GPU with Isaac Lab 3 + Newton (headless: no viz flag = no renderer).
#   sbatch --export=ALL,SMOKE=1 train.sbatch                       # 256 envs x 5 iterations
#   sbatch --export=ALL,TASK=Mevius2-Velocity-Flat-v0 train.sbatch
#   sbatch --export=ALL,TASK=Mevius2-Imitate-v0,VAID_CLIP=pace train.sbatch
#   sbatch --export=ALL,TASK=Mevius2-Velocity-Rough-v0,MAX_ITER=3000 train.sbatch
#   sbatch --export=ALL,TASK=Chase-P1-Flat-v0,SMOKE=1 -t 00:25:00 --mem=16G train.sbatch     # the built robot, phase 1
#   sbatch --export=ALL,TASK=Chase-P1-Flat-v0 -t 00:45:00 train.sbatch
#   sbatch --export=ALL,TASK=Chase-P2-Flat-v0 -t 00:45:00 train.sbatch
#   sbatch --export=ALL,TASK=Chase-P2-Rough-v0,MAX_ITER=3000 -t 01:30:00 train.sbatch
# (the Chase tasks carry their own per-joint torque limits; VAID_TORQUE_LIMIT only affects the Mevius2 tasks)
set -euo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source /scratch/$USER/isaac/vaid/lab3/amarel/config.sh
TASK=${TASK:-Mevius2-Velocity-Flat-v0}
NUM_ENVS=${NUM_ENVS:-4096}
RUN_NAME=${RUN_NAME:-${TASK#Mevius2-}}
ITER_ARGS=(); [ -n "${MAX_ITER:-}" ] && ITER_ARGS=(--max_iterations "$MAX_ITER")
if [ "${SMOKE:-0}" = 1 ]; then NUM_ENVS=256; ITER_ARGS=(--max_iterations 5); RUN_NAME=$RUN_NAME-smoke; fi
export VAID_CLIP=${VAID_CLIP:-pace} VAID_TORQUE_LIMIT=${VAID_TORQUE_LIMIT:-60}
echo "== $(date) $(hostname) job $SLURM_JOB_ID restart ${SLURM_RESTART_COUNT:-0}: $TASK, $NUM_ENVS envs, run $RUN_NAME, clip $VAID_CLIP, torque $VAID_TORQUE_LIMIT"
nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader
unpack_env
cd "$ISAACLAB"
RESUME=()
if [ "${SMOKE:-0}" != 1 ] && compgen -G "$RUNS/rsl_rl/*/*_$RUN_NAME/model_*.pt" >/dev/null; then
  PREV=$(ls -t "$RUNS"/rsl_rl/*/*_"$RUN_NAME"/model_*.pt | head -1); RESUME=(--checkpoint "$PREV"); echo "resuming from $PREV"
fi
requeue() { echo "$(date) wall limit near: requeueing"; scontrol requeue "$SLURM_JOB_ID"; exit 0; }
trap requeue USR1
uv run isaaclab train --rl_library rsl_rl --task "$TASK" --num_envs "$NUM_ENVS" --run_name "$RUN_NAME" --seed "${SEED:-42}" "${ITER_ARGS[@]}" "${RESUME[@]}" &
TRAIN=$!
# log flood guard (a per-step physics warning once produced a 61 GB log in the microduck runs)
LOG=$SLOGS/${SLURM_JOB_NAME}-${SLURM_JOB_ID}.out
( while kill -0 $TRAIN 2>/dev/null; do sleep 60; if [ -f "$LOG" ] && [ "$(stat -c %s "$LOG")" -gt $((2 * 1024 * 1024 * 1024)) ]; then echo "LOG FLOOD: aborting"; kill $TRAIN; exit 0; fi; done ) &
wait $TRAIN
echo "TRAIN DONE $(date)"
