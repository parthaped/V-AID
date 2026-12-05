#!/bin/bash
#SBATCH -J capstan-train
#SBATCH -p gpu
#SBATCH --constraint="adalovelace|ampere"
#SBATCH --gres=gpu:1
#SBATCH --exclude=gpuk[001-018],gpu029
#SBATCH -c 2
#SBATCH --mem=24G
#SBATCH -t 01:00:00
#SBATCH -o /home/%u/vaid-work/slurm/%x-%j.out
# Train the capstan dog's flat-ground gait on one GPU (Isaac Lab 3 + Newton, headless), then export the policy.
#   sbatch --export=ALL,RUN_NAME=capstan_flat_r1 /scratch/$USER/isaac/vaid/lab3/capstan_train/amarel/train.sbatch
#   sbatch --export=ALL,RUN_NAME=capstan_flat_r2,MAX_ITER=3000 -t 02:00:00 .../train.sbatch
set -uo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source "${CAPSTAN_TRAIN:-/scratch/$USER/isaac/vaid/lab3/capstan_train}/amarel/config.sh"
TASK=${TASK:-Capstan-Flat-v0}
PLAY_TASK=${PLAY_TASK:-Capstan-Flat-Play-v0}
NUM_ENVS=${NUM_ENVS:-4096}
RUN_NAME=${RUN_NAME:-capstan_flat}
ITER_ARGS=(); [ -n "${MAX_ITER:-}" ] && ITER_ARGS=(--max_iterations "$MAX_ITER")
echo "== $(date) $(hostname) job $SLURM_JOB_ID: $TASK, $NUM_ENVS envs, run $RUN_NAME, seed ${SEED:-42}, package $CAP"
nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader
unpack_env
link_capstan
cd "$ISAACLAB"
uv run isaaclab train --rl_library rsl_rl --task "$TASK" --num_envs "$NUM_ENVS" --run_name "$RUN_NAME" --seed "${SEED:-42}" "${ITER_ARGS[@]}" &
TRAIN=$!
# log flood guard (a per-step physics warning once produced a 61 GB log in the microduck runs)
LOG=$SLOGS/${SLURM_JOB_NAME}-${SLURM_JOB_ID}.out
( while kill -0 $TRAIN 2>/dev/null; do sleep 60; if [ -f "$LOG" ] && [ "$(stat -c %s "$LOG")" -gt $((2 * 1024 * 1024 * 1024)) ]; then echo "LOG FLOOD: aborting"; kill $TRAIN; exit 0; fi; done ) &
wait $TRAIN; RC=$?
echo "TRAIN DONE $(date) exit $RC"
[ $RC -eq 0 ] || exit $RC
CKPT=$(ls -t "$RUNS"/rsl_rl/*/*_"$RUN_NAME"/model_*.pt | head -1)
echo "== export $CKPT"
# the playback loop never ends headless; the export happens first, so cut it off after a few minutes
timeout --signal=INT 240 uv run isaaclab play --rl_library rsl_rl --task "$PLAY_TASK" --num_envs 16 --checkpoint "$CKPT" 2>&1 | tail -40 || echo "play exited (timeout = expected)"
ls -la "$(dirname "$CKPT")/exported"
echo ALL DONE
