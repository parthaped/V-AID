#!/bin/bash
#SBATCH -J capstan-train
#SBATCH -p gpu
#SBATCH --constraint="adalovelace|ampere"
#SBATCH --gres=gpu:1
#SBATCH --exclude=gpuk[001-018],gpu029
#SBATCH -c 2
#SBATCH --mem=24G
#SBATCH -t 01:15:00
#SBATCH -o /home/%u/vaid-work/slurm/%x-%j.out
# Several capstan tasks trained one after another in one allocation (one wait in the queue instead of one each),
# each exported as train.sbatch does. A run that fails does not stop the ones after it.
#   RUN_LIST is a +-separated list of task:play_task:run_name, for example
#   sbatch --export=ALL,RUN_LIST=Capstan-Stride-v0:Capstan-Stride-Play-v0:capstan_stride_s1+Capstan-Hop-v0:Capstan-Hop-Play-v0:capstan_hop_h1 .../train_set.sbatch
set -uo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source "${CAPSTAN_TRAIN:-/scratch/$USER/isaac/vaid/lab3/capstan_train}/amarel/config.sh"
NUM_ENVS=${NUM_ENVS:-4096}
ITER_ARGS=(); [ -n "${MAX_ITER:-}" ] && ITER_ARGS=(--max_iterations "$MAX_ITER")
# TRAIN_ARGS: more arguments for the trainer, split on spaces. To go on from an earlier run's weights, give the
# checkpoint's full path (this Isaac Lab has no --load_run, and --resume is read as --resume_optimizer_state):
#   TRAIN_ARGS="--checkpoint /home/$USER/vaid-work/runs/rsl_rl/capstan_flat/2026-12-04_08-30-38_kbr_hop_5/model_1999.pt"
EXTRA_ARGS=(); [ -n "${TRAIN_ARGS:-}" ] && read -ra EXTRA_ARGS <<< "$TRAIN_ARGS"
echo "== $(date) $(hostname) job $SLURM_JOB_ID: $RUN_LIST, $NUM_ENVS envs, seed ${SEED:-42}, package $CAP, more: ${TRAIN_ARGS:-none} ${MAX_ITER:+max $MAX_ITER}"
nvidia-smi --query-gpu=name,memory.used,memory.total --format=csv,noheader
unpack_env
link_capstan
cd "$ISAACLAB"
LOG=$SLOGS/${SLURM_JOB_NAME}-${SLURM_JOB_ID}.out
IFS='+' read -ra LIST <<< "$RUN_LIST"
for item in "${LIST[@]}"; do
  IFS=':' read -r TASK PLAY_TASK RUN_NAME <<< "$item"
  echo "==== RUN $RUN_NAME: $TASK $(date)"
  uv run isaaclab train --rl_library rsl_rl --task "$TASK" --num_envs "$NUM_ENVS" --run_name "$RUN_NAME" --seed "${SEED:-42}" "${ITER_ARGS[@]}" "${EXTRA_ARGS[@]}" &
  TRAIN=$!
  # log flood guard (a per-step physics warning once produced a 61 GB log in the microduck runs)
  ( while kill -0 $TRAIN 2>/dev/null; do sleep 60; if [ -f "$LOG" ] && [ "$(stat -c %s "$LOG")" -gt $((2 * 1024 * 1024 * 1024)) ]; then echo "LOG FLOOD: aborting"; kill $TRAIN; exit 0; fi; done ) &
  wait $TRAIN; RC=$?
  echo "TRAIN DONE $RUN_NAME $(date) exit $RC"
  if [ $RC -ne 0 ]; then echo "RUN FAILED $RUN_NAME"; continue; fi
  CKPT=$(ls -t "$RUNS"/rsl_rl/*/*_"$RUN_NAME"/model_*.pt 2>/dev/null | head -1)
  echo "== export $CKPT"
  # the playback loop never ends headless; the export happens first, so cut it off after a few minutes
  timeout --signal=INT 240 uv run isaaclab play --rl_library rsl_rl --task "$PLAY_TASK" --num_envs 16 --checkpoint "$CKPT" 2>&1 | tail -40 || echo "play exited (timeout = expected)"
  ls -la "$(dirname "$CKPT")/exported" && echo "RUN OK $RUN_NAME"
done
echo ALL DONE
