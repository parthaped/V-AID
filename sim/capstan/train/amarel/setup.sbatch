#!/bin/bash
#SBATCH -J capstan-setup
#SBATCH -p gpu
#SBATCH --constraint="adalovelace|ampere"
#SBATCH --gres=gpu:1
#SBATCH --exclude=gpuk[001-018],gpu029
#SBATCH -c 2
#SBATCH --mem=16G
#SBATCH -t 00:25:00
#SBATCH -o /home/%u/vaid-work/slurm/%x-%j.out
# One short job before any training of the capstan dog: converts its MJCF to USD, lists its bodies and tasks, and
# runs 5 iterations on 256 robots, first with the coupled actuator (the robot) and, only if that fails, with stock
# actuators, to tell a model problem from an actuator problem. Rerun whenever capstan/mjcf or the package changes.
#   sbatch /scratch/$USER/isaac/vaid/lab3/capstan_train/amarel/setup.sbatch
set -uo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source "${CAPSTAN_TRAIN:-/scratch/$USER/isaac/vaid/lab3/capstan_train}/amarel/config.sh"
echo "== node $(hostname)"; nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader
unpack_env
link_capstan
cd "$ISAACLAB"
echo "Isaac Lab @ $(cat .commit 2>/dev/null || echo unknown)"
if [ "${PEEK:-1}" = 1 ]; then
  A=source/isaaclab/isaaclab/actuators
  ls $A
  for f in actuator_base.py actuator_pd.py actuator_pd_cfg.py actuator_base_cfg.py actuator_cfg.py; do
    if [ -f "$A/$f" ]; then echo "======== $f"; grep -v "^\s*#" "$A/$f" | head -400; fi
  done
  echo "======== use_newton_actuators"; grep -rn "use_newton_actuators" source/isaaclab*/ --include=*.py | head -30
  echo "======== actuator calls in the articulation"; grep -rn "\.compute(\|_apply_actuator_model\|def write_data_to_sim" source/isaaclab_newton/isaaclab_newton/assets/articulation/*.py source/isaaclab/isaaclab/assets/articulation/*.py 2>/dev/null | head -30
fi
ASSET=${ASSET:-capstan_dog}                              # the tree to convert: capstan/mjcf/$ASSET.xml
echo "== MJCF -> USD ($ASSET from $CAP)"
mkdir -p "$USD"
uv run python scripts/tools/convert_mjcf.py "$CAP/capstan/mjcf/$ASSET.xml" "$USD/$ASSET.usd" || { echo "CONVERT FAILED"; exit 2; }
ls -R "$USD/$ASSET" | head -20
echo "== rigid bodies"; uv run python "$BASE/amarel/inspect_usd.py" "$USD/$ASSET"
echo "== registered tasks"; uv run isaaclab list_envs --keyword Capstan
smoke() {
  echo "== smoke: $1"
  timeout 600 uv run isaaclab train --rl_library rsl_rl --task "$1" --num_envs 256 --run_name "$1-smoke" --seed 42 --max_iterations 5 2>&1 | tail -${TAIL:-150}
  return ${PIPESTATUS[0]}
}
if smoke Capstan-Flat-v0; then echo "SMOKE OK: coupled actuator"; else
  echo "SMOKE FAILED: coupled actuator (exit $?). Trying stock actuators to see whether the model and task are sound."
  if smoke Capstan-Box-Flat-v0; then echo "SMOKE OK: stock actuators only"; else echo "SMOKE FAILED: stock actuators too"; fi
fi
echo SETUP DONE
