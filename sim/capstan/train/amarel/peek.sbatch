#!/bin/bash
#SBATCH -J capstan-peek
#SBATCH -p gpu
#SBATCH --constraint="adalovelace|ampere"
#SBATCH --gres=gpu:1
#SBATCH --exclude=gpuk[001-018],gpu029
#SBATCH -c 2
#SBATCH --mem=16G
#SBATCH -t 00:15:00
#SBATCH -o /home/%u/vaid-work/slurm/%x-%j.out
# Prints the actuator source of the packed Isaac Lab env (it only exists unpacked on a GPU node's /tmp), so the
# capstan dog's coupled hip and knee motors can be written against the code that will run, not against GitHub main.
set -euo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source /scratch/$USER/isaac/vaid/lab3/amarel/config.sh
unpack_env
cd "$ISAACLAB"
echo "commit $(cat .commit 2>/dev/null || echo unknown)"
A=source/isaaclab/isaaclab/actuators
ls $A
for f in actuator_base.py actuator_pd.py actuator_pd_cfg.py actuator_base_cfg.py actuator_cfg.py; do
  if [ -f "$A/$f" ]; then echo "======== $f"; cat "$A/$f"; fi
done
echo "======== types"; grep -n "class ArticulationActions" -A 40 source/isaaclab/isaaclab/utils/types.py || true
echo "======== where the articulation calls the actuators"
grep -rn "actuator.compute\|\.compute(" source/isaaclab_newton/isaaclab_newton/assets/articulation/*.py source/isaaclab/isaaclab/assets/articulation/*.py 2>/dev/null | head -20
echo PEEK DONE
