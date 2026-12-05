#!/bin/bash
#SBATCH -J vaid-setup
#SBATCH -p gpu
#SBATCH --constraint="adalovelace|ampere"
#SBATCH --gres=gpu:1
#SBATCH --exclude=gpuk[001-018],gpu029
#SBATCH -c 2
#SBATCH --mem=24G
#SBATCH -t 00:30:00
#SBATCH -o /home/%u/vaid-work/slurm/setup-%j.out
# Validates the packed Isaac Lab 3 + Newton env on a GPU node, converts the MJCF models (MEVIUS2 and the
# built robot, phase 1 and 2) to USD with the kit-less importer, installs our task package into Isaac Lab,
# and lists the tasks. Rerun it whenever a model in mevius2/mjcf changes.
set -euo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source /scratch/$USER/isaac/vaid/lab3/amarel/config.sh
echo "== node $(hostname)"; nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv
test -f "$ENV_TAR" || { echo "no $ENV_TAR"; exit 2; }
unpack_env
cd "$ISAACLAB"
echo "Isaac Lab main @ $(cat .commit 2>/dev/null || echo unknown)"
uv run python -c "import torch; assert torch.cuda.is_available(); print('torch', torch.__version__, torch.cuda.get_device_name(0))"
echo "== MJCF -> USD (kit-less importer)"
mkdir -p "$USD"
for MODEL in mevius2 chase_p1 chase_p2 chase_p1_reva chase_p2_reva; do
  test -f "$BASE/mevius2/mjcf/$MODEL.xml" || { echo "no $MODEL.xml (run sim/isaaclab3/make_chase_mjcf.py and sync)"; exit 2; }
  uv run python scripts/tools/convert_mjcf.py "$BASE/mevius2/mjcf/$MODEL.xml" "$USD/$MODEL.usd"
done
ls -R "$USD" | head -40
echo "== rigid bodies (sensor prim paths in the env configs must match)"
for MODEL in mevius2 chase_p1 chase_p2 chase_p1_reva chase_p2_reva; do echo "-- $MODEL"; uv run python "$BASE/amarel/inspect_usd.py" "$USD/$MODEL"; done
echo "== registered tasks"
uv run isaaclab list_envs --keyword Mevius2
uv run isaaclab list_envs --keyword Chase
echo SETUP OK
