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
# Prints the reward, observation, termination and command code of the packed Isaac Lab env (it only exists unpacked
# on a GPU node's /tmp), so new reward terms are written against the code that will run. Links nothing, so it can
# share a node with a training job.
set -euo pipefail
mkdir -p /home/$USER/vaid-work/slurm
source /scratch/$USER/isaac/vaid/lab3/amarel/config.sh
unpack_env
cd "$ISAACLAB"
echo "commit $(cat .commit 2>/dev/null || echo unknown)"
V=source/isaaclab_tasks/isaaclab_tasks/core/velocity
M=source/isaaclab/isaaclab/envs/mdp
ls $V $V/mdp $M
for f in $V/mdp/rewards.py $V/mdp/terminations.py $V/velocity_env_cfg.py $M/rewards.py $M/observations.py $M/terminations.py; do
  if [ -f "$f" ]; then echo "======== $f"; grep -v "^\s*#" "$f" | grep -v "^\s*$"; fi
done
echo "======== contact sensor data"; C=$(ls source/isaaclab*/isaaclab*/sensors/contact_sensor/*data*.py 2>/dev/null); echo $C
for f in $C; do echo "==== $f"; grep -n "def \|property\|class " "$f" | head -80; done
echo "======== manager term base"; grep -n "class ManagerTermBase" -A 60 source/isaaclab/isaaclab/managers/manager_base.py | grep -v '^\s*$' | head -90
echo "======== episode length / step dt"; grep -n "episode_length_buf\|def step_dt\|def max_episode_length" source/isaaclab/isaaclab/envs/manager_based_rl_env.py source/isaaclab/isaaclab/envs/manager_based_env.py | head -20
echo "======== articulation data: root and joints"; D=$(ls source/isaaclab_newton/isaaclab_newton/assets/articulation/articulation_data.py); grep -n "def root_pos_w\|def root_lin_vel_w\|def root_lin_vel_b\|def joint_pos\b\|def joint_vel\b\|def projected_gravity_b\|def root_quat_w\|def root_ang_vel_b\|def body_pos_w\|def default_joint_pos" -A 6 $D | head -120
echo PEEK DONE
