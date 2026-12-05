# Shared paths for V-AID training on Amarel (Isaac Lab 3 + Newton). Sourced by every amarel/*.sbatch.
# Follows the microduck layout that ran on these nodes in Oct-Nov 2026 and the Amarel rules:
# nothing computational on login nodes; the packed Isaac Lab env is unpacked on node-local /tmp
# (importing tens of thousands of small files from GPFS is slow); everything a job writes goes
# to home, because /scratch on the GPU nodes (mounted as /scache) refused writes in Oct 2026.
BASE=/scratch/$USER/isaac/vaid/lab3                 # our package, MJCF and job scripts (synced from the laptop)
ENV_TAR=/scratch/$USER/microduck/isaaclab-env.tar   # Isaac Lab main @ b03345b + Newton + rsl_rl, packed by the microduck build
WORK=$HOME/vaid-work
RUNS=$WORK/runs                                     # rsl_rl checkpoints + tensorboard
SLOGS=$WORK/slurm
USD=$WORK/usd                                       # converted MEVIUS2 USD (small)
LOCAL=/tmp/$USER-isaaclab                           # same unpack path as the microduck jobs: a node that has it keeps it
ISAACLAB=$LOCAL/IsaacLab
export UV_CACHE_DIR=$WORK/cache/uv
export UV_PYTHON_INSTALL_DIR=$LOCAL/python
export UV_LINK_MODE=copy
export UV_NO_SYNC=1                                 # run the packed env as is: no re-resolve, no git
export GIT_PYTHON_REFRESH=quiet                     # rsl_rl imports GitPython; compute nodes have no git
export WARP_CACHE_PATH=$WORK/cache/warp
export XDG_CACHE_HOME=$WORK/cache/xdg
export TORCHINDUCTOR_CACHE_DIR=$WORK/cache/inductor TRITON_CACHE_DIR=$WORK/cache/triton
export OMNI_KIT_ACCEPT_EULA=YES
export MEVIUS2_USD_DIR=$USD
export VAID_CLIP_DIR=$BASE/clips
export PATH=/scratch/$USER/microduck/bin:$PATH      # uv
mkdir -p "$WORK" "$RUNS" "$SLOGS" "$USD" "$UV_CACHE_DIR" "$WARP_CACHE_PATH" "$XDG_CACHE_HOME"

unpack_env() {
  exec 9>"/tmp/$USER-isaaclab.lock"
  flock 9
  if [ ! -f "$LOCAL/.ready" ] || [ "$ENV_TAR" -nt "$LOCAL/.ready" ]; then
    rm -rf "$LOCAL"; mkdir -p "$LOCAL"
    local t=$(date +%s)
    tar -xf "$ENV_TAR" -C /tmp
    touch "$LOCAL/.ready"
    echo "unpacked env in $(( $(date +%s) - t )) s"
  fi
  flock -u 9
  ln -sfn "$RUNS" "$ISAACLAB/logs"
  # our task package, read from node-local /tmp
  rm -rf "$LOCAL/vaid"; mkdir -p "$LOCAL/vaid"
  cp -r "$BASE/mevius2" "$LOCAL/vaid/mevius2"
  ln -sfn "$LOCAL/vaid/mevius2" "$ISAACLAB/source/isaaclab_tasks/isaaclab_tasks/contrib/mevius2"
}
