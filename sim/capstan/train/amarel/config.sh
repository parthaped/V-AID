# Paths for training the capstan dog on Amarel. Sourced by every sbatch here, after the CHASE training's own config
# (sim/isaaclab3/amarel/config.sh), which is used as it is: the same packed Isaac Lab env, the same work folders.
# The capstan package is linked into the node-local Isaac Lab beside the MEVIUS2 / CHASE package for the length of
# the job and unlinked when the job ends, so a later CHASE job on the same node never imports it.
source /scratch/$USER/isaac/vaid/lab3/amarel/config.sh
# CAPSTAN_TRAIN picks another copy of this folder, for a trial trained beside the draft (capstan_train_kb: all knees back).
# Jobs trained from the SAME copy of this folder may share a node: each keeps its own copy of the package on the
# node, the link points at whichever started last, and a job that ends hands the link to one still running. Jobs
# from two different copies (the mirrored and the knees-back package) must still not share a node at the same time.
CAP=${CAPSTAN_TRAIN:-$BASE/capstan_train}                # synced from sim/capstan/train on the laptop
CAP_LINK=$ISAACLAB/source/isaaclab_tasks/isaaclab_tasks/contrib/capstan

link_capstan() {
  CAP_LOCAL="$LOCAL/vaid_capstan_${SLURM_JOB_ID:-$$}"
  rm -rf "$CAP_LOCAL"; mkdir -p "$CAP_LOCAL"
  cp -r "$CAP/capstan" "$CAP_LOCAL/capstan"
  ln -sfn "$CAP_LOCAL/capstan" "$CAP_LINK"
  trap unlink_capstan EXIT
}

unlink_capstan() {
  rm -rf "$CAP_LOCAL"
  if [ "$(readlink "$CAP_LINK" 2>/dev/null)" = "$CAP_LOCAL/capstan" ]; then
    local other
    other=$(ls -d "$LOCAL"/vaid_capstan_*/capstan 2>/dev/null | head -1)
    if [ -n "$other" ]; then ln -sfn "$other" "$CAP_LINK"; else rm -f "$CAP_LINK"; fi
  fi
}
