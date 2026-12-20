#!/bin/bash
# usage: bash experiments/overnight_checkpoint_chain.sh <tag> <seeds, e.g. "1 2 3"> [extra pipeline args...]
# Runs experiments/pipeline_pick_place_run.py --perception once per seed, one after the other, each through run_capped.sh (one simulation at a time).
# Output folders data/runs/<tag>_s<seed>_<stamp>; logs data/logs/<tag>_s<seed>_<stamp>.log; chain status data/logs/<tag>_chain_<stamp>.txt (last line CHAIN_DONE).
cd "$(dirname "$0")/.." && source .venv/bin/activate
TAG=$1; SEEDS=$2; shift 2
export MUJOCO_GL=egl CAP_GB=${CAP_GB:-6}
TS=$(date +%Y%m%d_%H%M%S)
for S in $SEEDS; do
  OUT=data/runs/${TAG}_s${S}_$TS
  flock /tmp/overnight_sim.lock bash experiments/run_capped.sh data/logs/${TAG}_s${S}_$TS.log python experiments/pipeline_pick_place_run.py --seed $S --perception --out $OUT "$@"
  echo "seed $S exit $? out $OUT" >> data/logs/${TAG}_chain_$TS.txt
done
echo CHAIN_DONE >> data/logs/${TAG}_chain_$TS.txt
