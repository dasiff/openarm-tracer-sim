#!/bin/bash
cd /home/vboxuser/projects/ot-night-1 && source .venv/bin/activate
export MUJOCO_GL=egl CAP_GB=5
TS=$(date +%Y%m%d_%H%M%S)
for S in 1 2 3; do
  OUT=data/runs/gate1_s${S}_$TS
  flock /tmp/overnight_sim.lock bash experiments/run_capped.sh data/logs/gate1_s${S}_$TS.log python experiments/pipeline_pick_place_run.py --seed $S --perception --out $OUT
  echo "seed $S exit $? out $OUT" >> data/logs/gate1_chain_$TS.txt
done
echo CHAIN_DONE >> data/logs/gate1_chain_$TS.txt
