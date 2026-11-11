#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
for t in scene_heights_test full_check_test transit_clearance_test stance_select_test stance_select_moved_test mpvi_pipeline_test; do
  log=data/logs/heights_${t}_20261108.log
  start=$(date +%H:%M:%S)
  echo "START $t $start" >> data/logs/heights_run_20261108.status
  timeout 3000 python experiments/$t.py > $log 2>&1
  echo "END $t exit=$? $(date +%H:%M:%S) log=$log" >> data/logs/heights_run_20261108.status
done
echo ALLDONE >> data/logs/heights_run_20261108.status
