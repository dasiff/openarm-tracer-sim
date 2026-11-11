#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
TS=$(date +%Y%m%d_%H%M%S)
OUT=data/logs/m281_tests_$TS; mkdir -p $OUT
LOG=data/logs/m281_tests_chain_$TS.log
for t in full_check_test transit_clearance_test stance_select_test stance_select_moved_test stance_select_pipeline_test; do
  echo "$(date '+%F %T') start $t; free $(free -m | awk '/Mem/{print $7}') MB; procs $(pgrep -af -i 'mujoco|python.*teleop' | grep -v pgrep | wc -l)" >> $LOG
  S=$(date +%s)
  timeout 300 python experiments/$t.py > $OUT/$t.log 2>&1; RC=$?
  echo "$(date '+%F %T') $t exit $RC after $(( $(date +%s) - S )) s" >> $LOG
done
echo "$(date '+%F %T') TESTS_M281 DONE" >> $LOG
