#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
ST=data/logs/guardoff_status_20261108.txt
rm -f $ST
for t in full_check_test transit_clearance_test stance_select_test stance_select_moved_test; do
  log=data/logs/guardoff_${t}_20261108.log
  echo "START $t $(date +%H:%M:%S)" >> $ST
  timeout 3000 python experiments/$t.py > $log 2>&1
  echo "END $t exit=$? $(date +%H:%M:%S) log=$log" >> $ST
done
echo "START mpvi_pipeline_test $(date +%H:%M:%S)" >> $ST
rm -rf data/logs/guardoff_mpvi_run_20261108
timeout 3000 python experiments/mpvi_pipeline_test.py --keep data/logs/guardoff_mpvi_run_20261108 > data/logs/guardoff_mpvi_pipeline_test_20261108.log 2>&1
echo "END mpvi_pipeline_test exit=$? $(date +%H:%M:%S)" >> $ST
echo "START probe $(date +%H:%M:%S)" >> $ST
rm -rf data/logs/guardoff_probe_20261108
timeout 1500 python scratch/in_move_probe.py data/logs/guardoff_probe_20261108 > data/logs/guardoff_probe_20261108.log 2>&1
echo "END probe exit=$? $(date +%H:%M:%S)" >> $ST
echo ALLDONE >> $ST
