#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl OPENARM_SIGNAL_TRACE=1
ST=data/logs/pt/status.txt; rm -f $ST
echo "START mock $(date +%H:%M:%S)" >> $ST; MOCK_TRIM=on timeout 2400 python scratch/mock_probe.py data/logs/pt/mock > data/logs/pt/mock.log 2>&1; echo "END mock exit=$? $(date +%H:%M:%S)" >> $ST
for t in full_check_test scene_heights_test transit_clearance_test stance_select_test stance_select_moved_test mpvi_pipeline_test; do echo "START $t $(date +%H:%M:%S)" >> $ST; timeout 3000 python experiments/$t.py > data/logs/pt/$t.log 2>&1; echo "END $t exit=$? $(date +%H:%M:%S)" >> $ST; done
echo ALLDONE >> $ST
