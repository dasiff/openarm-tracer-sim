#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl OPENARM_SIGNAL_TRACE=1
ST=data/logs/sagsep/status.txt; rm -f $ST
for m in on off; do echo "START $m $(date +%H:%M:%S)" >> $ST; MOCK_TRIM=$m timeout 2400 python scratch/mock_probe.py data/logs/sagsep/$m > data/logs/sagsep/$m.log 2>&1; echo "END $m exit=$? $(date +%H:%M:%S)" >> $ST; done; echo ALLDONE >> $ST
