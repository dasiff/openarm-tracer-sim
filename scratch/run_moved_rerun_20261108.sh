#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
timeout 3000 python experiments/stance_select_moved_test.py > data/logs/guardoff_stance_select_moved_test_rerun_20261108.log 2>&1
echo "EXIT $?" >> data/logs/guardoff_stance_select_moved_test_rerun_20261108.log
