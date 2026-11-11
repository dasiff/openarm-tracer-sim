#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
python experiments/scene_heights_test.py > data/logs/commit_check_scene_heights_20261109.log 2>&1; echo "EXIT $?" >> data/logs/commit_check_scene_heights_20261109.log
python experiments/full_check_test.py > data/logs/commit_check_full_check_20261109.log 2>&1; echo "EXIT $?" >> data/logs/commit_check_full_check_20261109.log
echo ALLDONE > data/logs/commit_check_status.txt
