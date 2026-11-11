#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
python scratch/per_task_51_reseed.py > data/logs/per_task_51_reseed_20261109.log 2>&1; echo "EXIT $?" >> data/logs/per_task_51_reseed_20261109.log
