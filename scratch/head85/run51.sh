#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim/scratch/head85
source /home/vboxuser/projects/openarm-tracer-sim/.venv/bin/activate
export MUJOCO_GL=egl
python per51_head.py > head_51_reseed.log 2>&1; echo "EXIT $?" >> head_51_reseed.log
