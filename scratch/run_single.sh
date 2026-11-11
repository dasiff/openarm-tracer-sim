#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
python scratch/single_stance.py 0.591 1.003 -60 0.1 > data/logs/single_new_0591.log 2>&1
cd scratch/head85 && python single.py 0.591 1.003 -60 0.1 > single_head_0591.log 2>&1; cd /home/vboxuser/projects/openarm-tracer-sim
echo ALLDONE >> data/logs/single_new_0591.log
