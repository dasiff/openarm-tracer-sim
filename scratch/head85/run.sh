#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim/scratch/head85
source /home/vboxuser/projects/openarm-tracer-sim/.venv/bin/activate
export MUJOCO_GL=egl
rm -f four.log
python four.py > four.log 2>&1; echo EXIT $? >> four.log
