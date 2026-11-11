#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
rm -rf data/logs/rep/moved_off2
python scratch/moved_probe.py data/logs/rep/moved_off2 > data/logs/rep/moved_off2.log 2>&1
echo "EXIT $?" >> data/logs/rep/moved_off2.log
