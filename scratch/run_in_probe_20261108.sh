#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
rm -rf data/logs/in_probe_20261108
timeout 1500 python scratch/in_move_probe.py data/logs/in_probe_20261108 > data/logs/in_probe_20261108.log 2>&1
echo "EXIT $?" >> data/logs/in_probe_20261108.log
