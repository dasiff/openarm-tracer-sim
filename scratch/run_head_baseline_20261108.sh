#!/bin/bash
W=/tmp/claude-1000/-home-vboxuser-projects-openarm-tracer-sim/354dc070-37fe-4c39-9ca5-abb4551e6079/scratchpad/head_wt
cd "$W" || exit 1
source .venv/bin/activate
export MUJOCO_GL=egl
ST="$W/data/logs/head_baseline_status_20261108.txt"
for t in full_check_test transit_clearance_test stance_select_test stance_select_moved_test mpvi_pipeline_test; do
  log="$W/data/logs/head_${t}_20261108.log"
  echo "START $t $(date +%H:%M:%S)" >> "$ST"
  timeout 3000 python experiments/$t.py > "$log" 2>&1
  echo "END $t exit=$? $(date +%H:%M:%S) log=$log" >> "$ST"
done
echo ALLDONE >> "$ST"
