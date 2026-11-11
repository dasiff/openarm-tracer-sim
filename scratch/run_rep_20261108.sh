#!/bin/bash
REAL=/home/vboxuser/projects/openarm-tracer-sim
R=/tmp/claude-1000/-home-vboxuser-projects-openarm-tracer-sim/354dc070-37fe-4c39-9ca5-abb4551e6079/scratchpad/rep
ST=$REAL/data/logs/rep/status.txt
export MUJOCO_GL=egl
source $REAL/.venv/bin/activate
rm -f $ST
run() { # name dir command...
  name=$1; dir=$2; shift 2
  echo "START $name $(date +%H:%M:%S)" >> $ST
  (cd $dir && "$@") > $REAL/data/logs/rep/$name.log 2>&1
  echo "END $name exit=$? $(date +%H:%M:%S)" >> $ST
}
for k in 1 2; do
  run a$k $REAL python experiments/mpvi_pipeline_test.py --keep data/logs/rep/a$k
done
for k in 1 2; do
  run b$k $R/cpHoff python experiments/mpvi_pipeline_test.py --keep data/logs/rep/b$k
done
for k in 1 2; do
  run c$k $R/cpGon python experiments/mpvi_pipeline_test.py --keep data/logs/rep/c$k
done
for k in 1 2; do
  run d$k $R/cpGonHoff python experiments/mpvi_pipeline_test.py --keep data/logs/rep/d$k
done
OPENARM_SIGNAL_TRACE=1 run trace $REAL python experiments/mpvi_pipeline_test.py --keep data/logs/rep/trace
OPENARM_SIGNAL_TRACE=1 run sagoff $R/cpSagOff python experiments/mpvi_pipeline_test.py --keep data/logs/rep/sagoff
run moved_off $REAL python scratch/moved_probe.py data/logs/rep/moved_off
run moved_on $R/cpGon python scratch/moved_probe.py data/logs/rep/moved_on
echo ALLDONE >> $ST
