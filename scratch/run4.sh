for t in stance_select_test stance_select_moved_test transit_clearance_test mpvi_pipeline_test; do
  MUJOCO_GL=egl timeout 3000 .venv/bin/python experiments/${t}.py > data/logs/m275_${t}_20261108_143741.log 2>&1
  echo "${t} exit $?" >> data/logs/m275_tests_20261108_143741.txt
done
echo DONE >> data/logs/m275_tests_20261108_143741.txt
