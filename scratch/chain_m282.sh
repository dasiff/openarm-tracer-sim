#!/bin/bash
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
TS=$(date +%Y%m%d_%H%M%S)
LOG=data/logs/m282_chain_$TS.log
ANS=data/logs/m282/$TS
mkdir -p $ANS
stamp(){ echo "$(date '+%F %T') $*" | tee -a $LOG; }
stamp "CHAIN M282 start; procs $(pgrep -af -i 'mujoco|python.*teleop' | grep -v pgrep | wc -l); free $(free -m | awk '/Mem/{print $7}') MB"
stamp "six-run logged start (all six, so rows 17 and 24 keep their process context)"
python experiments/stance_failure_six_run.py logged $ANS/six_logged.jsonl > $ANS/six_logged.log 2>&1; stamp "six-run logged exit $?"
python - $ANS > $ANS/replay_list.txt <<'PY'
import json, sys
d = sys.argv[1]
for l in open(f"{d}/six_logged.jsonl"):
    r = json.loads(l)
    if r.get("event") == "answer" and r.get("record_id") and r["overnight_row"] in (17, 24):
        print(r["overnight_row"], r["record_id"], r["record_file"], r["ok"])
PY
while read ROW RID FILE OK; do
  stamp "replay row $ROW record $RID (saved ok=$OK) start; free $(free -m | awk '/Mem/{print $7}') MB; procs $(pgrep -af -i 'mujoco|python.*teleop' | grep -v pgrep | wc -l)"
  S=$(date +%s)
  python experiments/stance_failure_replay.py $FILE $RID > $ANS/replay_$ROW.log 2>&1; RC=$?
  stamp "replay row $ROW exit $RC in $(( $(date +%s) - S )) s"
done < $ANS/replay_list.txt
stamp "full_check_test start; free $(free -m | awk '/Mem/{print $7}') MB"
S=$(date +%s)
timeout 300 python experiments/full_check_test.py > $ANS/full_check_test.log 2>&1; RC=$?
stamp "full_check_test exit $RC in $(( $(date +%s) - S )) s"
stamp "CHAIN_M282 DONE"
