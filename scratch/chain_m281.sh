#!/bin/bash
# M281 chain (scratch, not in git): six-candidate logged run, control run, comparison, then one replay per saved record (one process at a time).
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
export MUJOCO_GL=egl
TS=$(date +%Y%m%d_%H%M%S)
LOG=data/logs/m281_chain_$TS.log
ANS=data/logs/m281/$TS
mkdir -p data/logs/m281 $ANS
stamp(){ echo "$(date '+%F %T') $*" | tee -a $LOG; }
stamp "CHAIN start $TS; procs: $(pgrep -af -i 'mujoco|python.*teleop' | grep -v pgrep | wc -l); free: $(free -m | awk '/Mem/{print $7}') MB available"
stamp "six-run logged start"
python experiments/stance_failure_six_run.py logged $ANS/six_logged.jsonl > $ANS/six_logged.log 2>&1; stamp "six-run logged exit $?"
stamp "six-run control start; free: $(free -m | awk '/Mem/{print $7}') MB available"
python experiments/stance_failure_six_run.py control $ANS/six_control.jsonl > $ANS/six_control.log 2>&1; stamp "six-run control exit $?"
python - $ANS <<'PY' | tee -a $LOG
import json, sys
d = sys.argv[1]
a = [json.loads(l) for l in open(f"{d}/six_logged.jsonl") if '"answer"' in l]
b = [json.loads(l) for l in open(f"{d}/six_control.jsonl") if '"answer"' in l]
same = all((x["ok"], x["failed"], x["reason"]) == (y["ok"], y["failed"], y["reason"]) for x, y in zip(a, b)) and len(a) == len(b) == 6
print("COMPARE logged vs control (6 answers, ok/failed/reason):", "IDENTICAL" if same else "DIFFERENT")
for x, y in zip(a, b):
    print(" ", x["overnight_row"], x["stance"], "logged", x["ok"], x["failed"], "| control", y["ok"], y["failed"], "| same" if (x["ok"], x["failed"], x["reason"]) == (y["ok"], y["failed"], y["reason"]) else "| DIFFERENT")
PY
python - $ANS > $ANS/replay_list.txt <<'PY'
import json, sys
d = sys.argv[1]
for l in open(f"{d}/six_logged.jsonl"):
    r = json.loads(l)
    if r.get("event") == "answer" and r.get("record_id"):
        print(r["overnight_row"], r["record_id"], r["record_file"], r["ok"])
PY
while read ROW RID FILE OK; do
  stamp "replay row $ROW record $RID (saved ok=$OK) start; free: $(free -m | awk '/Mem/{print $7}') MB available; procs: $(pgrep -af -i 'mujoco|python.*teleop' | grep -v pgrep | wc -l)"
  S=$(date +%s)
  python experiments/stance_failure_replay.py $FILE $RID > $ANS/replay_$ROW.log 2>&1; RC=$?
  stamp "replay row $ROW exit $RC in $(( $(date +%s) - S )) s"
done < $ANS/replay_list.txt
stamp "CHAIN_M281 DONE"
