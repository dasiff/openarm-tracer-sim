#!/bin/bash
# M283 chain: one MuJoCo process at a time. Logs in data/logs/m283/20261109_185835
set -u
cd /home/vboxuser/projects/openarm-tracer-sim
source .venv/bin/activate
D=data/logs/m283/20261109_185835
C=$D/chain.log
say() { echo "$(date '+%F %T') $*" >> $C; }
say "CHAIN M283 start; procs $(pgrep -fc 'mujoco|python.*(replay|six_run|full_check|order_test)')"
say "six-run logged start (new seed code, rows 17,18,21,24,37,45)"
bash experiments/run_capped.sh $D/six_logged.log python experiments/stance_failure_six_run.py logged $D/six_logged.jsonl
say "six-run logged exit $?"
python -I - "$D" <<'PY'
import json, sys
d = sys.argv[1]
ans = [json.loads(l) for l in open(d + "/six_logged.jsonl") if '"answer"' in l]
seeds, files = {}, {}
for a in ans:
    rid, f = a.get("record_id"), a.get("record_file")
    if rid is None:
        continue
    for line in open(f):
        r = json.loads(line)
        if r.get("id") == rid:
            seeds[str(a["overnight_row"])] = r["seed"]
            files[str(a["overnight_row"])] = [rid, f]
json.dump({"seeds": seeds, "records": files}, open(d + "/seeds.json", "w"), indent=1)
print(json.dumps({"seeds": seeds, "records": files}, indent=1))
PY
say "seeds extracted"
for row in 18 21 37 45; do
  read RID FILE < <(python -I -c "import json;r=json.load(open('$D/seeds.json'))['records']['$row'];print(r[0],r[1])")
  say "replay row $row record $RID start"
  bash experiments/run_capped.sh $D/replay_$row.log python experiments/stance_failure_replay.py $FILE $RID
  say "replay row $row exit $?"
done
SEEDS=$(python -I -c "import json;print(json.dumps(json.load(open('$D/seeds.json'))['seeds']))")
say "order given start: rows 17,18,21,45"
bash experiments/run_capped.sh $D/order_given.log python experiments/stance_failure_order_test.py 17,18,21,45 "$SEEDS" $D/order_given.jsonl
say "order given exit $?"
say "order reverse start: rows 45,21,18,17"
bash experiments/run_capped.sh $D/order_reverse.log python experiments/stance_failure_order_test.py 45,21,18,17 "$SEEDS" $D/order_reverse.jsonl
say "order reverse exit $?"
say "full_check_test start"
bash experiments/run_capped.sh $D/full_check_test.log python experiments/full_check_test.py
say "full_check_test exit $?"
say "CHAIN_M283 DONE"
