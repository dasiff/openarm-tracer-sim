#!/bin/bash
# Hang reproduction (item 19a, Dec 13): runs stance_select_pipeline_test through the time-limited runner (experiments/run_timed.py, M630),
# one run after the other, each under run_capped.sh (CAP_GB=6, SIM_MAX_JOBS=2), with 150 s between runs (fair sharing with other workers).
# usage (detached, in tmux):  bash experiments/hang_repro.sh <STAMP>                       three normal runs (RUNS=3)
#                             RUNS=1 LIMIT=60 bash experiments/hang_repro.sh <STAMP>       one forced timeout (--limit 60 s, the runner's own option)
# Logs: data/logs/hang_repro_<STAMP>/ (run<N>.log = run_capped log; results.txt = one line per run: exit, wall time, admission wait)
# The runner's own log: data/logs/suite_hang_repro_<STAMP>_runner.log; captures (on TIMEOUT): data/logs/suite_hang_repro_<STAMP>/hang_<test>_<HHMMSS>/
# Nothing is stopped by this script except the test process the runner started (the runner handles that).
cd "$(dirname "$0")/.."
STAMP=${1:?usage: bash experiments/hang_repro.sh STAMP}
RUNS=${RUNS:-3}
LIMIT=${LIMIT:-}
TEST=stance_select_pipeline_test
TAG=hang_repro_${STAMP}
LOGDIR=data/logs/hang_repro_${STAMP}
mkdir -p "$LOGDIR"
RES="$LOGDIR/results.txt"
extra=()
[ -n "$LIMIT" ] && extra=(--limit "$LIMIT")
echo "start $(date -u +%FT%TZ) runs $RUNS limit_override '${LIMIT:-none}' test $TEST tag $TAG" >> "$RES"
for i in $(seq 1 "$RUNS"); do
  t0=$(date +%s)
  echo "run $i start $(date -u +%T)" >> "$RES"
  SIM_MAX_JOBS=2 CAP_GB=6 bash experiments/run_capped.sh "$LOGDIR/run$i.log" \
    python experiments/run_timed.py --name "$TEST" --tag "$TAG" "${extra[@]}" -- python experiments/$TEST.py
  code=$?
  t1=$(date +%s)
  adm=$(grep -o 'admitted at [0-9:]* after [0-9]* s' "$LOGDIR/run$i.log" | tail -1)
  echo "run $i exit $code wall $((t1-t0)) s end $(date -u +%T) ($adm)" >> "$RES"
  if [ "$i" -lt "$RUNS" ]; then sleep 150; fi
done
echo "ALL_DONE $(date -u +%T)" >> "$RES"
