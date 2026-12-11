#!/bin/bash
# The full test suite in two lanes (a faster version of run_tests.sh; same tests, same commands, same caps).
# usage (in a detached tmux session, rule 3 of CLAUDE.md):  bash experiments/run_tests_lanes.sh REFTAG [TAG]
#   REFTAG: a finished suite run whose durations and peak memory are used to plan (e.g. main84fdef2). TAG defaults to lanes_<time stamp>.
# What it does: the job list comes from run_tests.sh (LIST_ONLY=1). experiments/suite_lanes.py sorts the tests with the reference run:
#   - big tests (peak above 3 GB in the reference run, or no reference peak), and the ALWAYS_ALONE ones (arm_collision_test, cc_loop_tests, command_bridge_test),
#     run ALONE, one after another, phase 1;
#   - the small ones run in two LANES at the same time, phase 2 (lane1 and lane2 are balanced by reference duration, longest first).
#   Tests that share a cache file (SAME_LANE in suite_lanes.py) are kept in one lane so they never overlap.
# Caps: an ALONE test gets run_tests.sh's cap (4 GB; command_bridge_test 6 GB). A lane test gets its measured peak x 1.25 + 0.5 GB, rounded up to 0.1 GB, at most 4 GB.
# Admission: every job goes through run_capped.sh, which starts it only when the sum of the caps of the running jobs fits the 8 GB sim.slice budget
# and MemAvailable covers the cap plus 1 GB. Two lane jobs at most run at once (2 x 4 GB = 8 GB), so the total stays under the budget.
# Writes data/logs/suite_<TAG>_summary.txt in run_tests.sh's format (plus "=== PHASE" and "=== TOTAL wall" lines and the known-failing block), then ALL_DONE.
# Plan files: data/logs/suite_<TAG>_plan/ (jobs.txt, alone.txt, lane1.txt, lane2.txt, plan.txt).
cd "$(dirname "$0")/.."
source .venv/bin/activate
export MUJOCO_GL=egl
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1} OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} MKL_NUM_THREADS=${MKL_NUM_THREADS:-1}   # math-library threads pinned to 1 (decision M534)
REF=${1:?usage: bash experiments/run_tests_lanes.sh REFTAG [TAG]}
TAG=${2:-lanes_$(date +%Y%m%d_%H%M%S)}
SUM=data/logs/suite_${TAG}_summary.txt
PLAN=data/logs/suite_${TAG}_plan
mkdir -p "$PLAN"
LIST_ONLY=1 bash experiments/run_tests.sh > "$PLAN/jobs.txt" || { echo "run_tests.sh job listing failed; nothing run" >&2; exit 1; }
python experiments/suite_lanes.py --jobs "$PLAN/jobs.txt" --ref-tag "$REF" --logs data/logs --out "$PLAN" > "$PLAN/plan.txt" \
  || { echo "suite_lanes.py failed; nothing run (see $PLAN/plan.txt)" >&2; exit 1; }
cat "$PLAN/plan.txt"
echo "=== START $(date -u +%FT%TZ) HEAD $(git rev-parse HEAD)" >> "$SUM"

run_job() {  # args: name cap label command...   (one job through run_capped; the same summary lines as run_tests.sh)
  local name=$1 cap=$2 label=$3; shift 3
  echo "=== $name start $(date +%T) $label" >> "$SUM"
  CAP_GB=$cap bash experiments/run_capped.sh "data/logs/suite_${TAG}_${name}.log" "$@" < /dev/null      # stdin from /dev/null: a job must not eat the job list
  local code=$?
  echo "=== $name exit $code at $(date +%T): $(grep -E 'checks passed|cases|PASS|FAIL|Error' "data/logs/suite_${TAG}_${name}.log" | tail -1 | cut -c1-160)" >> "$SUM"
}
T0=$(date +%s)
# phase 1: the ALONE tests, one after the other
A0=$(date +%s)
while IFS='|' read -r name cap cmd; do
  [ -z "$name" ] && continue
  run_job "$name" "$cap" "phase alone" $cmd
done < "$PLAN/alone.txt"
echo "=== PHASE alone wall $(( $(date +%s) - A0 )) s" >> "$SUM"
# phase 2: lane1 and lane2 at the same time
lane() {  # args: lane file, lane number
  while IFS='|' read -r name cap cmd; do
    [ -z "$name" ] && continue
    run_job "$name" "$cap" "phase lanes lane $2" $cmd
  done < "$1"
}
L0=$(date +%s)
lane "$PLAN/lane1.txt" 1 &
lane "$PLAN/lane2.txt" 2 &
wait
echo "=== PHASE lanes wall $(( $(date +%s) - L0 )) s" >> "$SUM"
echo "=== TOTAL wall $(( $(date +%s) - T0 )) s" >> "$SUM"

# known failing tests (experiments/known_failing.txt): reported on their own lines, the failure is not hidden
while IFS='|' read -r kname kreason; do
  kname=$(echo "$kname" | xargs); [ -z "$kname" ] && continue; case "$kname" in \#*) continue;; esac
  kcode=$(grep "^=== $kname exit " "$SUM" | tail -1 | sed 's/.*exit \([0-9]*\).*/\1/')
  if [ "$kcode" = 0 ]; then echo "=== KNOWN now PASSES: $kname (remove it from experiments/known_failing.txt)" >> "$SUM"
  else echo "=== KNOWN FAILING: $kname (exit ${kcode:-none}) —$kreason" >> "$SUM"; fi
done < experiments/known_failing.txt
echo ALL_DONE >> "$SUM"
