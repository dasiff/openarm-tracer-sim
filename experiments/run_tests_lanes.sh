#!/bin/bash
# The full test suite in two lanes (a faster version of run_tests.sh; same tests, same commands, same caps).
# usage (in a detached tmux session, rule 3 of CLAUDE.md):  bash experiments/run_tests_lanes.sh REFTAG [TAG [EXTRA_REFTAG ...]]
#   REFTAG: a finished suite run whose durations and peak memory are used to plan (e.g. main84fdef2). TAG defaults to lanes_<time stamp>
#   (TAG is required when EXTRA_REFTAGs are given).
#   EXTRA_REFTAG: further finished runs (e.g. a 6 GB rerun of tests the 4 GB cap killed). For a test they have a peak for, that peak and duration replace REFTAG's (later ones win).
# What it does: the job list comes from run_tests.sh (LIST_ONLY=1). experiments/suite_lanes.py sorts the tests with the reference run:
#   - big tests (peak above 3.3 GB in the reference run (M544), or no reference peak), and the ALWAYS_ALONE ones (arm_collision_test, cc_loop_tests, command_bridge_test),
#     run ALONE, one after another, phase 1;
#   - the small ones run in two LANES at the same time, phase 2 (lane1 and lane2 are balanced by reference duration, longest first).
#   Tests that share a cache file (SAME_LANE in suite_lanes.py) are kept in one lane so they never overlap.
# Caps: every ALONE (big) test gets 6 GB (M542, David 2026-12-11). A lane test gets its measured peak x 1.25 + 0.5 GB, rounded up to 0.1 GB, at most 4 GB.
# Admission: every job goes through run_capped.sh, which starts it only when the sum of the caps of the running jobs fits the 8 GB sim.slice budget
# and MemAvailable covers the cap plus 1 GB (0.5 GB for a 6 GB job, M543: with 1 GB the VM does not have 7 GB free while the editor runs; the 8 GB budget is unchanged).
# Two lane jobs at most run at once (2 x 4 GB = 8 GB), so the total stays under the budget.
# Writes data/logs/suite_<TAG>_summary.txt in run_tests.sh's format (plus "=== PHASE" and "=== TOTAL wall" lines and the known-failing block), then ALL_DONE.
# Plan files: data/logs/suite_<TAG>_plan/ (jobs.txt, alone.txt, lane1.txt, lane2.txt, plan.txt).
cd "$(dirname "$0")/.."
source .venv/bin/activate
export MUJOCO_GL=egl
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1} OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} MKL_NUM_THREADS=${MKL_NUM_THREADS:-1}   # math-library threads pinned to 1 (decision M534)
REF=${1:?usage: bash experiments/run_tests_lanes.sh REFTAG [TAG [EXTRA_REFTAG ...]]}
TAG=${2:-}
if [ -z "$TAG" ]; then
  [ $# -ge 3 ] && { echo "TAG is required when extra reference tags are given (usage: bash experiments/run_tests_lanes.sh REFTAG TAG [EXTRA_REFTAG ...])" >&2; exit 1; }
  TAG=lanes_$(date +%Y%m%d_%H%M%S)
fi
EXTRA=()
for x in "${@:3}"; do EXTRA+=(--extra-ref "$x"); done
SUM=data/logs/suite_${TAG}_summary.txt
PLAN=data/logs/suite_${TAG}_plan
mkdir -p "$PLAN"
LIST_ONLY=1 bash experiments/run_tests.sh > "$PLAN/jobs.txt" || { echo "run_tests.sh job listing failed; nothing run" >&2; exit 1; }
python experiments/suite_lanes.py --jobs "$PLAN/jobs.txt" --ref-tag "$REF" "${EXTRA[@]}" --logs data/logs --out "$PLAN" > "$PLAN/plan.txt" \
  || { echo "suite_lanes.py failed; nothing run (see $PLAN/plan.txt)" >&2; exit 1; }
cat "$PLAN/plan.txt"
echo "=== START $(date -u +%FT%TZ) HEAD $(git rev-parse HEAD)" >> "$SUM"

run_job() {  # args: name cap label command...   (one job through run_capped; the same summary lines as run_tests.sh)
  local name=$1 cap=$2 label=$3; shift 3
  local hr=${SIM_ADMIT_HEADROOM_GB:-1.0}   # run_capped's default headroom
  # a cap above 4 GB (a 6 GB ALONE test) gets 0.5 GB headroom, for this job only: with 1 GB it needs 7 GB available, which this VM does not have with the editor running; 0.5 GB still leaves room and the 8 GB slice budget is unchanged
  awk -v c="$cap" 'BEGIN{exit !(c>4)}' && hr=0.5      # M543
  echo "=== $name start $(date +%T) $label" >> "$SUM"
  # the test runs under its time limit (experiments/run_timed.py, M630); stdin from /dev/null: a job must not eat the job list
  SIM_ADMIT_HEADROOM_GB=$hr CAP_GB=$cap bash experiments/run_capped.sh "data/logs/suite_${TAG}_${name}.log" python experiments/run_timed.py --name "$name" --tag "$TAG" -- "$@" < /dev/null
  local code=$?
  local label=""; [ "$code" = 124 ] && label=" TIMEOUT"; [ "$code" = 125 ] && label=" HUNG: reboot needed"
  echo "=== $name exit $code$label at $(date +%T): $(grep -E 'checks passed|cases|PASS|FAIL|Error' "data/logs/suite_${TAG}_${name}.log" | tail -1 | cut -c1-160)" >> "$SUM"
  [ "$code" = 124 ] && echo "$name|$cap|$hr|python experiments/run_timed.py --name $name --tag $TAG -- $*" >> "data/logs/suite_${TAG}_reruns.txt"   # queued for one rerun alone at the end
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
# timed-out tests: one rerun each, alone (both lanes have finished)
bash experiments/run_timeout_reruns.sh "$TAG"
echo "=== TOTAL wall $(( $(date +%s) - T0 )) s" >> "$SUM"

# known failing tests (experiments/known_failing.txt): reported on their own lines, the failure is not hidden
while IFS='|' read -r kname kreason; do
  kname=$(echo "$kname" | xargs); [ -z "$kname" ] && continue; case "$kname" in \#*) continue;; esac
  kcode=$(grep "^=== $kname exit " "$SUM" | tail -1 | sed 's/.*exit \([0-9]*\).*/\1/')
  if [ "$kcode" = 0 ]; then echo "=== KNOWN now PASSES: $kname (remove it from experiments/known_failing.txt)" >> "$SUM"
  else echo "=== KNOWN FAILING: $kname (exit ${kcode:-none}) —$kreason" >> "$SUM"; fi
done < experiments/known_failing.txt
echo ALL_DONE >> "$SUM"
