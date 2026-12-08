#!/bin/bash
# Physics checks of the particle filter (navigation stage 4, follow-up): the staging drives at three odometry error levels (no error, realistic,
# harsh), the manual baseline (byte-identical against the CURRENT reference), and the picture of the realistic drive.
#
# Usage, in a detached tmux session:   bash experiments/localizer_physics_checks.sh <TAG>   (TAG defaults to the time, e.g. 20261208_2030)
# Each simulation run gets its own timestamped log under data/logs/localizer/ and runs under run_capped.sh.
#
# VM RULE: before EACH simulation run, no other simulation may be running on this VM: no experiments/ or src/ Python run, no MuJoCo or teleop
# process, and no run_capped job (including the other worktree's). Nothing waits. If one is running, this script stops at that point and lists
# every remaining simulation run as skipped.

set -u
cd "$(dirname "$0")/.." || exit 1
PROJECT_ROOT=$(pwd)
source .venv/bin/activate
TAG=${1:-$(date +%Y%m%d_%H%M)}
mkdir -p data/logs/localizer

other_simulations() {
    pgrep -af 'python|mujoco|teleop|run_capped' | grep -v -E 'localizer_physics_checks|pgrep|grep|networkd|unattended' \
        | grep -E 'experiments/|src/|mujoco|teleop|run_capped' || true
}

STOPPED=""
for LEVEL in none realistic harsh; do
    BUSY=$(other_simulations)
    if [ -n "$BUSY" ]; then
        STOPPED="staging drive, odometry error $LEVEL, and every later simulation run"
        echo "SKIPPED $STOPPED: another simulation is running: $BUSY"
        break
    fi
    OUT="$PROJECT_ROOT/data/logs/localizer/staging_drive_${LEVEL}_${TAG}"
    LOG="$OUT.log"
    echo "START staging drive, odometry error $LEVEL, $(date +%H:%M:%S), log $LOG, folder $OUT"
    MUJOCO_GL=egl bash experiments/run_capped.sh "$LOG" python -u experiments/localizer_staging_run.py --level "$LEVEL" --out "$OUT"
    RC=$?
    echo "END staging drive, odometry error $LEVEL, $(date +%H:%M:%S), exit $RC"
    if [ "$LEVEL" = "realistic" ] && [ "$RC" = "0" ]; then
        PICTURE="$PROJECT_ROOT/docs/reports/${TAG}_localizer_stage4_staging_drive_realistic.png"
        python experiments/localizer_path_picture.py "$OUT" "$PICTURE" && echo "PICTURE $PICTURE"
    fi
done

if [ -z "$STOPPED" ]; then
    BUSY=$(other_simulations)
    if [ -n "$BUSY" ]; then
        STOPPED="manual baseline and every later simulation run"
        echo "SKIPPED $STOPPED: another simulation is running: $BUSY"
    else
        BASE_OUT="$PROJECT_ROOT/data/logs/localizer/manual_baseline_${TAG}.csv"
        BASE_LOG="$PROJECT_ROOT/data/logs/localizer/manual_baseline_${TAG}.log"
        echo "START manual baseline, $(date +%H:%M:%S), log $BASE_LOG, csv $BASE_OUT"
        CC_HEADLESS=1 MUJOCO_GL=egl bash experiments/run_capped.sh "$BASE_LOG" bash experiments/cc_bench_scenarios.sh manual "$BASE_OUT"
        RC=$?
        echo "END manual baseline, $(date +%H:%M:%S), exit $RC"
        REF=$(python -c "import csv;[print(r['file']) for r in csv.DictReader(open('experiments/baselines/INDEX.csv')) if r.get('scenario')=='manual' and r.get('status')=='CURRENT']" | head -1)
        echo "REFERENCE experiments/baselines/$REF"
        if [ -f "$BASE_OUT" ] && cmp "$BASE_OUT" "experiments/baselines/$REF"; then echo "BASELINE_BYTE_IDENTICAL yes"; else echo "BASELINE_BYTE_IDENTICAL no"; fi
        python experiments/cc_bench_compare.py manual "$BASE_OUT" || echo "cc_bench_compare exit $?"
    fi
fi
echo "DRIVER_DONE $(date +%H:%M:%S)"
