#!/usr/bin/env bash
# Filter bias versus noise (task F2, 2026-12-13): Part C for the six cases (20 seeds), then the three harsh staging drives, one at a time.
# Each run goes through run_capped.sh: CAP_GB=4 (a run killed with 137 or 143 is rerun once at CAP_GB=6). 150 s between runs (fair sharing).
#   tmux new-session -d -s f2_bias "bash experiments/localizer_filter_bias_runs.sh <STAMP> > data/logs/filter_bias/driver_<STAMP>.log 2>&1"
set -u
STAMP="${1:?usage: localizer_filter_bias_runs.sh <STAMP>}"
cd "$(dirname "$0")/.." || exit 1
source .venv/bin/activate
export MUJOCO_GL=egl SIM_MAX_JOBS=2
DIR=data/logs/filter_bias
mkdir -p "$DIR"

run() {  # run NAME ARGS...: one capped run; rerun once at 6 GB if the cap killed it
    local name="$1"; shift
    local log="$DIR/${name}_$STAMP.log"
    echo "$(date -u +%H:%M:%S) start $name (log $log)"
    CAP_GB=4 bash experiments/run_capped.sh "$log" python experiments/localizer_filter_bias_vs_noise_check.py "$@"
    local rc=$?
    if [ $rc -eq 137 ] || [ $rc -eq 143 ]; then
        echo "$(date -u +%H:%M:%S) $name exit $rc: rerun once at CAP_GB=6"
        CAP_GB=6 bash experiments/run_capped.sh "${log%.log}_rerun6.log" python experiments/localizer_filter_bias_vs_noise_check.py "$@"
        rc=$?
    fi
    echo "$(date -u +%H:%M:%S) $name exit $rc"
    return $rc
}

run cases --out "$DIR/cases_$STAMP"
sleep 150
for v in bias noise both; do
    run "staging_${v}_harsh" --staging "$v" --out "$DIR/staging_${v}_harsh_$STAMP"
    sleep 150
done
echo "$(date -u +%H:%M:%S) DRIVER_DONE"
