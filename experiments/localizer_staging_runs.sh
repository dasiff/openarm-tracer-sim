#!/bin/bash
# Test C (navigation stage 4): the three staging drives (none, realistic, harsh), one at a time. Each runs under run_capped.sh with its own
# timestamped log in data/logs/localizer/.
#
# Before each run, no other simulation may be running on this VM. If one is, this waits up to 30 minutes, then skips that level and says so
# (the report lists a skipped level under "Not done").
#
# Usage, in a detached tmux session:   bash experiments/localizer_staging_runs.sh <TAG>
# Output of this driver:               data/logs/localizer/c_driver_<TAG>.log (written by tmux; see docs/progress.md)

set -u
cd "$(dirname "$0")/.." || exit 1
source .venv/bin/activate
TAG=${1:-$(date +%Y%m%d_%H%M)}
mkdir -p data/logs/localizer

# Other simulations: anything running this project's experiments or the MuJoCo/teleop tools, except this test's own runs and the shell tools.
other_sims() {
    pgrep -af 'python|mujoco|teleop' | grep -v -E 'localizer|pgrep|grep|networkd|unattended' | grep -E 'experiments/|src/|mujoco|teleop' || true
}

for LEVEL in none realistic harsh; do
    WAITED=0
    while [ -n "$(other_sims)" ]; do
        if [ "$WAITED" -ge 1800 ]; then
            echo "SKIP $LEVEL: another simulation still running after 30 min: $(other_sims)"
            break
        fi
        echo "WAIT $LEVEL: another simulation is running ($(date +%H:%M:%S)); waited ${WAITED} s"
        sleep 30
        WAITED=$((WAITED + 30))
    done
    if [ -n "$(other_sims)" ]; then
        continue
    fi
    LOG="data/logs/localizer/c_${LEVEL}_${TAG}.log"
    OUT="data/logs/localizer/c_${LEVEL}_${TAG}"
    echo "START $LEVEL $(date +%H:%M:%S) log $LOG folder $OUT"
    MUJOCO_GL=egl bash experiments/run_capped.sh "$LOG" python -u experiments/localizer_staging_run.py --level "$LEVEL" --out "$OUT"
    echo "END $LEVEL $(date +%H:%M:%S) exit $?"
done
echo "DRIVER_DONE $(date +%H:%M:%S)"
