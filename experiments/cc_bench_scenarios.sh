# Scripted before/after scenarios for the control-loop refactor (see experiments/cc_bench_compare.py).
# usage: bash experiments/cc_bench_scenarios.sh <manual|teleop|policy> <csv-out>
# Reference results: the CURRENT row of experiments/baselines/INDEX.csv says which file is the reference for each scenario (all older references are in experiments/baselines/retired/).
# Compare a new run with:  python experiments/cc_bench_compare.py <scenario> <csv-out>   (it reads the CURRENT baseline from the index)
# Make a new reference with:  bash experiments/cc_bench_regen.sh <scenario>   (see that script's header)
# Tick numbers are for the 150 Hz tick (the scenarios were written for 62.5 Hz ticks: every tick number is 2.4 times the old one).
# Needs a display for the controller window: DISPLAY / XAUTHORITY are taken from the desktop session if unset.
cd "$(dirname "$0")/.."
# Math-library threads pinned to 1 (decision M534); an explicit value in the caller's environment wins (the thread test only).
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1} OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} MKL_NUM_THREADS=${MKL_NUM_THREADS:-1}
# With CC_HEADLESS=1 no window is opened and no display is needed (EGL offscreen); otherwise the display of the desktop session is used.
if [ "$CC_HEADLESS" != "1" ]; then export DISPLAY=${DISPLAY:-:0} XAUTHORITY=${XAUTHORITY:-$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)}; else export MUJOCO_GL=${MUJOCO_GL:-egl} QT_QPA_PLATFORM=offscreen; unset DISPLAY; fi
export CC_INSETS=0 CC_HUD=0 CC_BENCH_LOG=$2
case $1 in
 manual) export CC_BENCH_FRAMES=1248
   export CC_BENCH_KEYS="12-108:UP,108-228:SPACE,240-336:LEFT,336-456:SPACE,480-624:PAGE_DOWN,648-792:PAGE_UP,816-888:3,936-1008:E,1032-1128:A,1152-1188:8,1200-1248:I"
   .venv/bin/python experiments/combined_controller.py $CC_EXTRA_ARGS ;;
 teleop) export CC_BENCH_FRAMES=1152 CC_FAKE_TELEOP=1 CC_FAKE_TELEOP_SIMCLOCK=1
   export CC_BENCH_KEYS="48-144:UP,144-264:SPACE,288:F2,360-456:LEFT,456-576:SPACE,600-636:8,792-828:I,960:F2,984-1056:3"
   .venv/bin/python experiments/combined_controller.py --mode teleop --no-preview ;;
 policy) export CC_BENCH_FRAMES=1248
   export CC_BENCH_KEYS="48-144:UP,144-264:SPACE,312-408:LEFT,408-528:SPACE,720-792:3"
   .venv/bin/python experiments/cc_bench_policy.py ;;
esac
# The environment of THIS run (decision M534), written beside its output: cc_bench_compare.py compares it with the baseline's record.
# Written from the run's own shell, so the thread pins and the libraries are those the run used.
if [ -s "$2" ]; then .venv/bin/python experiments/env_record.py write "${2%.csv}.environment.txt" >/dev/null || echo "cc_bench_scenarios: could not write the run's environment record" >&2; fi
