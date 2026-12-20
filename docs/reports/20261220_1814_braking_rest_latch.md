# Braking rest latch (M942, PROVISIONAL): report, 2026-12-20

Branch overnight-2 (ot-night-2). Commit a826403e: fix, switch, pure test, run_tests.sh entry, decision row M942. Nothing pushed. No MuJoCo simulation run.

## What changed
- src/safety_filter/config.py, BRAKING["rest_no_cushion"] = True (switch, PROVISIONAL, row M942).
- src/safety_filter/braking.py, BrakingLayer.check: at rest (v_reach <= stop_speed_m_s) the stop distance in the need-to-brake test has no tick cushion; a latched stop releases when room > 0 (was > cushion). Switch False = old code path.
- experiments/safety_filter_braking_rest_latch_test.py (new, 11 checks, exit 0); entry added to experiments/run_tests.sh.

## Test runs (pure, switch True)
- Baseline on unchanged code (before the fix): all 32 safety_filter_*_test.py exit 0. Log data/logs/rest_latch_baseline_20261220_180644.log.
- After the fix, all 33 (32 + new): 31 exit 0, 2 exit 1. Log data/logs/rest_latch_after_20261220_181431.log; per-test logs data/logs/rl_after_<name>.log.
  - safety_filter_braking_c_test: exit 1 (1 FAIL: step 4, final gap 29.985 mm vs stop target 30.0 mm).
  - safety_filter_braking_test: exit 1 (4 FAIL: stop at target or short of it, 0.56000 vs 0.56000 m; arm stopped before the obstacle; stays stopped while command closes; released-then-speeds-up at v 0.00456 m/s).
- Switch False check (config flipped temporarily, restored): braking_c and braking_test exit 0, output identical to baseline.

## Changed goldens (listed, not regenerated, tests not edited)
- The two failing tests above check that the hand never passes the stop target. The creep's last pulse overshoots it: braking_test scenario 1 by 3 um, scenario 3 by 43 um (settles latched at v = 0); braking_c step 4 by 15 um. The other 4 pass checks in braking_test and 37 in braking_c are unchanged.
- The moving approach (0.15 m/s) gives the same gap series with the switch on and off.

## Needs a decision (David)
1. Confirm M942 (PROVISIONAL). 2. Overshoot: the creep ends 3 to 43 um past the stop target. Options: (a) accept and loosen the two checks; (b) limit the creep speed to the room (stoppable-speed rule). 3. Whether a latched stop at room below 0 should also release.
4. docs/design_plan.md has no status marker for this fix; not updated.
