# Queued task part B: the three safety-filter switches (2026-12-28)

Written for: David.

Three switches were turned off together on Dec 20 (commit bea81a92) after the checkpoint 1 closed-loop runs failed. Their config comments still said "True (default)" while the value was False (fixed now for the two that are on again).

## What each switch was meant to do

**1. Step limit** (`SAFETY_FILTER_PLUGIN_CFG["presend_step_limit"]`, row M940, stays OFF)
- Problem: while the filter held an arm back, a gap of 0.26 to 0.34 rad built up between what the arm last got and what the source wanted. The filter checked that whole gap as one tick, predicted the forearm jumping 58 mm, and froze: about 370 HOLD ticks in seed 3 (reason SHAPE_RECHECK).
- Decision: check only the step the arm can really take in one tick (the command clipped to the command bridge's limit, 3.33 mrad per tick).
- Still a problem? With the switch off (today's main) seed 3 has 10 HOLD ticks (longest run 9), no long freeze. With the switch on, seed 1 fails (pick stalls 78.8 mm short, Dec 28 Part D run). So it stays off.

**2. Rest latch** (`BRAKING["rest_no_cushion"]`, row M954, now ON)
- Problem: an arm at rest with 0 to 1.33 mm of room latched its stop and never released (seed 2's IN step stalled 90 mm from its waypoint, hand 16 mm from the bench, no HOLD).
- Decision: at rest the stopping distance has no one-tick cushion and the latch releases when room is above 0, so the arm creeps forward at the speed cap.
- Still a problem? Not seen today with it off (seed 2 succeeds, no stall). It is harmless with it on (below).

**3. Guard landing** (`RESOLVER["guard_landing_push"]`, row M955, now ON)
- Problem: after the jump-through guard shortens a step, a held part could land at gap about 0 on a zero-margin surface (beaker vs hotplate) with a 0.43 mm shortfall, under the 0.5 mm push threshold. Nothing pushed it off and the arm held about 340 ticks (SHORTEN_ZERO): the place failed (seed 3, Dec 20).
- Decision: after the guard shortens, the first sweep pushes every pair with any shortfall above 0.
- Still a problem? Not seen today with it off (no 340-tick hold in the Dec 28 recording). Harmless with it on.

## Test: rest latch and guard landing both on (in-process, then written into config)
| seed | main now (both off) | both on | filter recording, main -> both on |
|---|---|---|---|
| 1 | SUCCESS 9.44 mm | SUCCESS 9.44 mm; episode_log, perception_log, pick_gap_log, summary byte-identical | 7864 calls, 33 HOLD -> identical |
| 2 | SUCCESS 3.76 mm | SUCCESS 3.76 mm | 7294 -> 7284 calls; 0 HOLD both; push ticks 2052 -> 2043 |
| 3 | SUCCESS 4.14 mm | SUCCESS 4.14 mm | 7526 calls, 10 HOLD (runs 9 and 1) -> identical status counts |
Peak memory 4.3 to 4.4 GB each (6 GB cap). Logs data/logs/dec28/m6b_seed{1,2,3}.log, outputs data/m6/b_seed{1,2,3}.

## Decision taken (David's rule: keep on only if all three succeed and nothing is worse)
All three succeed, place offsets unchanged, no more HOLD ticks: **rest latch and guard landing are ON** in src/safety_filter/config.py. Step limit stays off; `safety_filter_step_limit_test` now expects the default off and switches it on itself (SWITCH_ON). Pure tests (exit 0): step_limit, braking_rest_latch, guard_landing. Seed 2's recording differs slightly from main's (10 fewer filter calls); the result is the same. The full suite (LAST step) covers every other safety-filter test with the new defaults.

## For David
- The step limit: report only. It fixes a real earlier freeze but fails seed 1 today; a fix would be a new algorithm choice.
- Both switches are still labelled PROVISIONAL in rows M954/M955.
