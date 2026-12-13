# Dec 12-13 overnight run (running log)

Brief: David's pasted run-manager brief (items 1-19, phases 1-4). Unattended: no questions; decisions go under "Needs a decision".
Manager: Opus; grunt work by Haiku subagents. Started 2026-12-13 04:25 UTC (item 1 was already done by an earlier session at 03:27 UTC).

## Setup
- Queue: ~/runs/dec12_queue. Two lane daemons (tmux dec12_A, dec12_B) run todoA/*.sh and todoB/*.sh in name order, one script at a time each
  (= at most two sims). Each script runs its sims through experiments/run_capped.sh (CAP_GB=4; 6 alone for big tests). Logs ~/runs/dec12_queue/logs/<name>.out/.exit; daemon.log.
- STOP: touch ~/runs/dec12_queue/STOP (daemons finish the current script, then stop).
- Worktree helper: ~/runs/dec12_queue/tools/setup_wt.sh <branch> <from> <dir>. This log: worktree ../openarm-tracer-sim-runlog (main).
- Heartbeat: session cron every 30 min (see "Heartbeat" below).

## Step 0: branch heads at start
main b8903c1; suite-speedup c39b0d1; nav-nopeeking a0482b8; commit-rule-measure d782713; shabbat-reports 2375ad4; nav-followup-ac 5e05e24;
perception-standin cd63ed3; docs-update 0b27cfc. Nothing else running at 04:25 UTC (no tmux, no sim). Weekend summary and Shabbat log read.

## Items
| # | Item | Branch / worktree | Status | Commits | Report |
|---|---|---|---|---|---|
| 1 | perception bias | perception-bias-diagnosis (main checkout) | DONE (earlier session) | 2119fa7..8c6ae24 | docs/reports/20261213_0326_perception_bias_diagnosis.md |
| 2 | base clearance | base-clearance-diagnosis | not started | | |
| 3 | exact-check profile | exact-check-profile | not started | | |
| 4 | N7 relaxed (read) | nav-forward-creep | not started | | |
| 5 | score misses | score-miss-diagnosis | not started | | |
| 6 | creep drift | creep-drift-diagnosis | not started | | |
| 7 | arm lag | arm-lag-diagnosis | not started | | |
| 8 | test hang (read) | runner-time-limits | not started | | |
| 9 | docs + rows | neck-docs-rows | not started | | |
| 10 | place records | place-records | not started | | |
| 11 | stance no-peeking | stance-nopeeking | not started | | |
| 12 | heading planner | nav-heading-planner | not started | | |
| 13 | filter calibration | localizer-calibration | not started | | |
| 14 | replay tolerance | replay-tolerance | not started | | |
| 15 | test runner | runner-time-limits | not started | | |
| 16 | forward creep (build) | nav-forward-creep | not started | | |
| 17 | certainty drive-in | perception-certainty-drivein | not started | | |
| 18 | look coverage | look-coverage | not started | | |
| 19 | hang repro, transit crash | | only if 1-18 done | | |

## Running now
(none)

## Incidents

## Needs a decision

## Next
Phase 1 items 2-8 (read-only), dispatched to Haiku subagents.
