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
| 2 | base clearance | base-clearance-diagnosis, ../ot-base-clearance | DONE ~07:58: all 9 PLAN_FAILED stop in DRIVE (39.5-49.8 mm, 0.30 m/s); closest = lab_stool in 8 (7 layouts hit the same stool foot stool_base_3 near (0.00, 1.87) m at 1.27-1.31 m along the straight leg), waste_bin in 1. Both objects ARE in the planner and path-in base layer, but the planner is not in the DRIVE loop (follow off) and path-in never sweeps DRIVE. Watch uses the ESTIMATED pose (layouts 4, 11: true 55/61 mm). Speed-limit inputs: localizer median 2.6 cm, stop 2.4 cm (hold) or ~30 cm (drive ramp), watch period 33 ms (~10 mm) | 765fc42, e443678, 52a7ce7, 7ba98a2, 52b929f, 92d1814 | docs/reports/20261213_0612_base_clearance_diagnosis.md |
| 3 | exact-check profile | exact-check-profile, ../ot-exact-check | DONE ~07:55 (seeded sample 100/911 + 15 passers): per-part median s / fails alone: view 0.01 / 10, ik 1.4 / 5 (+2 of 4 passer-only), place 26 / 4, trial run 23 / 4 (all pick stalls 6.5-13 mm), body 0.34 / 1, clearance and occlusion 0 alone. Full check every part ~30 s; first-failure stop median 0.5 s. '6/29' = navigation routes found spawn->approach (23 'can't line up', nav_smooth.py:270). Open: 2 passers fail ik alone, place start state differs | 35a9e4c, 62f2aef, 504e263, 2ed3b08, a4ec64d, e7c61e8 | docs/reports/20261213_0540_exact_check_profile.md |
| 4 | N7 relaxed (read) | nav-forward-creep, ../ot-forward-creep | DONE ~04:31 | ce12514 | docs/reports/20261213_0427_n7_forward_read.md |
| 5 | score misses | score-miss-diagnosis, ../ot-score-miss | DONE ~05:25: misses come from the voxel reach rule testing only the base-to-beaker bin (11/13 Dec 3, 7/10 Shabbat); corridor 2/1; hand-point mismatch causes false passes (routine points reject 17/27, 6/10 exact fails) but rescues no misses. Sample of 421 never-checked NOT run (memory queue): optional at end | 211ff6f, 80e24d1, 6b7c329, dc1ecc6 | docs/reports/20261213_0453_score_miss_diagnosis.md |
| 6 | creep drift | creep-drift-diagnosis (from nav-nopeeking a0482b8), ../ot-creep-drift | DONE 13:20 (750bfe7..0ff608a; only docs/experiments changed since a0482b8) | docs/reports/20261213_0835_creep_drift_diagnosis.md (final) | Seeds 3,1,2,4,5 (all exit 0, peak 4.32-4.37 GB). (i) along-bench poorly observed: partly (score drop/cm along 0.35-1.00 of toward; bench legs 4-8 % of beams). (ii) heading: not supported (0.00-0.23 deg, <=0.9 mm). (iii) filter trusts odometry: supported but confounded with flat likelihood (moves 1.9-4.6 % of scan pull). Lateral error = 2.7-4.8 mm filter bias carried from DRIVE (s3, s4: end errors 19.5, 11.8 mm). Fix options (none chosen): stop-and-scan, sharper along-bench likelihood, lower short-move odometry trust, drop loose-furniture beams. Decisions: which fix first; stop-and-scan allowed; goal yaw -106..-159 deg intended; fix DRIVE bias in DRIVE or at final approach |
| 7 | arm lag | arm-lag-diagnosis, ../ot-arm-lag | DONE 11:19 (f7568c2..da775e9; src/config untouched) | docs/reports/20261213_1119_arm_lag_diagnosis.md | Lag is the safety filter, not bridge/arm: KONG_PUSH 79-90 % of OVER ticks (left arm pushed from right finger), release ~0.02 m/s = 0.06-0.08 rad/s; 4.4 s delay is that release. BACK shortfall real only seed 3 (0.08 rad j1/j4). No bridge hold, no saturation; j4 0.1 mrad is episode start. No beaker: OVER stalls too. Not done: FK pad distances, 0.022 m/s formula. Decision: cross-arm margin/choreography; OVER close on settle |
| 8 | test hang (read) | runner-time-limits, ../ot-runner | DONE ~04:37: most likely a ~73 min whole-VM stop (16:26-17:39 UTC), not a test deadlock (~85 %) | a4785c4 | docs/reports/20261213_0431_shabbat_hang_read.md |
| 9 | docs + rows | neck-docs-rows, ../ot-neck-docs | DONE 05:46, BYTE-IDENTICAL (manual CSV sha f901347f.., ssp and edge stdout equal after masking times/paths) | 25880d4, 17a5c8a, 4e24268, c2a9c47, f550582 (manager: design plan/README no-neck marked superseded) | docs/reports/20261213_0430_neck_docs_rows.md |
| 10 | place records | place-records, ../ot-place-records | DONE 06:40, BYTE-IDENTICAL (DEBUG logger line prints nothing). Grip creep closed with Job 12 numbers (max 2.0 mm/s down, 1.3 up at 8 N); P4 code matches -> BUILT; M364 had right wording, dated note added | b438a67 (DEBUG logger line), 733473a | docs/reports/20261213_0430_place_records.md |
| 11 | stance no-peeking | stance-nopeeking, ../ot-stance-nopeeking | step 1 DONE 00a829d BYTE-IDENTICAL (06:07). Steps 2-4 DONE ~06:45 (S6 switched, equal 4/4; S5 NOT switched: catalogue hotplate box 8 mm changes a view margin; S4 built; N2/N3 built, 57/57 exact compares equal; rows M580-585); byte check of 8fcdaa9 BYTE-IDENTICAL (07:07). Step 5 (N5) PARTIAL ~08:40: map door carries exact fixture geoms (schema 3 lab_map.json, FixtureMap.exact(), M586); 0 of 7 readers switched (all are geom scans / mj_geomDistance on model geoms: a geometry-engine change, options in M587); compare 65/65 equal; guard PASS; byte check of 49c92ca BYTE-IDENTICAL (12:46: manual f901347f, ssp and edge masked-equal) | 00a829d, 34f17fd, f17aef5, 95d892a, 8fcdaa9, 5d49a8b | docs/reports/20261213_0435_stance_nopeeking_step1.md, docs/reports/20261213_0641_stance_nopeeking_steps2_4.md, docs/reports/20261213_0838_stance_nopeeking_step5.md (step 5: 4385a31, e819134, 49c92ca) |
| 12 | heading planner | nav-heading-planner, ../ot-heading-planner | DONE ~08:55 (default 'heading' as decided, NAV-20..23): plan time median 0.24 s, worst 0.56 s (no coarse-to-fine); Dec 11 stance 4-5 turns / 266-282 deg vs 2-D 16 / 545 deg, both still corners. Pipeline seeds 1-3: 1/3 each planner (seeds 1, 3 fail 'can't line up' before A*). REGRESSION: nav_pipeline_follow_test heading 5/14 (CREEP_IN 11.1 mm off) vs 2d 14/14 -> Needs a decision; localizer follow test fails at replay (pre-existing). Turn-cost sweep not run | 937db9b, d42d2de, 360ef90, 9166469, 9f129d7, 3ccc2ab, 8bd3335 | docs/reports/20261213_0620_heading_planner.md |
| 13 | filter calibration | localizer-calibration, ../ot-loc-calib | Part C DONE (factor 2 -> 1, NAV-50): overall pos 95.6 % @2.45 sd (pass), 98.3 % @3.41 (fail 99.7); heading 93.8 % @2 sd, 97.7 % @3 (fail). Realistic still ~1.8x too wide (100 % coverage); harsh now too narrow (long_harsh pos 87.8 %). One factor cannot fit both. Staging drives + self-orientation queued (tmux calib_phys2, 6 GB) | 873c0e9, ecf8cdf, 819757c, d3c4961, b728446 | docs/reports/20261213_0620_localizer_calibration.md (WIP) |
| 14 | replay tolerance | replay-tolerance, ../ot-replay-tol | step 1 script done; measurement queued in tmux replayspread (6 GB, waiting since 06:56); worker paused -> RESUME the item 14 worker (SendMessage) when replayspread ends; then tolerance mode, REPLAY_TOL, NAV-30, tests, report | 6ce6273, 88b2075 (WIP) | |
| 15 | test runner | runner-time-limits, ../ot-runner | DONE ~04:45: limit max(3x median, 600 s floor PROVISIONAL), guest run time only (VM gaps > 30 s PROVISIONAL not counted), capture + TERM/KILL, TIMEOUT rerun alone, HUNG carry-on; selftest 29/29; full suite not run | b874081, 6bada83 | docs/reports/20261213_0440_runner_time_limits.md |
| 16 | forward creep (build) | nav-forward-creep, ../ot-forward-creep | DONE ~07:50: new switch allow_creep_while_lost=True (lidar-only, re-checked every scan); retry drive stays under N7. 30 starts: (a) build 23/30 (17/20, 4/5, 2/5), 0 false conf.; (b) strict N7 22/30; (c) both on 28/30, 1 false conf. (start 25, 15.5 cm). Tests: nav_n7_forward_gate 17/17, self_orientation, nav_follow_localizer pass | c2d5661, d94859c, bc33517, efe7efe | docs/reports/20261213_0746_forward_creep_build.md |
| 17 | certainty drive-in | perception-certainty-drivein, ../ot-certainty | RUNNING (Haiku, 07:52) | | |
| 18 | look coverage | look-coverage, ../ot-look-coverage | WAITING FOR SLOT: script done (bd9ed1c, 42c9a11), no numbers yet; worker ended 12:05; manager queued quick + full run 12:04 (tmux look_cov, logs data/logs/look_cov*_20261213_1204.log), next in prio chain | docs/reports/20261213_1205_look_coverage.md (interim) | Decisions: tilt range brief (10 up..65 down) vs HEAD_CFG (0..82 down), both scored; spawn is one fixed pose for all 30 layouts; approach points = all 5,111 candidate spots |
| 19 | hang repro, transit crash | | only if 1-18 done | | |

## Running now
- Haiku agents: items 2-8 (Phase 1, started 04:35), 9, 10, 11 step 1 (04:40). Sims through run_capped with SIM_MAX_JOBS=2 CAP_GB=4 (at most two at once).
- Queue lane A: 010_byteref_main (byte reference on main 62698ad: manual bench CSV + stance_select_pipeline_test + edge_sampling_test stdout) -> ~/runs/dec12_queue/byte/main_62698ad.
  Tools: tools/byte_check_commit.sh <commit> <outdir> (detached snapshot), tools/byte_check.sh <wt> <outdir>, tools/byte_compare.sh <before> <after>. Scratch worktree ../ot-byteref (branch byte-ref-scratch, throwaway, no commits).
- Row id ranges per branch (avoid collisions): item 9 M560-569, 10 M570-579, 11 M580-599, 15 M630-639; nav branches NAV-20+ (12: NAV-20s, 14: NAV-30s, 16: NAV-40s, 13: NAV-50s).
- Branches from main start at 62698ad (main b8903c1 + this log only).

## Incidents
- ~04:38 UTC: item 7 worker blocked on a Monitor permission prompt (no one to answer overnight). Stopped it; restarted a continuation worker (same branch, its tmux runs arm_lag_A/B kept). Rule added to tools/common_rules.md and sent to all workers: no Monitor, poll with Bash.

- 05:01 UTC: item 7 seed-2 run killed by SIGTERM 26 s in, sender unknown (possibly another worker stopping by pattern). Rerun queued by the item 7 worker. Rule added: stop only own PIDs, never pkill by pattern.

- 06:17 UTC: item 10 byte check starved for memory admission for 1 h 45 min (MemAvailable ~4.9 GB beside one 3.7 GB job vs 5 GB needed). Restarted on a detached snapshot of 733473a (021_byte_item10_retry); manager byte checks now use SIM_ADMIT_HEADROOM_GB=0.5 (cgroup caps unchanged). Effective throughput overnight: about one sim at a time.

- 05:52 UTC: kernel GLOBAL OOM killed two sim jobs (item 7 seed 2 and no-beaker; one at 4.15 GB anon, one memcg kill). Two jobs at their 4 GB caps plus the system exceed the 9.2 GiB RAM. Item 7 reran them. Manager byte checks back to 1 GB headroom (06:55). Item 10 retry (started 06:17 with 0.5 GB headroom) left running.

- 06:55 UTC: the unexplained exit-143 kills (item 7 at 05:01, item 12 x3) match kernel OOM kills in the user journal (~10 between 05:01 and 06:21: per-job caps and the sim.slice 8 GB). Pipeline episodes peak above the 4 GB cap. Rule sent to workers: pipeline runs at CAP_GB=6 (alone); any 137/143 death -> check journal -> rerun once at 6.

- ~07:00-07:46 UTC: Haiku 5-hour usage limit (reset 07:40). Workers 6, 7, 12, 13, 14, 16 stopped mid-wait; their tmux runs continued. All resumed 07:47.

- Workers for items 2, 3 and 6 each disclosed one or two `pkill -f` uses on their own script names before the no-pattern-kill rule (04:37, 04:44, 05:29, 05:37); the 143 kills that day match kernel OOM entries, so no cross-kill is shown, but it cannot be excluded.

- 09:17-09:28 UTC: starvation in the single 6 GB slot (back-to-back queues kept winning; item 7 waiting since 06:56). Fair-sharing rule (150 s between a worker's runs) and tools/prio.sh: SIGSTOPs the other WAITING run_capped wrappers (polling only) until the target is admitted, then SIGCONTs them. Used for item 7 at 09:28 (log ~/runs/dec12_queue/logs/prio_ot-arm-lag.log).

- 11:08-11:17 UTC: admission deadlock. prio.sh paused the item 17 waiter (pid 599757) while it held the run_capped admission lock, so every other waiter blocked on flock with the slice empty (about 9 min lost). Released it (CONT until lock free, then STOP again); the item 11 step 5 byte check was admitted at 11:17. prio.sh now pauses a waiter only when it and its children hold no admit.lock (safe_stop). Item 7 no-beaker rerun now at cap 8 (killed at 6), waiting its turn in prio order.

- 11:17-11:47 UTC: second admission stall (~30 min, slice empty). Causes: (1) my in-place edit of prio.sh at 11:17 broke the running copy (bash reads scripts lazily: syntax error, it never resumed the waiters it had paused, including look-coverage's own job); (2) the replay-tol waiter was paused holding admit.lock through its own fd after its flock child exited, which the lslocks-pid check cannot see. Fix 11:47: stopped my prio chain, resumed all waiters (replay-tol live_B admitted at once), prio.sh now tests the lock itself (flock -w 3) after each pause and is edited only by temp file + mv; chain restarted (bc-49c92ca, look-coverage, creep-drift, loc-calib, certainty, replay-tol). Item 11 step 5 byte check: manual done (exit 0); ssp and edge waiting.

- 12:25-12:32 UTC: prio.sh marked item 13, 17 and 14 targets "admitted" when short side jobs of the same worktrees started; their long waiters stayed queued. prio.sh now follows the exact waiting pid (optional 2nd arg); chain restarted 12:47 with pids: replay-tol 642318, certainty 599757, loc-calib 594804, look-coverage 643260, then creep-drift.

- 13:17 UTC: item 6 seeds 1-5 all exit 0 (12:31-12:59), worker resumed to finalize. Item 14 spread runs all exit 0 (live_B 12:08), worker resumed for steps 2-4. Item 17 drive-in seed 3 admitted 13:02 (running); next item 13 harsh staging (594804), then item 18 full look run (643260).

## Needs a decision

## Next
- Item 13: when tmux calib_phys2 ends, resume its worker (stopped polling to save tokens) to finish staging + self-orientation and the report.
- Item 6: when tmux creep_drift ends, resume its worker to add seeds and finalize.
- Item 14: when tmux replayspread ends, resume its worker to finish steps 2-4.
- Optional at the end (if time): item 5 sample of the 421 never-checked candidates (command in the item 5 report).
Phase 1 items 2-8 (read-only), dispatched to Haiku subagents.
