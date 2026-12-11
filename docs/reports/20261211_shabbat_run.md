# Shabbat run 2026-12-11 to Sunday (run manager log)

Brief (verbatim): docs/reports/20261211_shabbat_brief.md. Resume from "Next" below.

## Step 0 (done 15:35 UTC)
- Read: 20261211_overnight.md, 20261211_1025_overnight_final.md, 20261211_1522_david_answers.md (covers M540, safety-filter test changes, nav follow, full_check run-to-run, fixed seeds, speedup settings).
- Nothing running: no tmux server, no MuJoCo/python test processes. MemAvailable ~6.9 GB.
- Main HEAD at start: d3da898.
- The pasted answers A-D came before the run brief.

## Answers A-D (on main, before Job 1)
- C: stray "3.3" deleted.
- A: measured (data/logs/shabbat_A_sp_frozen_diag.log; scratch script, read-only, the test's own helpers). NOT re-frozen: behavior checks fail.
  - hand_vs_box_link7: saved HOLD SHAPE_RECHECK, methods hand+forearm -> now KONG_PUSH, methods hand+STEP_SHORTENED (pair log: bx|left_link7_2 pushed, eagle_cam_body_box|left_link1_2 shortened, bx|left_link6 shortened), worst shortfall at out 0.50 mm (saved 0.0). Status and resolver path changed.
  - hand_link7_vs_box_converges: status KONG_PUSH both, but methods hand -> hand+STEP_SHORTENED (neck pairs eagle_cam_body_box|left_link1_2, |left_link2, head_tilt_bracket|left_link1_2 shortened, fraction 0.166); worst at out 0.50 mm (saved 0.45). Resolver path changed.
  - -> Needs a decision.
- B: DONE M548 (Haiku edit, reviewed). edge_sampling_test ALL PASS, gaussian_sampling_test 33/33 (logs data/logs/shabbat_B_*.log). Only two test calls use no seed (edge_sampling_test:153 all-fail cap, gaussian_sampling_test:213 record case); both were clock-seeded before, so no fixed old result; pipeline always passes run_seed.
- Main commit d6be8bb (A-C + brief + log).
- D: becomes Job 2d (after 2b on nav-nopeeking).

## Jobs
| job | branch / worktree | state | commits | report |
|---|---|---|---|---|
| 1 suite on speedup | suite-speedup, ../openarm-tracer-sim-speedup | STOPPED 17:47 UTC after the alone-phase test 7 of 12 (stance_select_pipeline_test hung, unkillable; see Incidents). Done so far: arm_collision 0, landing_cue, command_bridge, cc_loop, full_check 0, nav_pipeline_follow 1 (known). Not run: stance_select_moved, mpvi_pipeline, safety_filter spec/sequential_push/neck_margin, both lanes. Rerun the rest after a VM reboot. Summary data/logs/suite_shabbat_lanes_summary.txt (worktree) | merge 3b1fdf3 | |
| 2 nav no-peeking 2a-2d | nav-nopeeking, ../openarm-tracer-sim-nav-nopeeking | 2a coded (guard PASS); manual byte check PASS 17:50 (main a727f31 vs nav 931e3e2 byte-identical; nav data/logs/job2/). 2b coded c6cd3de (simulated_drive_velocity). 2c script 931e3e2. Runs queued: nav worktree data/logs/shabbat_job2_queue.sh (manual main vs nav byte check, pipeline seeds 1-3 nav then main, 2c start-independence, nav_pipeline_follow_test) -> now queue 25_job2b.sh (6 GB: seeds 1-3 nav+main, 2c, follow rerun). Decisions N1-N8 recorded (NAV-13, plan report sec 6) | a88d94a (guard stand-in scan), 29c60a7 (plan + NAV-13), 3deba82 (WIP comments + ORACLE report keys) | plan report on branch |
| 3 commit rule | commit-rule-measure, ../openarm-tracer-sim-commit-rule | stages geometry, measure, planner, report done 18:15 (queue 20_job3). Planner: 6 of 29 routes, 23 'can't line up'. Timing OOM-killed at the 4 GB cap at layout 4 (memory +1.3 GB per layout in one process) and layouts whose full check failed raised KeyError: fixed 1b76ab8 (one process per layout, no dry run after a failed full check); rerun QUEUED 26_job3_timing.sh, then report | 2984e28 (script), 1b76ab8 (timing fix) | after timing |
| 4 30 layouts | (report on shabbat-reports) | QUEUED 30_job4.sh | frozen code 9ac34ab | |
| 5 stance optimizer round | frozen worktree ~/runs/stance_round_shabbat/code (main fd35f74, own data/stance_optimizer copy; Dec 10 results copied to ~/runs/stance_round_shabbat/dec10) | QUEUED 50_job5.sh: search, grid, compare, exact, missed, warm (4 GB each; Dec 10 took ~5 h). Earlier result: docs/reports/20261210_0912_stance_twins_search.md (camera-head) | | |
| 6 lens 100 vs 110 | - | SKIPPED: result exists: ~/runs/camera_study/neck/occlusion/FINDINGS.md (+ summary.json, figures/): 620 stances, 71 layouts, arm hides 93.6 % (100 deg) / 92.8 % (110 deg) of hidden pixels; occlusion fails 97 both; view fails 2 vs 0; beaker px mean 54.1 vs 44.9 (640 px). Caveat: view-consistency mismatch open. The separate option charts (options_neck.py, no arms) were stopped by David Dec 9, not rerun. | | |
| 7 nav follow-up A, C | nav-followup-ac, ../openarm-tracer-sim-nav-followup | A DONE 587f1ad (docs/reports/*_arm_base_pose_trace.md: no arm path reads the true pose; view_points_world legacy unused). C script 70aade6 (selftest 11/11), QUEUED 40_job7c.sh (quick then 20 seeds) | spec found: data/logs/shabbat/job7_spec.md (A read-only arm base-pose trace; C localizer particle-filter uncertainty honesty, kinematic, 20 seeds x conditions, no filter change) | | |
| 8 status sweep | shabbat-reports, ../openarm-tracer-sim-reports | DONE | c39bba8 | docs/reports/20261211_1548_status_sweep.md (on shabbat-reports) |
| 9 stance no-peeking plan | shabbat-reports | DONE (22 rows S1-S14, U1-U8; 8 questions) | 1f501d3 | docs/reports/*_stance_nopeeking_plan.md (shabbat-reports) |
| 10 score vs exact | shabbat-reports | script + Dec 3 trial 32226ab (report docs/reports/20261211_1815_stance_score_vs_exact.md on shabbat-reports): 5199 stances, no calc rules: agree-pass 11, agree-fail 4849, score-pass/exact-fail 27 (full_check 16, dry_run 6, body 5), score-reject/exact-pass 13 (voxel bin choice 11, approach 2), not run 299. --calc and --maps 20fedb0 (calc on the 60 no-calc score passes incl. 22 without exact result; calc env = camera-study world without loose furniture, as the current score's calc). QUEUED 28_job10_dec3calc.sh and 35_job10.sh (Shabbat records, after Job 4) | | |
| 11 nav no-peeking 3-5 | nav-nopeeking-35, ../openarm-tracer-sim-nav35 (from nav-nopeeking 931e3e2; fast-forward nav-nopeeking to it after Job 2, whose runs read the nav-nopeeking worktree) | STARTED 18:33: Haiku mapping truth reads + plan for N2, N7, N3, N8 (no edits yet) | | |
| 12 diagnoses | | not started | | |
| 13 perception stand-in | perception-standin, ../openarm-tracer-sim-perception (from main 9194fd2) | STARTED 17:58: design already in design_plan section 18 (M472-M485, Dec 8 numbers PROVISIONAL); plan done (wiring at make_sim_world_model, src/world_model.py:492; segmentation as in stance_checks OcclusionMeter). Provisional choices (Needs a decision 3): stance search keeps truth (Job 9 scope); hotplate stays from the map; beaker geometry from catalog, tilt upright, supported_by = locator surface; camera base pose via base_pose_source; ref_box_px 60 + linear miss curve (M549); neck holds working pose (unseen beaker = reported result). Step 1 DONE a6a7dc9 (PERCEPTION_CFG, src/perception/ detector/locator/fusion; 3 pure tests pass; run manager fixed two fusion rules: 'seen 3 times' counts every sighting; 'moved' never merges an object seen alongside before; both in M549). Step 2 DONE e9493bc (switch in make_sim_world_model, default unchanged; camera_frames = only truth reader; PerceptionSource; perception_log.csv; --perception on pipeline_pick_place_run; switch + no-peek tests; four_doors guard allow-list entry added for the new module; README, design 18.8, M550; 6 pure tests pass). Scene runs QUEUED 27_job13.sh (OFF seed 1 byte compare vs Job 2 main seed 1; ON seed 1) | | |
| 14 docs sweep | docs-update | not started | | |

## Incidents
- 17:45 UTC: Job 1 stance_select_pipeline_test HUNG in step '3. the replay' (log silent since 16:25, 87 min CPU, R state; normal total ~750 s). gdb attach blocked (ptrace). Killed PID 275301 so the suite continues. TODO: rerun alone on suite-speedup and on main to see if it reproduces (cap 6 GB).
- ~17:55 UTC: process 275301 exited by itself (scope gone); the 6 GB jobs can be admitted again. Remaining Job 1 tests to be rerun from the queue (70_job1_rest.sh).
- 18:15 UTC: Job 3 timing stage OOM-killed (kernel, 4 GB cap) after 3 layouts; fixed and requeued (see Jobs row).
- 17:47 UTC: the hung process ignores SIGKILL and cgroup.kill (signal pending, state R, no CPU progress, schedstat frozen; no sudo). It keeps 2.2 GB, so MemAvailable is ~5.4 GB and no 6 GB-cap job can be admitted (needs 6.5). Actions: Job 1 runner stopped (wrapper killed, summary line added), LANES_EXIT written so the queue starts. Job 2 queue split: 10_job2a.sh (manual byte check, 4 GB) runs now; 60_job2b.sh (pipeline seeds, 2c, follow rerun, 6 GB) runs last with SIM_MAX_WAIT_S=900, so it is rejected instead of blocking.
- ~17:00-17:40 UTC: usage limit hit; Job 3 Haiku coder and Job 7A trace agent stopped; resumed after reset. Heartbeat cron added (every 20 min) so the run resumes by itself.

## Needs a decision
(Job 8 items: see its report: item 9 resolver-callable spec, item 14 filter test d, item 13 shapes tool.)
2. (withdrawn ~17:55 UTC: the stuck process exited on its own; no reboot needed)
3. Job 13 perception stand-in: (A) should the stance search use the perceived world (src/stance_select.py:94,445,454; full_check.py:349; stance_checks.py:336)? (B) which entry fields become perceived (supported_by, location, tilt, catalog geometry, hotplate position)? (C) camera base pose from the localizer OK? (D) reference object size and miss-curve shape (M549 PROVISIONAL). (E) neck look-around (18.6). (F) locator bias: the ray through the box centre to the bench plane puts an oblique beaker 4.5-8 cm behind its base (built as specified; options: box bottom edge, or centre minus half the object height). (G) the beaker appears in the world model only after 3 sightings (~0.55 s). (H) detector seed fixed (0 + seed_offset), no run seed yet. Interim choices listed in the Jobs row.
1. sequential_push frozen cases hand_vs_box_link7 / hand_link7_vs_box_converges with the neck: behavior changed (see A), not re-frozen.

## Next
- SIM QUEUE (tmux shabbat_queue, ~/runs/shabbat_queue/daemon.sh, one script at a time in name order): 20_job3 (running 17:50), 25_job2b, 30_job4, 40_job7c, 50_job5, 70_job1_rest (lanes minus the 7 done tests as TAG shabbat_lanes2, then stance_select_pipeline rerun alone with 30 min timeout on speedup and main).
- Job 13 note: design plan section 18 already has the Dec 8 perception design (M472-M485, PROVISIONAL numbers): reuse, do not duplicate.
- Job 3 design: normal approach = scripted drive (follow off): straight leg to approach spot (0.2063 m back) + final in-place turn + creep. Reachable = forward Dubins R 0.9 m (sens 0.5, 1.5), final correction <= 45 deg (p90 recorded; sens 15, 30), total turn <= 90 deg, clearance 0.05 m excluding bench top + no closer to bench front than A'. Good = hard rules + within 10 % of best. Helper scripts in data/logs/shabbat/.
- Worktree setup helper: scratchpad setup_wt.sh (deps cp -al, rm deps/*/.git, symlink .venv, assets/private, data/* except logs). Read-only jobs commit to branch shabbat-reports.
- After suite: manual baseline on main d6be8bb (reference for byte checks) -> manual on nav-nopeeking after 2a and after 2b.
- While Job 1 runs (no other test/sim may run): Job 2a coding (Haiku) in worktree ../openarm-tracer-sim-nav-nopeeking; read-only Jobs 8/9 prep. Next test to run after the suite: Job 2a's four_doors_guard_test + manual baseline byte check.
