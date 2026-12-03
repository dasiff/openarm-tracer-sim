# Direct component tests with the filter off, filter memory profile, remaining test and IK alignments (task 4d5f, third round)

Date 2026-12-03 (runs 00:11 to 01:25). Previous report: docs/reports/20261202_1940_hand_target_world_ik.md. Nothing pushed to main. Full suite not run (by instruction).

## 0. Backup

`git push origin main:backup-dec2` done at 00:00: backup-dec2 is now 36228a7fb5d263c755bece8e23bf5cab87543f6c (fast-forward from 2662899, the earlier backup). Remote main unchanged at 6a489d3928593701e5e1f1401f812e19f5564214.

## 1. Direct component tests, filter explicitly off (M389)

| Test | Filter on (previous round) | Filter off (this round) | Log |
|---|---|---|---|
| gripper_force_test | 19 of 34 | **34 of 34**, exit 0 | data/logs/t4d5f5_a_gripper_20261203_0011.log |
| grasp_lift_test | 1 of 4 | **4 of 4**, exit 0 (lift 106.6 mm, fingers at the 8 N cap) | data/logs/t4d5f5_b_grasp_lift_20261203_0011.log |
| target_mode_test | 14 of 16 | **16 of 16**, exit 0 | data/logs/t4d5f5_c_target_mode_20261203_0011.log |
| landing_cue_test | 2 of 4 | **4 of 4**, exit 0 (all four drop_trace runs with --safety-filter off) | data/logs/t4d5f5_d_landing_cue_20261203_0011.log |

Each test sets the filter off explicitly: gripper_force_test and grasp_lift_test pass loop_cfg={"safety_filter_mode": "off"} to run_beaker_episode; target_mode_test puts "safety_filter_mode": "off" in its loop config; landing_cue_test passes --safety-filter off to experiments/drop_trace.py, which gained that option (default "on"). The comment on each is "component test; the filter is tested by its own tests and the full pipeline runs".

The filter-on failures are therefore the filter's effect on direct arm commands, not a fault in the tests: with the filter off all four pass.

## 2. Filter memory profile (read-only, command_bridge_test unchanged)

Method: scratch wrapper /home/vboxuser/scratch/4d5f/filter/mem_profile.py. It monkeypatches SafetyFilterPlugin.__init__ and process (this process only): every 200 filter calls it logs RSS, peak RSS, the recorder (plugin.rec) rows and bytes, history length, override log length, the braking rule dict and rule-cache sizes (on ObstacleFeed, src/safety_filter/braking.py), the resolver's table and world caches, and the number of live plugin objects; a weakref finalizer logs when each plugin is freed. A thread logs RSS every 5 s with or without the filter. The test file is unchanged; the run is under run_capped.sh (6 GB cap).

Results (logs: /home/vboxuser/scratch/4d5f/filter/mem_on2_20261203_0123.log, mem_off_20261203_0011.log; test logs data/logs/t4d5f5_h2_memon_20261203_0123.log, t4d5f5_i_memoff_20261203_0011.log):

| Time (s) | Filter calls | Filter ON RSS (MB) | Filter ON peak (MB) | Filter OFF RSS (MB) |
|---|---|---|---|---|
| 5 | 0 | 2889 (before any filter) | 2889 | 3229 |
| 21 | 200 | 3954 | 5757 (plugin #1 creation) | 3386 (at 10 s) |
| 40 | 1000 | 3986 | 5779 | 2974 (at 15 s) |
| 60 | 2000 | 4039 | 5824 | 2941 (at 30 s) |
| 65 | 2114 (5 s sample) | 4965 | 6323 | (run ended at 36 s, 0 filter calls) |
| 78 (END) | 2114 | 5724 | 6323 | 2947 (END) |

Peak RSS by /usr/bin/time: 6,474,532 kB (6.47 GB) with the filter on, exit 0; 4,044,300 kB (4.0 GB) with it off, exit 0. The earlier kills at check 21 (exit 143) happened at the same point: the peak at plugin creation exceeds the 6 GB scope cap, and this run reached 6.47 GB without being killed, so the cap is at the edge.

Per component (filter on, 2114 calls, 6 plugins over the run):
- Plug-in objects: one live at a time between episodes (plugin #N is freed when #N+1 is created; FREED lines in the log). Live count 2 to 3 at 67 to 78 s, released at the end (cyclic garbage collected at the next gc, which runs every 200 calls). No plugin objects accumulate across episodes.
- Plug-in construction (src/safety_filter_plugin.make_sim_plugin): load_robot_only_model() is compiled twice per plugin (RobotShapes for the resolver and again for the braking feed). This is the transient peak (+1.8 GB at plugin #1 creation; RSS steps up with each plugin and is not returned to the OS).
- Recorder (plugin.rec, src/safety_filter_plugin.py process/_record): 1.05 KB per call (0.76 MB at 728 calls; 0.34 MB at 328 calls). Per plugin. It is not cleared: save() (every flush_every = 3000 calls) rewrites the whole recording. Unbounded within one run: 1 hour at 150 Hz is about 540,000 calls, about 570 MB for one plugin.
- History (plugin.history, deque maxlen history_len 300): bounded at 300.
- Braking rule dict (ObstacleFeed._rules, keys from the shape attributes including exempt_arms, M384): constant at 618 keys; bounded by the shape pairs, not by calls.
- Braking rule-array cache (ObstacleFeed._rule_cache): 1 entry; cleared above 16 entries (braking.py _rules_for).
- Resolver table cache (tick.Statics._tables): 1 entry; capped by cfg ARRAY_FORM table_cache.
- Resolver world cache: 1; override log: 0; excluded sets: 0.
- Module level: config._REACH_CACHE (keyed by offset) and shapes._NEVER_CLOSE (replaced on each load): bounded.

Verdict: no leak of per-tick structures. Each plugin's state is bounded except the recorder, which grows about 1 KB per call inside a single run and is released when the run's plugin is freed. Across episodes the plugins are freed. The memory the cap trips on is the peak when a plugin is built (two robot model compiles), on top of about 2.9 GB of process baseline (MuJoCo and the test's scene). Whether it would grow without limit over a long run: the recorder would, linearly, within one run; nothing else.

## 3. full_check_test (M390)

Expectation changed from home_clearance to placed_beaker (the placed-beaker limit is 20 mm, M387; the arms are 14 mm from the beaker on the hotplate at this stance). The check that the stance is rejected and the zero solver calls check are kept. Result: **31 of 31 PASS**, exit 0 (data/logs/t4d5f5_e_full_check_20261203_0011.log).

## 4. transit_clearance_test: held-height check removed (M391)

The section-4 check "a pedestal height where the arms alone are clear but the held beaker is not is caught" is removed (with its caught variable). The other section-4 checks are kept. Result: **15 of 15 PASS**, exit 0 (data/logs/t4d5f5_f_transit_20261203_0011.log). Outcome PLAN_FAILED with a labelled clean stop: stall and recovery reported, closest approach 39.43 mm (margin 10 mm) to task_beaker_bottom of task_beaker (the held beaker). The place still fails after the stall (earlier report section 3).

## 5. Pick path IK uses the move rules (M392)

Every pick path point that was on ik_pos_tol 0.5 mm now uses its move class bound, through full_check._pick_point_bound (path names mapped to the pick's steps): over, lift and back are open-air (stop_tol_transit_m 15 mm); standoff (the DOWN move's end) and grasp (the IN move's end) are precise (stop_tol_pick_m 5 mm). Points without a pick path name keep ik_pos_tol. Reach maps keep their own tolerance (src/reach_map.py, src/stance_passes.py).

Sampler, seed 811929025, PLAN4, all 50 candidates (record data/logs/sampler_records/sampler_filter_seed_all_811929025_20261203_012309_685683.json; log data/logs/t4d5f5_j_sampler_all_20261203_0011.log, exit 0):

| Check | Before (report 1940, same code except item 5) | After item 5 |
|---|---|---|
| Full-check PASS | 12 | 12 |
| home_clearance | 13 | 13 |
| ik (task 1 pick, grasp path) | 11 | 11 |
| place_angle_window | 7 | 7 |
| occlusion | 2 | 2 |
| placed_beaker | 2 | 2 |
| body | 2 | 2 |
| view | 1 | 1 |
| Trial run ran | 12 | 12 |
| Trial run PASS | 11 | **10** |
| Trial run FAIL | 1 (draw 48, pick IN STALL 8.2 mm, bound 5 mm) | **2**: draw 48 (same) and draw 7: pick OVER STALL 34.4 mm from its waypoint, bound 15 mm |

Stance found: yes. The first candidate in generator order is still candidate 1 (full check PASS 26.4 s, trial PASS 20.7 s); the pipeline's answer is unchanged.

Finding: the looser full-check IK bound (item 5) lets draw 7 through the full check, where the trial run then stalls 34 mm short of the OVER waypoint. Before item 5 it passed the trial. This is a real effect of the decided change, not a test fault; it needs David's decision (section 8).

## 6. path_in_test

**5 of 5 checks PASS, PASS ALL**, exit 0 (log data/logs/t4d5f5_g_path_in_20261203_0011.log).

## 7. Item 6

No change to the hand exemption (link 7 stays out) and no change to palm-vs-hotplate behaviour (the place window still shows palm-hotplate pushes, see the 1940 report).

## 8. Not done, and David's decisions

Not done:
- Full suite (not run, by instruction). mpvi_text_test (not run, by instruction).
- The memory cap: not changed (command_bridge_test is not to be changed).
- Recorder growth: not capped or flushed-and-cleared (not decided).
- Two model compiles per plugin (make_sim_plugin): not changed.
- Draw 7 trial stall: not fixed.
- Palm-hotplate pushes in the place: not changed (item 6).

Decisions for David:
1. Item 5: accept that draw 7 passes the full check and fails the trial (trial PASS 10 instead of 11), or tighten the full-check IK for the OVER point again?
2. Memory: the filter's default-on cost (about 2.9 GB baseline, plus about 1.8 GB at each plugin creation) pushes command_bridge_test over the 6 GB cap. Raise that test's cap, make the plugin build once per process (one compile), or both?
3. Recorder: cap or clear the recorder at each flush (unbounded within one long run, about 1 KB per call)?
4. Palm-hotplate: exempt the hand from the hotplate while its target is the beaker being placed on it?
5. Link 7 (wrist) in the hand exemption?

## 9. Files and commits this round

Commits: b4b00ce (item 1, M389); 847c841 (item 3, M390 expectation); 75de284 (item 4 code) and b16ca70 (rows M390 and M391 written, after the item-4 commit referenced them); ad7ab6d (item 5, M392); progress 21969b8 and this report's commit.

Files: experiments/gripper_force_test.py, grasp_lift_test.py, target_mode_test.py, landing_cue_test.py, drop_trace.py (--safety-filter, default on), full_check_test.py, transit_clearance_test.py, src/full_check.py (_pick_point_bound, pick path IK), docs/mpvi_decisions.md (M389 to M392), docs/progress.md, docs/reports/20261203_0130_direct_memory_ik.md (this file). Scratch (outside the repo): /home/vboxuser/scratch/4d5f/filter/ (mem_profile.py, chain4.sh, filter_seed_all.py, command_bridge_filter_off.py).

Decision rows: M389 (item 1, direct tests with the filter off), M390 (item 3, full_check expectation), M391 (item 4, held-height check removed), M392 (item 5, pick path IK move bounds).

Push status: nothing pushed to main. Backup branch backup-dec2 = 36228a7.
