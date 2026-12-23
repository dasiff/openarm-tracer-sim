# Fixing the 8 failing tests on main (David's Dec 22 decisions)

Written for: David (the owner of the decisions). Branch `main-test-fixes`, worktree `~/projects/ot-test-fixes`, started from main 7bdc9d02. Not merged, not pushed. CLAUDE.md in the main folder was not touched.
Diagnosis used: `~/scratch/main_failures/report.md`. The task text I was given was cut off after "TESTS TO RUN AT THE END: vlm_checker_test, orchestrator_retry_test, mpvi_pipeline_test, nav_pipeline_follow_localizer_test,"; I ran every test the parts name (listed in section 9).

## 1. Result in one table

| Part | What | State | Commit |
|---|---|---|---|
| 1 | M436 restored in `src/orchestrator.py` | **Built, run, undone.** The 4 checks cannot pass unchanged (section 2). `src/orchestrator.py` is as on main. The attempt is kept as a diff. | c2d0b578 |
| 2 | Checks outdated by M860 | Done. 5 edits cover the 8 check runs. | 0aa970ae |
| 3 | Reach maps | Done: rebuilt, 24 files, 1.1 MB, lossless, tracked, copy saved. `load_maps` stops with an error. `full_check_test` 32/32, `reach_map_restamp --check` 24 current. | ab98328a (load_maps), 7c8ac21f (maps) |
| 4 | `held_mass_ramp_test` | Done. It used the recording only for the model recipe. Passes (63 PASS, 0 FAIL). | 6d25d9fc |
| 5 | `four_doors_guard_test` | Done as asked. Still red on 24 newly visible reads (section 7), as expected. | c4b99687 |
| 6 | Time limit | Done: 299.9 s to 1259.7 s, PROVISIONAL; limit stays 3 x = 3779.1 s. | 6e57a8e2 |

Remaining red: `vlm_checker_test` (46/48), `orchestrator_retry_test` (11/13) (exactly the 4 M436 checks, 2 per test), `four_doors_guard_test` (2 of its checks).
Green now: `full_check_test`, `reach_map_restamp --check`, `held_mass_ramp_test`, `mpvi_pipeline_test`, `nav_pipeline_follow_localizer_test`, `nav_pipeline_follow_test`.

## 2. Part 1: why the M436 restore was undone

What I built (diff in `docs/reports/20261222_part1_m436_attempt.diff`): in `mod_step`, the end-of-step check runs when the module reports done and either no check has failed yet, or the module *newly* reports done (it did not report done on the step's previous tick). When it says "not done" and the module has no `check_failed` routine, the step stays running (`pending_check`), the module is not told, and the step ends at a passing end check or at its time limit. A module with a routine behaves as before. The M860 end check still decides; gripper events stay logged only; no other trigger.

I ran the two unit tests with it. The behavior itself worked (the log shows "the success check failed, no routine to take it: the step is not done yet; the module keeps running"), but the 4 checks do not pass unchanged:

* **orchestrator_retry_test, both M436 checks** (`fail_checks=[1]`): the checker numbers *deciding* calls. Under M860 the pick has its own deciding end check, so call 1 is now the **pick's**, not the place's. The failed check lands on the pick: statuses `['failed','done']` (expected `['done','failed']`), and the pick ends "time limit". This is a counting change from M860 and cannot be fixed without editing the checks. The second check ("a later passing check") has a further problem: its fake module's `done()` is true from step 3 on and never goes false, so there is no "newly done" moment and no second end check, and its extra `gripper_opened` event is log-only now. With the rule "repeat only on newly done, no other trigger" that check can never pass.
* **vlm_checker_test, the M436 check at :239**: it reads `verdicts[0]["details"]["agree"]`; `verdicts[0]` is now the log-only `gripper_closed` entry, which has no `agree`. With the restore the test **crashes** (`KeyError: 'agree'` at :240), which also hides every check after it. On main this check is short-circuited by its first term, so it only fails.

So the rule in the task applies: undone. Logs: `data/logs/orchestrator_retry_test_20261222_*_p1.log`, `data/logs/vlm_checker_test_20261222_*_p1.log` (the `_p1` ones).

**For a module that never reports done** (asked in the task): with the attempted rule the end check only runs when `done()` is true, so it is never run; the step ends only by the module's own error or by the time limit ("time limit" failure). That is also what happens on main today. A module whose `done()` stays true after a failed check is the same: no second check, the step runs to the time limit.

**Decision for David** (my recommendation: option b): (a) keep main's M860 behavior and amend the M436 row; (b) allow me to edit the 4 checks (fail_checks 2 instead of 1, find verdicts by event name, give the "later pass" fake a done that drops and returns), then re-apply the saved diff; (c) leave the 4 checks red and list them in `known_failing.txt`. Also noticed, not changed: the M436 branch in the event path of `mod_step` (`src/orchestrator.py` about :341-357) is unreachable, because `decides` is always False there.

## 3. Part 2: the checks made outdated by M860

All 8 check runs the diagnosis names (line numbers as on main before the edit):

| # | File and line (before) | Check | Edit |
|---|---|---|---|
| 1 | `experiments/vlm_checker_test.py:235` | "the deciding check calls the VLM once and the oracle once" | now expects two entries `[gripper_closed (logged only), end of pick (decides)]`, VLM and oracle in the end entry, no VLM in the event entry |
| 2 | `experiments/vlm_checker_test.py:304-305` | "a group is checked once, one VLM call" | two VLM calls (end of pick, end of place) and four entries, only the two end checks decide |
| 3 | `experiments/vlm_checker_test.py:307` | prompt has the group's descriptions and the final criterion | reads the **last** VLM call (`sent`, line ~302), the place's end check |
| 4 | `experiments/vlm_checker_test.py:308` | a two-condition criterion reaches the VLM whole | same `sent` |
| 5 | `experiments/orchestrator_retry_test.py:270` | "one deciding check, at the place" | tags unchanged; two deciding calls (pick, place); four entries; only the end checks decide |
| 6-8 | `experiments/mpvi_pipeline_test.py:75`; the same text in `nav_pipeline_follow_test` and `nav_pipeline_follow_localizer_test` | "place's open event decided and passed" | one edit: both gripper events logged only, both end checks decided and passed, nothing else decided (the two nav tests import this check from mpvi_pipeline_test as `T`, so they share it) |

Each edit carries an "UPDATED with M860 (2026-12-22)" comment. No other check, number or expected value was touched. Results: `vlm_checker_test` 46/48, `orchestrator_retry_test` 11/13 (the 2+2 M436 checks only); `mpvi_pipeline_test` 14/14, `nav_pipeline_follow_localizer_test` 14/14, `nav_pipeline_follow_test` 14/14.

## 4. Part 3: reach maps

**How the 24 maps were made.** `docs/progress.md` (Nov 6) and M160/M520/M539: built 2026-11-06 by `python experiments/reach_map_build.py` with its defaults (option A: no bench in the maps, pedestal out of the stamp), both arms, 12 approach bins, collision filter on (arm, other arm at home, torso, pedestal, base, camera box), settings `GRASP_MAP_CFG`; builder commit e4a51670; Nov stamps left `792b8d74f94a2630`, right `ca6075216ae8a769`; kept since (M539, "built by older code").
**Rebuilt** with the same tool and defaults (`experiments/reach_map_build.py --out data/reach_map_rebuild`, then renamed to `data/reach_map` after the checks; the builder writes each file through a temporary name and renames). Log `data/logs/reach_map_rebuild_20261222_173249.log`; 2 h 1 min wall time (63 min on Oct 19; the machine was shared with another session's runs); peak 2.6 GB.
**Settings that changed since Nov 6:** none in the numbers: `GRASP_MAP_CFG`, `TASK_CFG` and `STAGING_CFG["finger_open"]` are identical to commit e4a51670 (compared by value; the only `STAGING_CFG` change is two unrelated timeouts, NAV-10). What did change is the **robot model and code** since: the neck and camera head (`arm_collision.py` head, M456), robot sensors (`gripper_geometry.py`). So the new stamps differ (left `73446998ad2536fa`, right `65c7391ddb769084`) and the maps are **not voxel-equal** to the Nov ones (as M520 said): the cube count is equal in 6 of 24 maps, otherwise 0.00 to 1.14 % lower (largest: right bin 5, 163,805 to 161,938). Validation: 186,731 of 187,319 random level poses land in a reached voxel (Nov: 186,741 of 187,342).
**Lossless storage.** The builder already stores `np.savez_compressed` (zlib, packed bits). `verify_maps.py` (`~/scratch/main_test_fixes/`, output `data/logs/mtf_20261222_1800/verify_maps.txt`) re-saved every array of every file uncompressed and compared: all arrays equal (dtype, shape, values), the loaded `ReachMap` (cubes, origin, cube size, side, bin) equal, the voxel grid and build info equal, for all 24 files. Nothing rounded, nothing dropped.
**Sizes:** 24 files, 33,106 to 56,708 bytes each (largest 0.057 MB), 1.10 MB total (13.8 MB uncompressed); plus `build_summary.json` 19 KB. Far under the 50 MB per file and 500 MB total limits, so they are committed.
**Git:** `.gitignore` re-includes only `data/reach_map/` (plus `data/reach_map/*.tmp` stays ignored); `data/reach_map` is a real folder in the worktree. 25 files tracked (24 maps + summary). **Copy:** `~/saved_from_worktrees/reach_map/` (25 files, sha256 equal to the tracked ones).
**`load_maps` (src/bench_stance.py):** raises `FileNotFoundError` with a clear message when the folder does not exist or holds no map file of the requested arms (checked on a missing and an empty folder). **Callers this affects** (all call `bench_stance.load_maps`; each now stops instead of continuing with `{}`):
* `src/stance_select.py:432` in `apply_stance_selection`, which `src/mpvi_pipeline.py:71` (`make_pipeline_task`) calls: **every pipeline run without `data/reach_map` now stops with this error** (before, it ran with no maps: the maps only order the approach directions). This is the one real-run caller.
* experiments: `f0_silhouette_check.py:40,43`, `f4_full_check.py:17`, `layouts30_test.py:56` and `layouts30_generate.py:366` (`LAYOUT30_CFG["maps_dir"]` = `data/reach_map_before_bench`), `transit_clearance_test.py:123`, `reach_inverse_scene.py:46`, `scratch_dryrun_setdown_diag.py:50`, `layouts30_pedestal.py:59`, `exact_check_early_stop_live.py:100`, `stance_failure_replay.py:45`, `stance_failure_six_run.py:37,52` (`data/reach_map_before_bench`), `stance_failure_order_test.py:33`, `stance_group_replay_test.py:32`, `c1_validate_stance.py:45`, `exact_check_profile.py:183`; and `docs/reports/reach_heatmap_make.py:243`, `docs/reports/reach_beaker_slider.py:99`.
* Three of those (`layouts30_test.py`, `layouts30_generate.py`, `stance_failure_six_run.py`) read `data/reach_map_before_bench`, which does not exist on this machine (they will now stop with the error).
* **Not affected, and not changed:** `experiments/full_check_test.py:80` uses `SFM.load_maps` = `experiments/stance_from_map.py:59`, a *different* function of the same name, which still returns `{}` silently on a missing folder (the diagnosis named the wrong one). Likewise `stance_score_v2.py`, `stance_score_vs_exact.py`, `stance_score_followup2.py`, `score_miss_diagnosis.py` have their own `load_maps`. Left alone (the task named only `src/bench_stance.py`).
**Tests:** `full_check_test` 32/32 (was 30/32; the log prints "24 reach maps", the two quick-search checks pass); `reach_map_restamp --check` "24 maps current, 0 with another stamp", exit 0. **Noticed, not changed:** `experiments/known_failing.txt` still lists `reach_map_restamp` (M539, "built by older code"); it now passes, so the suite will print "KNOWN now PASSES".
**Baselines not compared:** the pipeline's stance search takes the approach-direction order from these maps; all three pipeline tests pass, but I did not compare pipeline output byte-for-byte with `experiments/baselines/` or `data/cc_baseline/`.

## 5. Part 4: held_mass_ramp_test

The test took only `load_recording(FREEZE_REC)["meta"]` from the deleted recording, and only to give `build_model` the model recipe (`meta["model"]`, which rebuilds the model from the project's current scene and robot files, with the cameras of the recording). The recorded motion is never used. Cases 13, 18 and 19 step no physics (`mj_forward`, `SagLayer.correct/observe`). Changed: `fmodel = load_task(cameras=False).model` (task scene, current robot), two now-unused imports and the `FREEZE_REC` line removed. No check or expected value touched. Result: `RESULT: PASS`, 63 PASS, 0 FAIL (was FileNotFoundError). Three other scripts (`bounce_freeze_metrics.py`, `bounce_ramp_metrics.py`, `sag_feedforward_check.py`) still read the deleted recording; not changed.

## 6. Part 5: four_doors_guard_test (what was built)

* **Approvals named by file, function and code text, not line number.** One table `APPROVED_READS` (rows: function, code line without its comment, read text, label, reason, count) replaces `LABELS` and `ROBOT_MODEL`; `KNOWN_STANDIN` and `KNOWN_UNSCANNED` use the same keys. Converted mechanically from the old tables on the last tree where the guard passed (parent of 9455aaec): 267 labelled + 68 robot-model reads, reproduced exactly (322 keys; scripts in `~/saved_from_worktrees/main-test-fixes/`). A row covers exactly `count` reads: **a second copy in another function, or a further copy in the same one, is not covered.** `--print-open` lists every read not approved.
* **Carried over (12 reads):** approvals whose literal body name became the constant (M869): `elbow_clearance_log` (bench, 4 reads), `full_check` (3), `pour_scene` (2), `staging_source` (2), `task_beaker_hotplate:view_points` (1). Same read, same lookup; their reasons say so. If you do not want them carried, they are the rows marked "carried over 2026-12-22".
* **Added approvals** (marked "Added 2026-12-22"): `make_scripted_manipulation` `robot_base_pose` x2 (the kinematics line and `forward`, M863, label ALLOWED TO CHEAT); the two logging reads `data.xpos[arm.tcp]` and `data.qpos[_free:_free+3]` in `make_scripted_manipulation.step_inner` (the TRACE record, commit 0fac122a, label ORACLE; nothing in src reads TRACE); the scripted pick's `beaker_position(model, data)` in `make_scripted_manipulation.obj_pose` (M861).
* **Blind spot 1 closed (oracle door).** Every public function of `src/oracle.py` is now an oracle-door read when called from a module outside the doors, however imported: `from src.oracle import X [as Y]`, `oracle.X`, `from src import oracle as Z`, or through a module that re-exports it.
* **Blind spot 2 closed (names in constants).** A `.body/.geom/...(NAME)` lookup with `BEAKER_BODY`, `HOTPLATE_BODY` or `BENCH_BODY` (also `task_config.NAME` and `import ... as ALIAS`) is scanned like the literal name. The test fails if those constants disappear from `src/task_config.py`. Limit: a name copied into another variable first (`n = BEAKER_BODY; model.body(n)`) is still not seen (it belongs in `KNOWN_UNSCANNED`, as before).
* **Proof by temporary forbidden reads (added to `src/orchestrator.py` / `src/mpvi_modules.py`, test run, then `git checkout`; the open list afterwards equals the one before).** Oracle door: `_o_tmp.beaker_position(...)`, `from src.oracle import beaker_position as _bp_tmp; _bp_tmp(...)`, and a re-exported `from src.mpvi_modules import beaker_position` call; the test said `src/orchestrator.py: 3 read(s) of simulator state, not listed; first at line 453 in _tmp_peek_a (oracle door: beaker_position(...))`. Constants: `model.body(BEAKER_BODY)`, an alias `_HP_tmp`, and `_tc_tmp.BENCH_BODY`; the test said `src/orchestrator.py: 3 read(s) ... first at line 452 in _tmp_peek_d (model.body(BEAKER_BODY))`. Second copy of an approved read: the TRACE `data.qpos` line copied into a new function (`1 read(s) ... not listed ... in _tmp_copy_elsewhere (data.qpos)`) and doubled inside `step_inner` (`1 read(s) ... in make_scripted_manipulation.step_inner (data.xpos)`).

## 7. Part 5: the reads the test now finds that I did not approve (24)

The test stays red on these (2 of its checks): 17 reads in 7 modules not in `KNOWN_OPEN`, and 7 reads that push `staging_source` (listed 12, found 16) and `task_beaker_hotplate` (listed 10, found 13) over their counts. All are oracle-door calls (blind spot 1); none was visible to the old scan. I did not change any count. "Affects the robot" is from reading the code and its comments (not from running).

| File:line | What it reads | Affects what the robot does? |
|---|---|---|
| `src/elbow_clearance_log.py:54` | `oracle.joint_anchor`: true elbow joint height | No. Logging monitor (docstring "Logging only"). |
| `:59`, `:60`, `:62` | `oracle.contact_count`, `contact_at`, `contact_force`: true contacts and force with the bench | No. Same monitor, log only. |
| `:69` | `oracle.geom_gap`: true gap to the bench | No. Same monitor. |
| `src/localizer_log.py:67` | `oracle.base_pose`: the **true start pose**, used to reset the odometry and to start the particle filter | **Yes, in the simulation:** the filter's start pose and the odometry reference come from truth (the module's own "stage 4 stand-in", to be replaced by self-orientation). |
| `src/localizer_log.py:72` | `oracle.loose_furniture_geom_mask`: which geoms are loose furniture | No. Labels for the log only. |
| `src/localizer_log.py:86` | `oracle.base_pose`: true pose each tick | No. Log only. |
| `src/mpvi_monitors.py:96`, `:133`, `:139` | `beaker_free_qadr`, `beaker_qpos` (x2): true beaker position in the carry-slice monitor | No. The monitor only logs (comments "ORACLE (log only)"). |
| `src/mpvi_pipeline.py:83` | `make_oracle_checker(...)`: builds the success checker (truth) | **By design, yes:** its verdict is the end-of-step check that decides success of a pick or place (M860) when the oracle is the checker; the allowed "success checks only" exception. |
| `src/odometry_log.py:41` | `oracle.base_pose`: true start pose, used to reset the odometry sensor | **Partly:** it sets the odometry sensor's start from truth (stage 3 stand-in). |
| `src/odometry_log.py:45` | `oracle.base_pose`: true pose each tick | No. Log only. |
| `src/perception/log.py:93`, `:134` | `oracle.body_position`, `oracle.beaker_position`: true object positions for the chart columns | No. Log only ("the chart only"). |
| `src/robot_helpers.py:98` | `oracle.contact_geoms`: true contacts in the contact monitor | No. Goes into the episode summary only. |
| `src/staging_source.py:753`, `:759` | `oracle.base_pose` at an arrival, beside the believed pose | No. `arrival_true` for the report, "logs only, never a decision". |
| `src/staging_source.py:1086` | `oracle.base_pose` at the handoff | No. Report only. |
| `src/staging_source.py:1097` | `oracle.geom_gap`: true base-to-bench clearance | No. `min_clearance_true` for the report. |
| `src/task_beaker_hotplate.py:373`, `:374` | `beaker_free_qadr`, `beaker_qpos`: true beaker position as extra log columns | No. Log only. |
| `src/task_beaker_hotplate.py:377` | `check_success`: the episode's success check | By design the oracle's job: decides the episode outcome, not the robot's motion. |

Three of these touch the simulated robot's own start state or step verdict (`localizer_log.py:67`, `odometry_log.py:41`, `mpvi_pipeline.py:83`); the other 21 are logs or reports.

## 8. Part 6

`experiments/test_medians.csv`: `nav_pipeline_follow_test` 299.9 to **1259.7 s** (the diagnosis's full run, 20 min 59.7 s), `n_runs` 1, the source column starts with "PROVISIONAL one full run at bfbeb68b on 2026-12-22". The runner's limit stays 3 x the median = 3779.1 s. The file's line endings (CRLF) were preserved (one line changed). My own run of the test took 16 min 5 s, inside the limit (run directly, not through `run_timed.py`).

## 9. Tests run (each alone, through `run_capped.sh` under the shared simulator lock, one at a time; real exit codes from the logs' own `=== exit` lines)

| Test | Result | Time | Peak RSS | Log (in `data/logs/mtf_20261222_1800/`) |
|---|---|---|---|---|
| `full_check_test` | exit 0, 32/32 | 1:55.8 | 4.70 GB | `full_check_test.log` |
| `reach_map_restamp --check` | exit 0, 24 maps current | 0:05.6 | 2.31 GB | `reach_map_restamp.log` |
| `held_mass_ramp_test` | exit 0, PASS (63) | 0:06.0 | 2.30 GB | `held_mass_ramp_test.log` |
| `mpvi_pipeline_test` | exit 0, 14/14, SUCCESS | 13:10.6 | 4.34 GB | `mpvi_pipeline_test.log` |
| `nav_pipeline_follow_localizer_test` | exit 0, 14/14 | 22:32.3 | 4.25 GB | `nav_pipeline_follow_localizer_test.log` |
| `nav_pipeline_follow_test` | exit 0, 14/14 | 16:05.2 | 4.31 GB | `nav_pipeline_follow_test.log` |
| `vlm_checker_test` | exit 1, 46/48 (the 2 M436 checks) | 0:02 | 0.2 GB | `vlm_checker_test.log` |
| `orchestrator_retry_test` | exit 1, 11/13 (the 2 M436 checks) | 0:01 | 0.2 GB | `orchestrator_retry_test.log` |
| `four_doors_guard_test` | exit 1 (2 checks, section 7) | 0:04 | small | `four_doors_guard_test.log` |

Caution: the `exit N` numbers in `chain.status` in the same folder are wrong (always 0: the status line read `$?` after a `$(date)`); use the logs. The two small tests (`vlm_checker_test`, `orchestrator_retry_test`) and the Part 1/Part 5 runs were also run before the chain on 1 GB caps without the simulator lock: they load no simulator (fake modules, static scan). No full suite was run.

## 10. Not built, needs a decision, noticed

**Not built:** Part 1 (undone, see 2). Nothing else.
**Needs a decision (David):**
1. M860 against M436: options a, b, c in section 2 (b needs permission to edit the 4 checks).
2. The 12 carried-over literal-to-constant approvals in the guard (section 6): keep, or drop them so they show as open.
3. The 24 reads in section 7: approve some, add the modules to `KNOWN_OPEN`, or route them through the sensors / remove them. The three that affect the simulated robot's start state or verdict are marked.
4. `load_maps` in `experiments/stance_from_map.py:59` (used by `full_check_test`) still returns `{}` silently for a missing folder: make it fail the same way?
5. Whether to remove `reach_map_restamp` from `experiments/known_failing.txt` (it now passes) and to amend M539 ("deliberately kept built by older code"; the maps are now rebuilt).
6. Whether the tracked maps (1.1 MB) are what you want in git; and whether pipeline baselines should be re-checked now that the approach-direction order comes from the new maps.
7. The seed median for `nav_pipeline_follow_test` is PROVISIONAL (one run).
**Noticed, not changed:** M436 branch in `mod_step` unreachable (`src/orchestrator.py` ~:341-357); three scripts read the deleted `data/closed_loop` recording (`bounce_freeze_metrics.py`, `bounce_ramp_metrics.py`, `sag_feedforward_check.py`); `chain.status` exit numbers (my script's bug; the logs are right); `assets/private` is an untracked symlink in the worktree (not staged); `deps/*` folders in the worktree hold symlinks to the main folder's files.
