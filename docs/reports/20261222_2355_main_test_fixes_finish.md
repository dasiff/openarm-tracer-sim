# Finishing the main-test-fixes branch (David's Dec 22 follow-up task)

Written for: David (decisions are yours). Branch `main-test-fixes`, worktree `~/projects/ot-test-fixes`, started from tip bcbb740a. Not merged, not pushed. Earlier report: `docs/reports/20261222_2200_main_test_fixes.md`.

## 1. Result in one table

| Part | What | State | Commit |
|---|---|---|---|
| 1 | M436 restored for the M860 end-of-step check; its 4 checks edited | Done. The 4 edited checks FAIL without the change and PASS with it. `vlm_checker_test` 48/48, `orchestrator_retry_test` 13/13. | 2cacae65 |
| 2 | `stance_from_map.load_maps` stops on a missing or empty folder | Done. 3 callers (section 4). | 0e7f79cb |
| 3 | `reach_map_restamp` in `known_failing.txt` | It passes (exit 0, 24 maps current). Removed from the list. | c14ece18 |
| 4 | Read-only audit | Done (section 5). Nothing in `src/` or the guard test was changed for it. | this report |

Tests at the end: see section 7.

## 2. Part 1: M436 restored, the 4 checks edited

**Change in `src/orchestrator.py`** (the saved diff `docs/reports/20261222_part1_m436_attempt.diff`, applied unchanged with `git apply`): after a failed end-of-step check, a module with a recovery routine (`check_failed`) behaves as before (the routine takes it). A module with none: the step stays `running`, the module is not told, `pending_check` is set. The end check runs again only when the module *newly* reports done (it did not report done on the step's previous tick); there is no other trigger. The M860 end check still decides; the gripper events stay logged only. The step ends at a passing end check, at the module's own error, or at the time limit ("time limit").

**A module that never reports done:** its end check never runs (it only runs when `done()` is true). The step ends only by the module's own error or by the time limit. This is the same as on main today. A module whose `done()` stays true after a failed check also gets no second check and runs to the time limit (this is why the "later pass" fake below has to drop and raise done).

### The 4 checks, before and after

Only these edits were made (every other check, number and fake is untouched). The shared helper `run_group` in `vlm_checker_test.py` now also accepts a list of replies (a string still means "that reply every time", so every other caller behaves as before).

**1. `vlm_checker_test.py` section 4, "a VLM NO with no routine to take it".**
Before: read `verdicts[0]["details"]["agree"]` and `verdicts[0]["reason"]` (under M860 `verdicts[0]` is the logged-only gripper event, which has no `agree`: the check crashed with `KeyError: 'agree'`).
After: reads the end-of-step entry `end_entry = next(x for x in verdicts if x["event"] == "end of pick")` and additionally requires `end_entry["decides"] is True`. All the original conditions are kept: `failure is None`, `not finished`, `status[0] == "running"`, `agree is False`, `"the VLM says NO" in reason`.

**2. `vlm_checker_test.py` section 4, "the VLM's NO on a two-condition criterion".**
Before: one reply `"NO, the task is not complete"` for every call. Under M860 the NO hit the pick's end check, so the pick never ended and the place never started (`status[1]` stayed `pending`).
After: replies `["YES, the task is complete", "NO, the task is not complete"]` (the pick's end check passes, the place's end check fails). Conditions kept: `failure is None`, `status[1] == "running"`, `agree is False`, `"the VLM says NO"`. Added (tighter, not looser): `status[0] == "done"`, last verdict event `"end of place"` and `decides is True`.

**3. `orchestrator_retry_test.py` section 3, "no routine to take a failed check".**
Before: `checker([1])` (fail deciding check number 1). Under M860 check 1 is the pick's end check, so the pick failed instead of the place (status `['failed','done']`).
After: `checker([2])` (check 2 is the place's end check). The condition list is unchanged: `finished`, no `failure`, `status == ['done','failed']`, `failed_steps == [time limit]`, `recovers == 0`, `handed == []`, `manip.n > 5`, `attempts == [(0,1,'done'),(1,1,'failed')]`.

**4. `orchestrator_retry_test.py` section 3, "a later passing check ends the step".**
Before: `checker([1])`; the fake `Again` only added a second `gripper_opened` event at its fifth step; `len(ck["calls"]) == 2`.
After: `checker([2])`. The fake `Again` (local to this one check, no other check uses it) also gets `done()` returning False for one step (the fourth step of the place) and True again from the fifth, so the module newly reports done. The call-count condition is now the exact list `["Pick up the beaker", "Place the beaker on the hotplate", "Place the beaker on the hotplate"]` (pick's end check, the place's failed one, the place's passing one: stricter than a count of 2). Kept: `finished`, no `failure`, `status == ['done','done']`, no `failed_steps`, `attempts == [(0,1,'done'),(1,1,'done')]`. The extra gripper event is still emitted (it is logged only now and does not cause the second check).

**What the checks prove together.** (a) After a failed end check with no routine, the step is not failed: check 3 ends at the time limit with code "time limit" (not "check") and the module kept running (`manip.n > 5`); check 1 (vlm) shows `status == "running"`, no failure, not finished. (b) A later passing check ends the step: check 4 ends `['done','done']` with no failed steps and three checker calls. No condition was removed or loosened.

### Proof that the checks still catch the problem

Run on the edited tests, first with `src/orchestrator.py` as on main (without the diff), then with the diff (logs in `data/logs/mtf2/`):

| Check | Without the diff | With the diff |
|---|---|---|
| vlm 1 (VLM NO, keeps running) | FAIL | PASS |
| vlm 2 (two-condition NO) | FAIL | PASS |
| retry 3 (no routine, time limit) | FAIL, step marked failed with code `check` (`[{'segment': 1, 'reason_code': 'check', 'reason': 'success check failed: the beaker is not held'}`) | PASS |
| retry 4 (later passing check) | FAIL, `checks 2 status ['done', 'failed']`, failed with code `check` | PASS |

Totals. Without the diff (run in a copy of the tree whose `src/orchestrator.py` is main's, bcbb740a, so the queued simulator run was not disturbed; logs `*_nodiff.log`): `vlm_checker_test` exit 1, **46/48** and `orchestrator_retry_test` exit 1, **11/13**; the failing lines are exactly the four checks above and nothing else. With the diff (the worktree): `vlm_checker_test` exit 0, **48/48**; `orchestrator_retry_test` exit 0, **13/13** (logs `*_diff.log`; the final runs are in section 7).

**Docs:** M436 row marked RESTORED 2026-12-22 and M860 row marked AMENDED (`docs/mpvi_decisions.md`); `docs/design_plan.md` section "Failure handling" gets the 2026-12-22 sentence; `docs/progress.md`.

**Run note:** another session's simulation (a bisect run in `~/scratch/bisect_weight_clock`) held the whole 8 GB budget, so `run_capped.sh` kept my 1 GB jobs waiting. The two unit tests load no simulator (fake modules, about 0.2 GB), so I ran them through `run_capped.sh` with `SIM_OLD_JOB_GB=0` (the wrapper's own switch for ignoring unregistered jobs) and `CAP_GB=1`. The simulator tests (section 7) waited their turn behind the shared lock.

## 3. Part 2: `stance_from_map.load_maps`

`experiments/stance_from_map.py` `load_maps(path)` now raises `FileNotFoundError` with a clear message (what is missing; the maps are built by `experiments/reach_map_build.py`, about 63 min, or restored from a copy; folder `data/reach_map`) when the folder does not exist or holds no `*_bin*.npz` file. Checked on a missing and an empty temporary folder, and on the real folder (24 maps loaded).

**Callers this affects** (searched the whole repo for imports in every style; no one else calls it):
* `experiments/stance_from_map.py:283` its own `main` (`--maps`, default `data/reach_map`).
* `experiments/stance_selection_timing.py:69` (`--maps`, default `data/reach_map`).
* `experiments/full_check_test.py:80` (`SFM.load_maps(.../data/reach_map)`): a test, passes with the folder present (section 7).
`stance_check_profile.py`, `stance_checker_build_time.py` import the module but only use `CASES` and `req_row`, not `load_maps`. The loaders with the same name in `stance_score_v2.py`, `stance_score_vs_exact.py`, `stance_score_followup2.py`, `score_miss_diagnosis.py` are separate functions and were not touched.

## 4. Part 3: known-failing list

Command exactly as `run_tests.sh` runs it for the name `reach_map_restamp`: `python experiments/reach_map_restamp.py --check`. Result: exit 0, "current stamps {'left': '73446998ad2536fa', 'right': '65c7391ddb769084'}; 24 maps current, 0 maps with another stamp" (log `data/logs/mtf2/reach_map_restamp.log`). So the line was removed from `experiments/known_failing.txt` (the three header comment lines stay; `run_tests.sh` skips comments and blank lines, so an empty list works). Not changed: the M539 row text ("deliberately kept built by older code") is now out of date because the maps were rebuilt; listed under decisions.

## 5. Part 4: read-only audit (nothing changed)

Method: I opened every call site, followed the returned value through the module to where it is stored, written or compared, and then to its consumers (`grep` over `src/` and `experiments/`). Groups: **L** only logs or reports; **S** scores success; **U** sets up the simulation (a sensor's or filter's start) before the robot starts; **D** feeds a robot decision; **?** unclear. No read is in group D or ?; two are U, two are S, twenty are L.

### 5a. The 24 reads

| # | File:line | Function | What it reads (oracle function) | What the value is used for | Group |
|---|---|---|---|---|---|
| 1 | `src/elbow_clearance_log.py:54` | `make_elbow_clearance_monitor.step` | `joint_anchor`: true height of each elbow joint | lowest elbow height and its time, into `state` and then `write_elbow_clearance` JSON; read by tests/reports only | L |
| 2 | `:59` | same | `contact_count`: number of live contacts | loop bound over the contacts | L |
| 3 | `:60` | same | `contact_at`: the i-th live contact | compared with the arm part and bench geom sets, sets "touched" in the JSON | L |
| 4 | `:62` | same | `contact_force`: the contact's force | largest bench force per part, JSON | L |
| 5 | `:69` | same | `geom_gap`: true gap, arm part to bench | smallest gap (mm) per part, JSON | L |
| 6 | `src/localizer_log.py:67` | `make_localizer_monitor.step` | `base_pose`: true start pose, first tick | resets the odometry sensor and is the particle filter's start pose (section 5b) | U |
| 7 | `:72` | same | `loose_furniture_geom_mask`: which geoms are loose furniture | label for the logged `loose_share` column | L |
| 8 | `:86` | same | `base_pose`: true pose every tick | the true columns of the log rows and update rows; the summary's error numbers | L |
| 9 | `src/mpvi_monitors.py:96` | `make_carry_slice_monitor` | `beaker_free_qadr`: where the beaker's free joint sits in qpos (a number fixed by the model) | the address used by rows 10 and 11 | L |
| 10 | `:133` | `...tick` | `beaker_qpos`: true beaker xy at the grasp | start of the carry-slice reference line and the hand-to-beaker offset, for the "carry_slice" log entry | L |
| 11 | `:139` | `...tick` | `beaker_qpos`: true beaker xy every carry tick | distances of the beaker rim to the slice, logged | L |
| 12 | `src/mpvi_pipeline.py:83` | `make_pipeline_task.make_policy` | `make_oracle_checker(...)`: builds the checker that reads the true beaker position (pick) and the exact success check (place) | its verdict is the end-of-step check of every pick and place (M860): it decides whether the step is done; a failed verdict goes to the routine's re-attempt (section 5b). With `checker="vlm"` the VLM decides and this verdict is logged beside it | S |
| 13 | `src/odometry_log.py:41` | `make_odometry_monitor.step` | `base_pose`: true start pose, first tick | `sensor.reset(x, y, heading)`: the odometry sensor's start (section 5b) | U |
| 14 | `:45` | same | `base_pose`: true pose every tick | the true columns of the odometry log | L |
| 15 | `src/perception/log.py:93` | `make_kinds_log.step` | `body_position`: true position of a detected object's body | CSV columns and the error beside the detector's estimate ("the chart only") | L |
| 16 | `:134` | `make_perception_log.step` | `beaker_position`: true beaker position | CSV columns and the estimate error | L |
| 17 | `src/robot_helpers.py:98` | `make_contact_monitor.contacts_now` | `contact_geoms`: the live contacts' geoms and depths | names of unexpected contacts, counted per phase into the episode summary (`src/episode_runner.py:231`, `:318`) | L |
| 18 | `src/staging_source.py:753` | `make_staging_source.drive` (failed branch) | `base_pose`: true pose when the drive fails | `state["arrival_true"]`, report only | L |
| 19 | `:759` | `make_staging_source.drive` (arrived branch) | `base_pose`: true pose on arrival | `state["arrival_true"]`, report only | L |
| 20 | `:1086` | `make_staging_source.observe` | `base_pose`: true pose at the handoff | `M["handoff_true"]` into `base_pose_error_at_handoff_ORACLE_true` of the report | L |
| 21 | `:1097` | `make_staging_source.observe` | `geom_gap`: true clearance, base to bench, each drive tick | `M["min_clearance_true"]` into `..._ORACLE_true_mm` of the report | L |
| 22 | `src/task_beaker_hotplate.py:373` | `log_extras` | `beaker_free_qadr` (as row 9) | address for row 23 | L |
| 23 | `:374` | `log_extras` | `beaker_qpos`: true beaker position | three extra columns `beaker_x/y/z` of the episode CSV (read by experiments that plot the log; nothing in `src/` reads them) | L |
| 24 | `:377` | the task's `check_success` entry | `check_success`: the exact success check | `src/episode_runner.py:257` runs it every tick after the handoff; a success ends the episode and sets the outcome (the pipeline wraps it with "and the plan finished", `mpvi_pipeline.py:100-106`). It scores the episode; it does not change the robot's motion | S |

Checked for each: no value goes into the world model, a command, a controller or a planner except rows 6, 12, 13 (rows 6 and 13 only into a passive test sensor and filter; row 12 into the step verdict).

### 5b. The three that touch the start state or a step's verdict, in plain words

**`src/localizer_log.py:67` (row 6).** On its very first tick, the particle-filter logging monitor asks the simulator where the robot really is. It then tells the simulated odometry sensor "start here" and starts the particle filter with that exact true pose as its first guess (the module calls this the stage 4 stand-in, to be replaced by self-orientation in stage 5). This monitor is used by one script only, `experiments/localizer_staging_run.py`; no test and no pipeline run uses it (the pipeline's own localizer, `src/localizer_setup.py`, starts from a remembered start pose, not from the truth). In that script the staging drive runs on the simulator's true base pose (the script pins `base_pose_source` to `sim_truth_stand_in`) and the filter's estimate is only logged, so the robot's motion does not depend on this read. If the read were removed, the filter would have to start from some other pose (for example a remembered or self-oriented one): it would start with a real error, the logged accuracy numbers (parking error, honest-uncertainty share) would get worse and more honest, and the robot's motion would not change. Today those logged numbers flatter the filter, because it starts knowing the truth.

**`src/odometry_log.py:41` (row 13).** The same idea for the odometry sensor alone. On the first tick the odometry log monitor reads the true start pose and resets the sensor to it, so that the sensor's reported x, y and heading are in the world frame and can be compared with the truth column by column. The only caller is `experiments/odometry_staging_run.py` (drive on the true pose, the sensor is passive and commands nothing). If the read were removed, the sensor would start at its own zero pose, the comparison columns would be offset by the start pose (the log would need the start pose to be subtracted), and the robot's motion would not change.

**`src/mpvi_pipeline.py:83` (row 12).** This line builds the completion checker for the pipeline, and by default (`checker="oracle"`) this checker is the one that decides. At the end of every pick (M861: it reads the true beaker position and compares it with the gripper's pad) and every place (the exact success check of the beaker standing on the hotplate with the gripper open) the orchestrator asks it "is this step done?" (M860). A "yes" ends the step; a "no" is handed to the step's routine, which re-attempts the pick or place once and then gives up (or, for a module without a routine, keeps the step running until a later yes or the time limit, M436). So the truth value decides what the robot does next, which is the one exception to the no-peeking rule that is allowed ("success checks only"). It also stands beside the VLM's answer when `checker="vlm"` (the VLM then decides and the oracle is logged beside it) and is the "was it held?" verdict logged beside a drop. If the read were removed, with the oracle checker no step could be judged complete: steps would end only by the module's own error or by the time limit, so it would have to be replaced by the VLM checker (`src/mpvi_vlm.py`, which needs Gemini calls) or another checker that does not read the truth.

### 5c. The 12 carried-over approvals (literal names to constants, M869)

Method: for each of the 12 rows marked "carried over 2026-12-22" I took the old approval (the old tables `LABELS`, keyed by line number, in the last tree where the guard passed, `9455aaec^`), found the same code line and its enclosing function in that old tree (matching the new row's code with the constant replaced by its literal name), and read the M869 commit (`738ed2b6`) to see what changed on those lines.

| # | File (function) | What it reads | Old approval (line, label) | Same read, same place? |
|---|---|---|---|---|
| 1 | `src/elbow_clearance_log.py` (`make_elbow_clearance_monitor`) | `model.body(BENCH_BODY)` | `:32 model.body('bench')`, ORACLE | Yes: old line 32, same function, same code |
| 2 | same | `model.geom_bodyid` (same line) | `:32`, ORACLE | Yes |
| 3 | same | `model.geom_contype` (same line) | `:32`, ORACLE | Yes |
| 4 | same | `model.geom_conaffinity` (same line) | `:32`, ORACLE | Yes |
| 5 | `src/full_check.py` (`FullCheck._log_computed`) | `model.body(HOTPLATE_BODY)` | `:743 model.body('task_hotplate')`, ORACLE | Yes: old line 743, same function |
| 6 | `src/full_check.py` (`FullCheck._place_hotplate`) | `m.body(HOTPLATE_BODY)` | `:406 m.body('task_hotplate')`, NAME ONLY | Yes: old line 406, same function |
| 7 | `src/full_check.py` (`PathClearance.__init__`) | `m.body(BEAKER_BODY)` | `:102 m.body('task_beaker')`, NAME ONLY | Yes: old line 102, same function |
| 8 | `src/pour_scene.py` (`apply_pour_poses`) | `data.xpos` (same line as 9) | `:133 data.xpos`, SIMULATOR TOOLS | Yes |
| 9 | same | `model.body(HOTPLATE_BODY)` | `:133 model.body('task_hotplate')`, SIMULATOR TOOLS | Yes |
| 10 | `src/staging_source.py` (`make_staging_source`) | `model.body(BENCH_BODY)` | `:548 model.body('bench')`, ORACLE | Yes: old line 548, same function |
| 11 | same | `model.geom_bodyid` (same line) | `:548`, ORACLE | Yes |
| 12 | `src/task_beaker_hotplate.py` (`view_points`) | `data.body(BEAKER_BODY)` | `:245 data.body('task_beaker')`, SCRATCH | Yes: old line 245, same function |

Result: all 12 are the same read, in the same function, on the same code (the M869 diff changed only the literal into the constant on these lines), with the same count. Nothing to flag as a different read. Three small notes, not problems: (i) the old reasons quote line numbers of that time (for example `staging_source.py:980`, `full_check.py:292, sync at 355-361`), which are stale text now; the reasoning still holds (`bench_geoms` still feeds only `min_clearance` and `min_clearance_true`, both for the report: `staging_source.py:1095-1098`). (ii) `task_beaker_hotplate.view_points` still has its other reads (for example `data.body(HOTPLATE_BODY).xpos`) counted in that file's `KNOWN_OPEN` count of 10, not as carried-over rows. (iii) The scanner now sees these reads through the constants, which is what you asked for in Part 5; if you would rather these showed up as open, delete the rows containing "carried over 2026-12-22".

### 5d. The three scripts that read the deleted `data/closed_loop` recording

All three are analysis scripts for work of 2026-11-02 and 11-03 (the sag, held-mass and bounce investigations). Their other inputs are gone too (`data/diag/height_20261101` and `data/bounce_freeze_20261102` do not exist on this machine), so they cannot run, not only because of `data/closed_loop`.

| Script | What it is for | Last used (evidence) | Called by anything? |
|---|---|---|---|
| `experiments/bounce_freeze_metrics.py` | the metrics (rise, drop, swing, error against the planned path) of the "freeze" experiment, part 2 (decisions M225 to M228), from four runs' per-tick files and logs | created 2026-11-02 (commit 5ed1b28f), no later edit and no later report that runs it; the 2026-12-12 docs sweep lists it as a dead file ("the bounce branch was closed by the sag decisions") | No. Not in `run_tests.sh`, no import, no script calls it. Mentioned only in reports. |
| `experiments/bounce_ramp_metrics.py` | the bounce metrics of the three held-mass ramp runs (M215 to M223) | created 2026-11-02 (commit 2eb2cdb3); used for `docs/reports/20261102_1628_bounce_ramp_run.md` and `bounce_analysis_20261103.md`; listed as dead by the 2026-12-12 docs sweep | No. Mentioned only in reports. |
| `experiments/sag_feedforward_check.py` | read-only check of the sag-on run around the first held tick: trim, feedforward equivalent, settling (M225) | created 2026-11-02 (70f5e37c); path edit 2026-12-10 (bd042216, NAV-12); last **run** 2026-11-24 (reports `20261124_0415_staged_rebuild_stage2.md` and `20261124_1320_staged_rebuild_stage2_rerun.md`: "exit 0", read from `data/diag` and `data/closed_loop`, which existed then); listed as dead by the 2026-12-12 docs sweep | No. Not in `run_tests.sh`; reports mention it. |

## 6. Not built, decisions, noticed

**Not built:** nothing named in this task was left unbuilt. Not done by design: no full suite, no baseline byte-comparison.
**Needs a decision (David):**
1. The 24 reads: approve (add to the guard's tables), add the 7 modules to `KNOWN_OPEN` and raise the two counts, or route them through the sensors. My reading: the 20 L rows are pure logs and could be approved as ORACLE; rows 12 and 24 are the allowed success-check exception; rows 6 and 13 (the start pose of a passive test sensor and filter) are the ones to decide.
2. Whether the localizer monitor's start from the truth (row 6) should be replaced by the remembered start, since it flatters the logged accuracy.
3. Amend M539 (it says the maps are deliberately kept built by older code; they were rebuilt on 2026-12-22).
4. Whether to delete the three dead `data/closed_loop` scripts (they cannot run).
5. Carried-over approvals (section 5c): keep or drop.
6. `nav_pipeline_follow_test` median is still PROVISIONAL (one run).
**Noticed, not changed:** the M436 branch in the event path of `mod_step` is unreachable (`decides` is always False there); `assets/private` stays an untracked symlink in this worktree (never staged).

## 7. Tests run at the end (each alone, through `run_capped.sh`, real exit codes from each log's `=== exit` line)

| Test | Result | Wall time | Peak RSS | Log (in `data/logs/mtf2/`) |
|---|---|---|---|---|
| `vlm_checker_test` | exit 0, **48/48** | 2 s | 0.2 GB | `vlm_checker_test_final.log` |
| `orchestrator_retry_test` | exit 0, **13/13** | 2 s | 0.2 GB | `orchestrator_retry_test_final.log` |
| `mpvi_pipeline_test` | exit 0, **14/14** (second run: 00:27 to 00:39) | 11 min 31 s | 4.45 GB | `mpvi_pipeline_test.log` |
| `full_check_test` | exit 0, **32/32**, "24 reach maps" | 1 min 43 s | 4.73 GB | `full_check_test.log` |
| `four_doors_guard_test` | exit 1, as expected: 2 checks red, only on the 24 reads of section 5a (17 reads in 7 unlisted modules; `staging_source` listed 12 found 16; `task_beaker_hotplate` listed 10 found 13) | 5 s | small | `four_doors_guard_test_final.log` |
| `reach_map_restamp --check` (Part 3) | exit 0, 24 maps current | 8 s | 2.3 GB | `reach_map_restamp.log` |

Notes. (1) The first `mpvi_pipeline_test` run was killed at about 00:03 when the tmux server on this machine died (no test failure: the log stops mid-run; kept as `mpvi_pipeline_test_killed_0003.log`); the test was started again detached with `setsid` and passed. (2) `vlm_checker_test`, `orchestrator_retry_test` and `four_doors_guard_test` load no simulator; they were run through `run_capped.sh` with `SIM_OLD_JOB_GB=0` (section 2). The two simulator tests ran one at a time behind `/tmp/overnight_sim.lock`. (3) No full suite and no baseline byte-comparison were run.
