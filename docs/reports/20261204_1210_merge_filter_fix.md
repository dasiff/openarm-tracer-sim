# Merge of main, sleep-mask filter fix, backup world model base pose, targeted tests (task aa62 follow-up)

Written for: David. Branch `cheating-audit-build`, worktree `/home/vboxuser/projects/cheating-audit`. **Nothing pushed, nothing merged into main.**

## Summary

- **Merge.** main at d6c3919 merged into the branch as `e16d2e1`. One real conflict, in `docs/mpvi_decisions.md`; both sides' rows kept. No TODO four-doors hunks. `write_record` is defined in `src/stance_sampling.py` and imported in `src/stance_select.py` (inside `apply_stance_selection`, line 430); the merge carries it.
- **Filter fix.** The sleep timers' pair mask is now rebuilt when the world's `exempt_arms` changes (`src/safety_filter/tick.py:120`, `:605`), and rebuilt whenever its length differs from the pair table (`:143`). Commit `8eed66b`, with regression test `experiments/safety_filter_sleep_mask_test.py` (5/5).
- **Backup world model.** The fallback world model now gets the robot base pose from `BaseTruthSource` (`src/safety_filter_plugin.py:318`, `:320`). Commit `5fcbe09`. The smoke test now reaches the filter and exits 0; `safety_filter_plugin_smoke.py` was not changed.
- **Targeted tests.** All pass. The pipeline and forced-pick runs have 0 FILTER_ERROR ticks (earlier baselines: 1 and 2).
- **Main has moved on since d6c3919.** Two commits (`586a2e8`, `413a752`) are not in the branch. They were not part of the merge the task asked for. See "Not done".

---

## 1. Merge of main

- main head at the start of the task: **d6c3919** (the head the task named). main now: **413a752** (2 commits past d6c3919; see "Not done").
- Merge commit: **e16d2e1** "Merge main (d6c3919) into cheating-audit-build". Brings main's layouts30 work, `experiments/run_capped.sh`, `src/full_check.py`, `src/task_config.py`, and the `write_record` import fix (`c330531`).
- **Conflicts:** one file, `docs/mpvi_decisions.md`. Resolution: the branch's rows M410 to M418 kept, then main's M400 to M402 appended. No code conflicts.
- **TODO four-doors:** none. No hunk needed a reroute comment (`grep -rn "TODO four-doors" src experiments docs` finds nothing).
- **KNOWN_OPEN additions:** 0. The merge's new `src/` code has no simulator reads (four-doors guard result below).
- **write_record check:** defined in `src/stance_sampling.py`, imported in `src/stance_select.py:430`, called at `src/stance_select.py:586` (the clear-path stop).

## 2. Sleep-mask filter fix

### Cause (1022/1024 and 1051/1053)

A world object's `exempt_arms` changes at the first manipulation move (M384: the hand's own target object is exempt). That changes the pair table (the exempt hand's pairs with the object are not checked). The sleep timers' pair mask, built for the earlier table, was still reused, because the reset check compared only object ids. The two arrays then have different lengths.

### Fix (`src/safety_filter/tick.py`, commit `8eed66b`)

- `tick.py:120` `world_object_key(o)`: the fields that decide the pair table: id, shape, never_touch, allowed_contact, work_surface, and the sorted `exempt_arms`.
- `tick.py:605` in `_awake_mask`: the reset check compares `world_object_key` for every object (was: `a.id == b.id`).
- `tick.py:143` in `_Tick.__init__`: if the carried mask's length differs from the table's length, the mask is dropped and rebuilt.
- The table cache key (`tick.py:84`) is unchanged, so the cache behaves exactly as before. No filter decision changed.

### Regression test (`experiments/safety_filter_sleep_mask_test.py`, commit `8eed66b`)

No physics and no episode: the robot-only model and the resolver fixtures. A held box at the left hand runs 6 ticks without the exemption, 6 with it (left arm), 6 without again.

- a: the exemption changes the table length (328 without, 326 with). PASS
- b: no exception in any tick. PASS
- c: the sleep mask has the table's length on every tick. PASS
- d: the sleep mask was in use in some ticks (9 of 12 `_Tick` constructions). PASS
- e: the table returns to its first length when the exemption is removed (328). PASS

Result on the fixed tree: **5/5**. On the pre-fix copy the same scenario raised `ValueError` (326,)(328,)(326,).

Note: the test's "all 18 ticks" detail text is a hard-coded label; the probe constructed `_Tick` 12 times across 18 steps. Checks c and d are unaffected. The label is not fixed (listed under "Not done").

### 1051/1053 variant

`data/logs/transit_episode_20261202_193533.log` line 149: `ValueError: operands could not be broadcast together with shapes (1051,) (1053,) (1051,)`. It comes right after line 148, `OVER (move) at t=49.83 s`: the same trigger (first move starts, target exemption changes), and the table differs by two pairs, as in the reproduced case. **Reading: same cause.** Not reproduced at that size, so this is a reading from the log, not a test.

## 3. Backup world model base pose

- `src/safety_filter_plugin.py:318` imports `BaseTruthSource`; `:320` builds `WorldModel([BaseTruthSource(model, data)])` (was `WorldModel([])`). The fallback world model now gets the base pose on every refresh, the same way the full world does. Stand-in until the localizer.
- The `KeyError` in the smoke test (`src/world_model.py:233`, the base pose missing) is gone. `experiments/safety_filter_plugin_smoke.py` is unchanged.
- Commit `5fcbe09`.

## 4. Test results

Simulation runs were one at a time, behind another session's `geom_check2` job (PID 97069, capped at 4 GB), each under `experiments/run_capped.sh` (CAP_GB=5; plugin test CAP_GB=2). FILTER_ERROR counts come from the filter's own recording, `data/safety_filter/plugin_runs/<run>.npz` (the `reason` array), not from log text.

| Test | Result | Changed from before this task? |
|---|---|---|
| `four_doors_guard_test` | PASS, 467 reads, all listed; 0 additions | No (file unchanged; 467 as before) |
| `safety_filter_sleep_mask_test` (new) | 5/5 PASS (pre-fix: ValueError) | Yes, new test |
| `safety_filter_plugin_smoke` | exit 0, 474 ticks, no FILTER_ERROR | Yes: was failing (KeyError), now passes |
| `safety_filter_plugin_test` | ALL PASS, 20 checks, 0.3 s, no MuJoCo | No |
| `mpvi_pipeline_test` | 14/14 PASS, exit 0; FILTER_ERROR ticks **0** (5358 ticks; 10 HOLD ticks, all SHAPE_RECHECK, not errors) | Yes: earlier baseline 1 error tick at 47 to 51 s |
| `forced_failed_pick_test` | 6/6 PASS, exit 0; outcome TIMEOUT, steps done/failed/failed, both failures "gave up", place ran with an empty hand; FILTER_ERROR ticks **0** (3912 ticks) | Yes in the count: earlier 2 error ticks at 49.6 s. Outcome unchanged |
| `path_in_test` | ALL PASS (5 checks), exit 0 | No |
| Stance run, seed 811929025 | exit 0: sampler kept 10,000 stances (29,704 attempts); 50 candidates passed the body gate; candidate 1 full check PASS (score 3.439); "stance selection: OK, task built" | n/a (no earlier run of this seed to compare). Its outputs were deleted at David's request (see section 5) |

Details of the two `mpvi`/forced runs: the pipeline run's filter recording is `data/safety_filter/plugin_runs/run_20261204_040931.npz`, the forced run's is `run_20261204_041903.npz`. The episode logs are `data/logs/aa62/mpvi_pipeline_20261204_040112.log` and `data/logs/aa62/forced_pick_20261204_040112.log`.

## 5. Stance run: removed

The pasted task asked for one stance run with seed 811929025, and the first attempt failed on a bug in my scratch driver (a wrong run-folder path), not in the stance code. The rerun completed (exit 0, result above). Because this branch is not to touch stance, David asked for the outputs to be deleted. Deleted: `data/logs/aa62/stance811_20261204_040055/` (three JSON files), `data/logs/aa62/stance811_20261204_040112.log`, `data/logs/aa62/stance811_rerun_20261204_041727.log`, and `data/logs/sampler_records/sampler_mpvi_pipeline_811929025_20261204_043152_952999.json`. Older sampler records with seed 811929025 from earlier sessions were left alone. No stance source file was changed.

## 6. Commits

- `e16d2e1` Merge main (d6c3919) into cheating-audit-build
- `8eed66b` Safety filter: the sleep timers' pair mask follows the pair table (fixes the 1022/1024 ValueError), with `experiments/safety_filter_sleep_mask_test.py`
- `5fcbe09` Safety filter plug-in: the fallback world model gets the robot base pose
- `78ae84c`, `b953877` progress log entries
- suite line for the new test in `experiments/run_tests.sh` (separate commit, see below)
- this report (separate commit)

No Co-Authored-By lines. No push.

## 7. Not done / needs a decision

1. **main has moved.** Two commits past d6c3919 are not in this branch: `586a2e8` (diagnosis of the 30-layout batch) and `413a752` (design plan section 17, stance selection with an approximate world model, marked DECIDED 2026-12-03, NOT BUILT). The task asked for d6c3919, so these were not merged. Needs a decision: merge them too, or leave them for the stance branch.
2. **1051/1053:** not reproduced (see section 2).
3. **10 SHAPE_RECHECK holds** in the pipeline run (`run_20261204_040931.npz`). They are not FILTER_ERROR and were not investigated.
4. **The sleep-mask test's "all 18 ticks" detail text** is hard-coded. Cosmetic; not changed.
5. **CLAUDE.md** still says "One MuJoCo process at a time" (checked in). David's instruction replaces that with "up to two, each within its cap". My user memory file is updated; the repo file is not edited, because it is checked in. Needs your OK.
6. **Stance:** the run is done and its outputs are removed. Whether a stance run belongs in this branch at all is David's call.
7. Not pushed, not merged into main.
