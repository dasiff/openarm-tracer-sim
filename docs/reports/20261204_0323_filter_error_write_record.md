# Filter ValueError and write_record: diagnosis, and housekeeping (task aa62 follow-up)

Written for: David. Branch `cheating-audit-build`, worktree `/home/vboxuser/projects/cheating-audit`. Nothing pushed, nothing merged, **nothing fixed in Part 1** (diagnosis only, as asked).

## Summary

- **Filter error.** `ValueError: operands could not be broadcast together with shapes (1022,) (1024,) (1022,)` is raised at `src/safety_filter/tick.py:240` (`near &= self._awake`). `near` is the pair mask of the tick's pair table (1022 pairs); `self._awake` is the sleep timers' pair mask (1024 pairs), built against an older table. The two tables differ because the tick's table key includes the world objects' `exempt_arms`, which M384 changed when the manipulation's first move starts; the sleep reset only compares object ids, so it does not notice. The plugin catches the error, returns HOLD (`FILTER_ERROR`) for that tick and resumes normal filtering. Measured: **one or two ticks per run** at the start of the first move. It started with `aabe09a` (2026-12-02, M384). Main (`403daab` and `d6c3919`) has the same code path.
- **write_record.** `src/stance_select.py:585` calls `write_record` with no import, in every commit from `d652e79` (2026-12-01) to this branch's HEAD. The name exists only in `src/stance_sampling.py` (since `9422fb9`, 2026-11-10). Main fixed it in `c330531` (2026-12-03, local import). Layout 26's first attempt on the layouts30 batch crashed on that line (status error). Only layout 26 reached the line.
- **Housekeeping (Part 2)**: all four done. The 16 WIP-era commits are squashed into six part commits plus two housekeeping commits; the tree is byte-identical to the pre-squash tree (verified by tree hash).
- **One new finding, not in the task:** `experiments/safety_filter_plugin_smoke.py` fails before the filter runs (`KeyError` at `src/world_model.py:233`), caused by my P1 change. Not fixed.

---

## 1A. Filter error

### Exact place and operands

- Raised at `src/safety_filter/tick.py:240`, in `discover()`: `near &= self._awake`, after `near = (ta.box_separation(tab, ...) <= tab.act) & ~self._in` (line 238).
- Traceback (captured with a traceback wrapper around `Resolver.step`, not a repo change): `resolver.py:93 begin` → `tick.py:240 discover`.
- Operands (numpy's message lists the in-place output too): `near` (1022,), `self._awake` (1024,), output `near` (1022,).

### Cause

1. `_Tick.__init__` builds the tick's pair table from the held shapes and the world signature (`tick.py:98`, `st.table`). The world signature (`tick.py:84`) includes each object's `exempt_arms`.
2. The plugin sets `exempt_arms` on the world object that is the hand's target: `src/safety_filter_plugin.py:368-369`, from `target_objects`, which the manipulation sets (`src/mpvi_modules.py:493`, passed by `src/control_loop.py:266`).
3. `touch.py:85-86` makes a target-part pair `Exempt` when the object's `exempt_arms` lists the arm. `Exempt` pairs are skipped when the table is built (`tick_arrays.py`), so the table shrinks. In the logs the difference is 2 pairs.
4. The sleep timers keep their table and mask between ticks (`tick.py:596-598`). Their reset condition is `same_ids` (ids only), the held signature, the settings and the pose. It does **not** compare `exempt_arms`, nor the table size. So the stale 1024-pair mask is used with the new 1022-pair table at `tick.py:240`.

The trigger is the first manipulation move (`OVER`), where the target exemption first changes the table. In the logs the first error is always at the start of the first move (t ≈ 47.5 to 67 s).

### What the filter does after the error

- `safety_filter_plugin.py:94-101`: the plugin catches the exception. With braking on, it prints one line (the first error, then every 150th), sets `filtered = self.last_sent.copy()` and `status = HOLD (hold_reason FILTER_ERROR)`. Then the braking layer runs with `hold=True` (line 112).
- It does **not** switch itself off. For that tick the command is the last one sent, and the braking layer treats it as a hold.
- Next tick: normal. Evidence: the reproduction recording has 5829 ticks, 1 `FILTER_ERROR` tick (t = 49.75 s), status counts PASS 5288, KONG_PUSH 540, HOLD 1.
- Affected runs have 1 or 2 `FILTER_ERROR` ticks (below). The error prints once because the print is rate-limited; the recording's `reason` column gives the true count.

### When it started

- Mechanism code: sleep timers `9ec7846` (2026-11-15) and `ed2b8c9` (2026-11-16); the id-only reset `81e0392` (2026-11-15). These were present for weeks without the error, because the table did not change while a target was set.
- Trigger: `aabe09a` (2026-12-02, task 4d5f item 1, M384) put `exempt_arms` into the table key and the `Exempt` rule.
- First logged occurrence: `data/logs/t4d5f2_d_forced_20261202_1829.log` (2026-12-02 18:29 run).
- A second variant, `(1051,) (1053,)`, appears in three `transit_episode_*` logs (from 2026-12-02 19:35). I did not trace it; it is probably the same kind of mismatch.

### Does main 403daab have it?

Yes, by reading (`git show`, nothing run in the main folder). In `403daab` and in `d6c3919` (main's head): `tick.py` has `near &= self._awake` (line 240), the `exempt_arms` key (line 84) and the id-only `same_ids` (line 596); `safety_filter_plugin.py` replaces objects with `exempt_arms` the same way. I did not run it on main.

### Reproduction

- Run 1 (`safety_filter_plugin_smoke.py`, with the traceback wrapper): **failed earlier**, before the filter. The test builds a world without `task_beaker`; the plugin falls back to `WorldModel([])` (`safety_filter_plugin.py:320`), and `inputs_fn` calls `base_pose()` (line 342), which raises `KeyError` (`world_model.py:233`). The smoke test never reached the filter, so it does not reproduce the 1022/1024 error. Log: `data/logs/aa62/filter_repro_smoke_20261204_031017.log`.
- Run 2 (`mpvi_pipeline_test.py`, with the wrapper; the shortest real test that shows the error, about 8 min): the error at 49.75 s, traceback as above, `14/14 checks passed`, exit 0. Log: `data/logs/aa62/filter_repro_mpvi_20261204_031052.log`. Output `data/logs/aa62/repro_run`.

### Affected tests

"Pass reliable?" means: the pass does not depend on the one or two held ticks. The held ticks are at the start of the first move, so outcome checks are not affected. A check that tests filter behaviour in that window would not be reliable.

| test (log) | FILTER_ERROR ticks (first t) | result | pass reliable? |
|---|---|---|---|
| mpvi_pipeline_test, this session (`filter_repro_mpvi_20261204_031052`) | 1 (49.75 s) | 14/14 | yes |
| mpvi_pipeline_test, measurement run (`measure_pipeline_20261203_192144`) | 1 (47.55 s) | SUCCESS, time measured | yes for the outcome; the measured durations include one held tick (M413 caveat) |
| mpvi_pipeline_test, final (`final_mpvi_pipeline_test_20261203_201526`) | 1 (51.57 s) | 14/14 | yes |
| forced_failed_pick_test (`forced_pick_20261203_192948`) | 2 (49.6 s) | 6/6 | yes, with a caveat: the forced beaker move happens in the same tick window, so the failure path it tests includes the filter's HOLD |
| mpvi_text_test, default mode (`final_mpvi_text_test_20261203_202602`) | 1 (50.76 s) | invalid run (live calls, 503) | not applicable |
| mpvi_text_test, cache_only (`replay_text_20261203_210450`) | 1 (50.76 s) | 7/12 (fails for cache and VLM reasons) | not applicable (a failing run) |
| suite 20261203_0222: nav_pipeline_follow_test | 1 (67.32 s) | 14/14 | yes |
| suite 20261203_0222: stance_select_pipeline_test | 2 (49.67 s) | 7/7 | yes |
| suite 20261203_0222: stance_select_moved_test | 1 (50.03 s) | 9/9 | yes |
| suite 20261203_0222: mpvi_pipeline_test | 1 (48.65 s) | 14/14 | yes |
| suite 20261203_0222: mpvi_text_test | 1 (50.76 s) | 7/13 (cache and VLM) | not applicable |
| layouts30 default episode (other session, `layouts30/default_episode_20261203_205600`) | 2 (49.19 s) | SUCCESS (that session's run) | yes for the outcome; flagged to that session |
| suite 20261202_1936_resume_b (4 pipeline tests) | 1–2 each | 14/14, 7/7, 9/9, 14/14 | yes for the outcome (not re-checked from the recordings) |

The earlier `t4d5f*` logs (other task) have one or two errors each; their results are not re-checked here.

---

## 1B. write_record

### History (`git log -S`)

| commit | date | what |
|---|---|---|
| `9422fb9` | 2026-11-10 | `write_record` defined in `src/stance_sampling.py` (not in `stance_select.py`) |
| `d652e79` | 2026-12-01 | M370: `src/stance_select.py` gets the bare call `write_record(rec, Path(rec["record_path"]))` at the no-clear-path stop (line 585 on this branch). No import in `stance_select.py`. |
| `c330531` | 2026-12-03 | **on main only**: local import added inside `apply_stance_selection` |

### Whether main has it

- `3118d62` (branch base), `403daab` and this branch's HEAD: bare call, no import, so the name is undefined there (grep: `import write_record` count 0).
- `d6c3919` (main's head): the import is present (`c330531` is an ancestor of `d6c3919`, not of `403daab`).

### What the layouts30 run did at that line

- Layout 26, first attempt at code `555cebd` (started 2026-12-03 22:27:50): `status: error`, `outcome: null` (`/home/vboxuser/runs/layouts30/layout_26/runner_main_error_run1.json`). Traceback: `NameError: name 'write_record' is not defined` at the call on the no-clear-path stop (`run_episode_main_20261203_222619.log`).
- **Rejection record:** the crashed attempt's sampler record was already on disk from the generator (`data/logs/sampler_records/sampler_mpvi_pipeline_1812557023_20261203_222750_234416.json`). It has the earlier stop text (`the body-check gate failed 500 times`), `record_path: null`. The `NameError` skipped the update that would have written the clear-path stop and the record path.
- Rerun at `c330531` (22:51): `outcome: no_stance`, `stop: no stance with a clear path in`; record `sampler_mpvi_pipeline_922199715_20261203_225311_577745.json` has the stop and `record_path` set.
- So the batch **did reach the line and crashed**; the record was not skipped entirely, but its stop reason was wrong. Only layout 26 reached this line (the batch report counts one layout with the clear-path message; `grep NameError` in the runs folder finds only layout 26).
- Main's batch report (`docs/reports/20261203_2302_layouts30_batch.md`, read via `git show`) records the same.

---

## 2. Housekeeping (decided by David, Dec 3)

1. **Per-tick success judge stays, labelled as an oracle.** Comment added at `src/episode_runner.py` (before the `check_success` call) and `src/task_beaker_hotplate.py` (above `check_success`): "ORACLE: test harness ends the episode early on success; the robot decides nothing from it". Behaviour unchanged. The guard test's reasons for the two modules name the ORACLE label; the counts are unchanged (467 reads, 51 modules), guard PASS.
2. **mpvi_text_test shelved.** `experiments/mpvi_text_test.py` prints `SKIPPED: SHELVED Dec 3: Gemini free plan too unreliable; revisit with a paid plan or local model` and exits 0 before its imports. Removed from `experiments/run_tests.sh`. The file stays. Note added to `docs/design_plan.md` (D4 item 8, the LLM plans and tests item). Verified: prints the message, exit 0, `bash -n` on the suite script OK.
3. **manip_time_limit_s = 48.0 kept (PROVISIONAL).** The config comment in `src/task_config.py` and the M413 row in `docs/mpvi_decisions.md` now say: "Re-set from the pick/place durations of the 30-layout run (David, Dec 3: keep 48.0 s until then)."
4. **Squash.** Done with `git reset --soft 3118d62`, then an unstage, then one commit per part, file by file (no interactive rebase). Old commit content is unchanged; the final tree hash is `5951234c80850da6cc38d655c86b97b43bbfdbf4` before and after. Commit messages have no Co-Authored-By line.

### Old -> new commit hashes

| old commit | subject (short) | new commit |
|---|---|---|
| d02a65f | progress log: plan | 242c6a6 (P7 docs) |
| ddb64f5 | WIP: P5 loose furniture | c4c48f9 (P5) |
| d99ebe3 | WIP: P1 four doors | e0f4e3b (P1) |
| dd09edc | WIP: P3 oracle, P4 orchestrator, P2 fingers | 6739fa7 (P2-P4) |
| 22dc12d | P6 guard test | 849d847 (P6) |
| ed26793 | WIP: P4 failure log, forced test | 6739fa7 (P2-P4) |
| 33502f3 | WIP: P7 decisions, design plan | 242c6a6 (P7 docs) |
| 17f1ed3 | WIP: P3 checker label | 6739fa7 (P2-P4) |
| d427837 | progress log: state | 242c6a6 (P7 docs) |
| 629b393 | WIP: live_held_weight from sensors | e0f4e3b (P1) |
| b6eb572 | WIP: stop_plan restore + scene_now refresh | split by file: scene_now and staging to e0f4e3b (P1); orchestrator stop_plan to 6739fa7 (P2-P4) |
| 37aa957 | WIP: scratch kinematics sense_kin | e0f4e3b (P1) |
| 863790d | WIP: advance_past restore | 6739fa7 (P2-P4) |
| 55fe7a7 | time limit 48.0 (M413) | 6739fa7 (P2-P4) |
| f8509f9 | guard counts | 849d847 (P6) |
| 7ce8c32 | report for task aa62 | 242c6a6 (P7 docs; `docs/reports/20261203_2120_aa62_four_doors.md` unchanged) |
| (uncommitted) | judge labels; guard reasons | 6739fa7 (judge labels in `episode_runner.py`, `task_beaker_hotplate.py`); 849d847 (guard reasons) |
| (uncommitted) | shelve mpvi_text_test | 503a13d |
| (uncommitted) | M413 config note | 6739fa7 (`task_config.py`); decisions row in 242c6a6 |
| (uncommitted) | shelve note in design plan | 242c6a6 |

Notes on the grouping: the split is by file, not by hunk. Some old commits mixed parts (`b6eb572` is the one case that was split, by file). A few intermediate commits may not import cleanly on their own; the final commit is the verified one (guard PASS).

### Branch log after the squash (one line per commit, base `3118d62`)

```
242c6a6 P7 docs: design plan (...), decisions rows M410 to M418 with the M413 re-set note; progress log; the task aa62 report
503a13d Shelve experiments/mpvi_text_test.py (David, Dec 3)
849d847 P6 four-doors guard test ...
6739fa7 P2 to P4: completion by the ORACLE door ...
e0f4e3b P1 four doors: sensors and world-model reads ...
c4c48f9 P5 loose furniture out of the lab and localization maps ...
```

(The report commit for this file and the progress entry come after these.)

---

## 3. Guard test

PASS on the final tree: 467 reads in 51 modules outside the doors, all listed in `KNOWN_OPEN`; known-open counts match the code. Output: `/tmp/claude-1000/s/409226456941/scratchpad/aa62_guard_final.txt`.

## 4. Tests run in this task (the allowed set)

| test | result |
|---|---|
| `four_doors_guard_test.py` | PASS (before and after the squash) |
| `safety_filter_plugin_smoke.py` (wrapper, Part 1A run 1) | failed early: `KeyError` in `inputs_fn` (P1 regression, below). Not counted as a repro. |
| `mpvi_pipeline_test.py` (wrapper, Part 1A run 2) | 14/14, exit 0; the filter error reproduced (1 tick) |

No other test was run. No full suite. The run count is at its limit (two).

## 5. Not done, and a regression found

- **Not fixed (Part 1 is diagnosis only):** the filter error (sleep mask does not match the table after an exemption change). Proposed fix for a later step: compare the mask length with the table in `_awake_mask` (or include `exempt_arms` in its reset check) so the mask is rebuilt when the table changes. Needs your OK because it touches the safety filter.
- **Not fixed:** `write_record` on this branch. Main has the fix (`c330531`). The branch needs main merged or the one-line import cherry-picked.
- **Regression from my P1 work (new finding):** `experiments/safety_filter_plugin_smoke.py` fails with `KeyError: the world model has no robot base pose yet` (`src/world_model.py:233`, from `inputs_fn` at `src/safety_filter_plugin.py:342`) when the scene has no `task_beaker`: the fallback `WorldModel([])` (`safety_filter_plugin.py:320`) never gets a base pose. Before P1 the base came from `data.qpos` (`3118d62:src/safety_filter_plugin.py:341`). The pipeline is not affected (its world is built from the sim). `safety_filter_plugin_test.py` (in the suite) was not run here, so I do not know whether it hits the fallback.
- **Not traced:** the `(1051,) (1053,)` variant of the error (three `transit_episode_*` logs).
- **Not checked on main by running:** the filter error on main (read only).

## 6. Decisions needed

1. OK to fix the sleep-mask mismatch in `src/safety_filter/tick.py` (a small guard on the mask length, plus the exemption in the reset check)? It changes the safety filter's code path, so I did not do it.
2. Fix the P1 fallback (`WorldModel([])` without a base pose) in `safety_filter_plugin.py`, or give the smoke test a scene with `task_beaker`?
3. Merge `main` into `cheating-audit-build` to take `c330531`, or cherry-pick it? Main has moved to `d6c3919` (another session's layouts30 work).
4. Accept the one or two held ticks in the affected passes as they are, or re-run the pipeline tests after the fix?
