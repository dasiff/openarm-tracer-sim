# Night run step 1e: pick gap log (M930) and stance search source switch (M931, M932)

Branch step1-e-gaplog-stancesource, worktree /home/vboxuser/projects/ot-night-1e, from main cdb2caa0. Not pushed, not merged.

## Commits

- 84a91717 WIP: progress: task plan (progress log only)
- 3c747582 Pick gap log, row M930 (job 1; amended twice: the guard's line keys and the M930 row format)
- 32180387 Stance search source switch, rows M931 and M932 (job 2)
- this report commit

## Job 1: pick gap log (M930, logging only)

- src/perception/log.py: `pick_gap_row(t_s, obj, est, true, source)` builds one row (13 cells: t_s, object, est_x..z, true_x..z, gap_m, gap_dx..dz, source); gap_m is the 3-D distance, gap_dx..dz are estimate minus truth. `make_pick_gap_log(path, get_records)` writes pick_gap_log.csv, one row per pick plan, in plan order.
- src/mpvi_modules.py: `plan_pick` appends a row to the module state (`pick_gaps`) only when `perception_source.setting() == PERCEPTION`. The pick still aims at the sim's true beaker (M861 unchanged). For a non-beaker object the truth cells are blank (none occurs in this task).
- experiments/pipeline_pick_place_run.py: adds the "pick gap log" passive source when the switch is ON. With the switch OFF no file is written and the pick path does no extra work.
- experiments/pick_gap_log_test.py: pure, 15 checks, exit 0 (RESULT PASS).
- experiments/four_doors_guard_test.py: the pinned line keys of mpvi_modules (232 to 242 became 234 to 244) moved with the two new import lines.
- Targeted tests, before (git archive of cdb2caa0) and after (worktree): perception_switch_test, perception_no_peek_test, perception_shared_source_test, grounding_test, all exit 0, outputs identical apart from timing and memory lines.

## Job 2: stance search source switch (M931, M932)

- src/task_config.py: `STANCE_SEARCH_CFG = {"source": "oracle"}` (default oracle = today's behaviour).
- src/stance_select.py: `stance_search_source()` (ValueError on a bad value), `missing_for_search(world)` (beaker first, then hotplate), and apply_stance_selection builds the trial world and the search world per the value. The oracle branch keeps the original trial-world line verbatim (perception_switch_test pins its text).
- Report note (rep["notes"][0]): "stance search source: ORACLE (simulator truth, labelled stand-in)" or "stance search source: world model". This note now appears in the report in both modes; no other report content changed.
- With "world_model" and the switch ON, a missing beaker or hotplate gives out["stop"] = "object not in the knowledge base: <name> (the survey must run first)", ok False.
- experiments/stance_source_switch_test.py: RESULT PASS, 24 checks, exit 0 (log data/logs/stance_source_switch_test_20261220_033546.log). Checks: config default and refusal; missing_for_search; switch OFF gives equal trial and search worlds (13 entries each, identical fields, beaker and hotplate poses equal); report note and plan stop in both modes; switch ON world_model: precondition (beaker missing at the first refresh) then the knowledge-base stop with the note; switch ON oracle: no beaker stop.
- experiments/four_doors_guard_test.py: the make_sim_world_model count for src/stance_select.py is 3 (was 1 in the table; the new count is the world_model branch plus the second trial-world call).

## Test results

- experiments/pick_gap_log_test.py: RESULT PASS (15 checks), exit 0.
- experiments/stance_source_switch_test.py: RESULT PASS (24 checks), exit 0.
- Targeted, after the final code (summary data/logs/targeted_after3_20261220_033543.txt): perception_switch_test exit 0 (40 checks), perception_no_peek_test exit 0 (13), perception_shared_source_test exit 0 (21), grounding_test exit 0 (65). Baseline outputs from cdb2caa0 (scratch copy) equal these apart from timing lines.
- experiments/four_doors_guard_test.py: exit 1 on cdb2caa0 and after my changes. The failures are the same as on cdb2caa0 (control_loop.py: 6 unlisted reads and the known-open counts; mink_arm.py; a stand-in line that moved 212 to 214; mpvi_modules data.xpos moved 578 to 583). My changes added no new failure.
- Not run: the full stance search, any pipeline run with --perception, the full test suite.

## Not exercised

- The pick gap log's ON path (plan_pick recording and the passive source) was not run end to end. A pipeline run calls the stance search, which the brief excluded. The row builder and the writer are unit-tested; the call site is one append.
- The world_model path with the switch OFF was checked at the world level only (entries and poses), not by a full stance search.
- With the switch ON the search's world is built with one refresh; the beaker is absent there (test check 5), so the world_model path currently always stops until a survey exists.

## Needs a decision (David)

1. M930: whether the pick gap log should exist at all, and whether the source column (always "perception" in the file, since the file exists only with the switch ON) is wanted.
2. M931: whether STANCE_SEARCH_CFG "oracle" stays the default, and whether the new note line in the report is acceptable.
3. M932: whether the search should stop when the beaker is missing at its start (the current rule) or wait for a survey.
4. Still reading truth in the stance area, not changed here: StanceContext and make_context (src/stance_select.py, the experiment path, not used by apply_stance_selection) and FullCheck._scene_world (used only when a check gets no world; apply_stance_selection passes its world).

## Environment notes

- The worktree's deps/ submodule directories were empty (git worktrees do not init submodules). I linked each file of deps/AgileX_Tracer, deps/OpenArm-Combined and deps/openarm_mujoco from the main repo. This is untracked; git status is clean.
- My simulation runs waited on the shared /tmp/overnight_sim.lock while other overnight jobs held it.
