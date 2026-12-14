# Exact check: early stop at the first failed part, computed part order (Dec 14 run, item 1a)

Branch p1a-exact-check (worktree ot-p1a, from main). Decided by David (Dec 14): (1) a normal exact check stops at its first failed part; an analysis mode runs every part; (2) the part order is ascending median cost / failure rate, computed by code from the profile records (not typed by hand). Rows M640 to M643 (docs/mpvi_decisions.md). Design plan 3.4, status line after the M398 status (2026-12-14).

Status: BUILT and proved on the records and on 5 live stances. ONE RESULT NEEDS DAVID: the order as decided is measured SLOWER than today's order on these records (see "The order: a decision is needed"). Not pushed.

## What changed (files)

| file | change |
|---|---|
| src/check_order.py (new) | part statistics from profile records; compute_order (failing parts by median_s / fail_rate ascending, never-failed parts last by cost, PROVISIONAL); validate_order (permutation, ik before place); write_order (temp file, then rename); load_part_order (computed file, else the GROUPS fallback, and the run says which). |
| experiments/exact_check_order_regen.py (new) | reads the profile records (experiments/exact_check_profile.py output) and writes data/exact_check/part_order.json. |
| src/full_check.py | check() runs the parts in self.part_order; a normal check stops at its first failed part; analysis mode (self.run_all_parts) runs every part, adds res["parts"], reads and writes no cache. Each part is now a local function; the order of the work inside each part is unchanged. Height rows are kept in the old key order. FullCheck.__init__ takes run_all_parts=None and logs which order it uses. |
| src/task_config.py | FULLCHECK_PART_CFG: run_all_parts (default False), order_file. Kept out of FULLCHECK_CFG (the cache key reads that dict). |
| experiments/exact_check_early_stop_test.py (new, pure, in run_tests.sh) | offline proof on the 115 profiled stances; checks the order file equals the recomputed one. |
| experiments/exact_check_early_stop_live.py (new) | live proof: the real check, 4 runs per stance. |
| experiments/four_doors_guard_test.py | line numbers of the pinned full_check.py reads moved (+1 and +3 lines); no pin text or count changed. |
| docs/mpvi_decisions.md | rows M640 to M643. |
| docs/design_plan.md | status line for item 1a (3.4). |
| docs/progress.md | task entry. |

No change to the README: the usage of the check is unchanged (the analysis switch is a config value, documented in task_config).

## The order (computed from the records)

Records: data/exact_check/sample100.jsonl (100 of the 911 computed checks, sampled) and passers.jsonl (the other 15 full-check passers): 115 candidates, per-part times and verdicts from the profile (each part run alone from its saved state). Command: `python experiments/exact_check_order_regen.py --profile data/exact_check/sample100.jsonl data/exact_check/passers.jsonl`.

| part | ran | fails | median s | fail rate | median / rate |
|---|---|---|---|---|---|
| clearance | 115 | 14 | 0.109 | 0.122 | 0.89 |
| body | 115 | 9 | 0.334 | 0.078 | 4.27 |
| view | 115 | 72 | 0.008 | 0.626 | 0.013 |
| occlusion | 115 | 17 | 0.465 | 0.148 | 3.15 |
| ik | 115 | 79 | 1.460 | 0.687 | 2.13 |
| place | 115 | 42 | 26.338 | 0.365 | 72.12 |

Order (computed): **view > clearance > ik > occlusion > body > place**. The fallback (today, M398): clearance > body > view > occlusion > ik > place.

Sensitivity: the failure rate weighted to the population (894 failures represented by the 98 sampled failures, 17 passers by themselves) gives the same order (ratios: view 0.011, clearance 0.78, ik 1.89, occlusion 2.73, body 3.71, place 62.6).

## The order: a decision is needed

Expected check time per candidate on the same 115 records (stratum weights as above; each candidate counts its parts up to its first failure, times run alone):

| order | expected s per candidate | vs today |
|---|---|---|
| today (M398 GROUPS) | 2.92 | 0 |
| **computed as decided (median / rate)** | **3.10** | **+0.18 s (+6 %), slower** |
| median/rate with the MEAN cost (not decided; for comparison) view > clearance > occlusion > body > ik > place | 2.64 | -0.28 s (-10 %) |
| best of the 360 valid orders on these records (in-sample; not decided) view > clearance > body > occlusion > ik > place | 2.63 | -0.29 s |

Why: ik has a median of 1.46 s but a mean of 5.2 s (heavy tail), so the median puts it too early; and the failures are correlated (view and ik fail together in 32 of the 100 sampled candidates), which the ratio rule (for independent parts) does not model. The early stop itself is the large saving (median 0.5 s per failing candidate against about 30 s for running every part); the order only moves the remaining 0.2 to 0.3 s.

Options for David (nothing chosen here; the code follows the decided rule as written):
- (a) keep the median rule as decided (current state: the order file is written and read; expected +6 %);
- (b) use the mean cost in the same rule (expected -10 %, one line in check_order.compute_order and the regen script);
- (c) choose the order by the expected time from the records (exhaustive over the 360 valid orders; -10 %, but fitted on the same 115 records);
- (d) keep today's order (delete data/exact_check/part_order.json, or point order_file at a missing file: the fallback is used and logged).

Note for the merge: data/ is git-ignored, so the order is active only in a worktree that has data/exact_check/part_order.json. Elsewhere the code uses the fallback (today's order) until experiments/exact_check_order_regen.py is run there.

## Proof 1: offline, all profiled candidates (115)

`python experiments/exact_check_early_stop_test.py` (exit 0, PASS):
- order file equals the order recomputed from the 115 records: yes;
- early stop verdict (ok and first failed part) equals the run-every-part verdict: **115 of 115**;
- first failed part under the order: view 72, ik 16, none 15, clearance 5, place 4, body 2, occlusion 1;
- parts run per candidate: normal median 1, run-every-part 6.

Not covered: the other 796 of the 911 computed checks have no per-part records (only the whole-check verdict, from the early-stop runs of the Shabbat rerun). Profiling them would take about 8 h (estimate of the profile report); not run.

Open issue 2 (profile report) is visible here: the recorded whole-check verdict differs from the standalone per-part verdict for 2 passers (2 of 115).

## Proof 2: live, the real check (5 recorded stances)

`experiments/exact_check_early_stop_live.py`, one simulation, run_capped CAP_GB=4 (admitted after a wait; peak RSS 4.3 GB, not killed). Log data/logs/exact_check_early_stop/live_20261214_1520.log, output data/exact_check/early_stop_live_20261214_1520.json. Each stance is run from its saved start state, no cache, four ways: A normal with the computed order; B every part with the computed order; C every part with the M398 order; D normal with the M398 order.

| stance (record id) | recorded | A | B | C | D | early stop = all parts | per-part answers computed vs M398 order |
|---|---|---|---|---|---|---|---|
| 304393-20261211231941-21 | fail view | fail view | fail view | fail view | fail view | yes | same (6 parts) |
| 303986-20261211225603-39 | fail place | fail place | fail place | fail place | fail place | yes | same |
| 303400-20261211224236-37 | fail ik | fail ik | fail ik | fail ik | fail ik | yes | same |
| 303488-20261211224415-1 | pass (open issue 2) | fail ik | fail ik | fail ik | fail ik | yes | same |
| 303167-20261211223147-6 | pass | pass | pass | pass | pass | yes | same |

- Early stop equals run-every-part: **5 of 5** (ok and first failed part).
- Per-part answers (ok, failed names, reason) identical under the computed and the M398 order: **5 of 5**.
- D (M398 order, normal, the old stop) equals the recorded verdict: 4 of 5. The mismatch is stance 303488-20261211224415-1, recorded as a pass.
- The same stance through the pre-change code (commit bcd9ee4, before the check() edit; base export in the scratch folder, log data/logs/exact_check_early_stop/base_20261214_1601.log) also fails ik at point 26 (bin 0) with the same reason. So the mismatch is NOT caused by item 1a; it is open issue 2 of docs/reports/20261213_0540_exact_check_profile.md and is still open. The pre-change code and the new code agree on all 5 stances (verdict, first failed part, reason).

## Tests

- experiments/four_doors_guard_test.py: PASS after re-pinning the line numbers (lines only).
- experiments/exact_check_early_stop_test.py: PASS (115 of 115).
- experiments/full_check_test.py: 32 of 32 checks passed (exit 0, 16:01 to 16:03 UTC; log data/logs/exact_check_early_stop/test_full_check_test_20261214_1558.log).
- STILL QUEUED at 17:07 UTC (waiting for memory: the budget was held by other workers' 6 GB jobs): stance_select_pipeline_test (started 16:05, waiting since 16:16), then stance_select_moved_test (CAP_GB=6), then search_timeline_test, approach_angle_list_test, edge_sampling_test, gaussian_sampling_test (CAP_GB=4). tmux sessions p1a_tests and p1a_tests2; summaries data/logs/exact_check_early_stop/tests_20261214_1558_summary.txt and tests2_20261214_1607_summary.txt; per-test logs data/logs/exact_check_early_stop/test_<name>_<stamp>.log. These results are NOT in this report; read the summaries. The stance pipeline result is the one that matters for 'the chosen stance is unchanged'.
- Not run: mpvi_pipeline_test and nav_pipeline_follow_test (6 GB pipeline episodes that run the stance search; time and memory), perception_switch_test, stance_group_replay_test, stance_failure_order_test, trajectory_dryrun_test (not in the suite; they replay recorded checks). The test expectations were not changed.

## Byte-identity (not claimed here; the manager runs byte_check.sh)

- Passing candidates: the answer (ok, the task angle lists, the heights) is the same in the live proof and full_check_test.
- Failing candidates with more than one failing part: the reported first failed part (and its reason text) can change, because the first part in the order is reported. Their records in data/logs/stance_failures change for that reason. The stance search uses only ok, failed and reason for these, and only the passing candidates' angle lists.
- Expected: the chosen stance of the pipeline tests should not change; the byte check will show which logs differ.

## Not done

- The full 911 profile (796 candidates have no per-part records).
- The mean-cost or the exhaustive order (options above; David's choice).
- Trace of open issue 2 (not part of item 1a; now shown to be pre-existing).
- No push (the item is not pushed; push rule).

## Needs a decision (David)

1. The order rule: median (as decided, +6 % on these records) or mean or exhaustive (-10 %). See "The order".
2. Whether analysis mode should also write the stance check logs (it logs through the same path as a normal check; the profile runs with logging off).
