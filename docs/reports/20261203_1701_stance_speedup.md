# Stance search speedups: failure re-runs off, cheapest-first check order (task 4d5f, David's decided list)

Date 2026-12-03 (runs 15:27 to 17:00). Commits (local, not pushed): item 1 `7e14bf3` (M397), item 2 `9fbe06e` (M398). Decision notes M399 in the report commit.

## Summary

- **Item 1, failure re-runs off.** Normal runs no longer re-run each check group after a failed candidate. A failed candidate still logs its seed, stance, points, generator state and first failing group, so it can be replayed exactly. The replay proof passes at the commit that logged the failure: 5 of 5 saved fields reproduced (including the IK failure and its reason).
- **Item 2, cheapest-first order.** The full check now runs clearance, body, view, occlusion, the IK path check, then the place window. The view and occlusion checks used to run after the place window. Every candidate's full-check verdict is identical before and after on both seeds (50 of 50 each). Only the reported first failing group changes, and only for candidates that fail the view or occlusion and an earlier-run group. Eight candidates changed group across both seeds (see the table): all changes are from IK to view or occlusion.
- **Time.** The all-50 search is 1052.6 s to 981.7 s on PLAN4 seed 811929025 (-6.7 %), and 1417.1 s to 1123.9 s on seed 3007079506 (-20.7 %). Full-check time summed over the candidates falls by 17 % and 22 %. Time to the first pass is unchanged in principle (the first candidate passes on both seeds, so every check group runs either way); the measured 80 to 98 s and 90 to 72 s differences are run-to-run variation.
- **Not built:** chained kinematic screen (dropped), place-window search changes and the pedestal-height choice (deferred until the 30-layout measurement).

## Dependency trace (item 2, from code)

Checked line by line in `src/full_check.py` (`check()`), `src/stance_checks.py` and `src/full_check.py` `PathClearance`:

| Group | Inputs | Writes that other groups read | Random draws | Result depends on other groups |
|---|---|---|---|---|
| clearance (home, placed-beaker) | stance, pedestal heights, objects | `res["heights"]` rows (the view and occlusion numbers are added to these rows) | none | no |
| body | stance, objects (PathClearance's own data) | none | none | no |
| view | stance, heights (StanceChecks' own data; `place()` resets the pose) | the view number into the heights rows | none | needs the clearance rows only for the logged numbers, not the verdict |
| occlusion | stance, heights (own data; renders) | the occlusion numbers into the heights rows | none | no |
| IK path check | stance, points, bins; `self.chk` checker per stance | `res["ik"]`, `task_lists`, `self.rng` (random restarts) | yes, `self.rng.uniform` in `_solve_stance` and `_solve_pose_point` | no |
| place window | stance, place points | `res["place"]`, `task_lists`; uses `self.rng` | yes (through `_solve_stance`) | after IK: it shares the generator, so IK stays first |

No group writes the simulation or the check's copy of the object poses (`sync` and `_restore` are the only writers of `q_scene`; `place()` resets the pose it needs). The trial run is a separate step after the check and stays last.

Old order: clearance, body, ik, place, view+occlusion (interleaved by height). New order (`GROUPS`): clearance, body, view, occlusion, ik, place. The view and occlusion stay in the height order of the old code; view runs for all heights before occlusion for all heights.

Measured per candidate (2026-12-03 runs): clearance 0.07 s, body 0.14 s, view 0.00 s, occlusion 0.6 s, IK 3.7 s, place window 26 s.

## Item 1: replay proof

Draw 5 of the before all-50 run (seed 811929025) failed at the IK path check (record `56640-20261203152716-5`, seed 3864674560, stance (1.066, 1.046, -2.499, 0.0709)). Replayed alone in analysis mode (`experiments/stance_failure_replay.py <checks.jsonl> <id> --analysis`) with the code it was logged with (commit 7e14bf3, extracted to a scratch folder):

- whole check: ok False, failed `['ik']`, reason identical: 5 of 5 saved fields reproduced.
- groups run alone: clearance ok, body ok, view ok, occlusion ok, IK fails with the saved reason, place ok.
- the first failing group (IK) run alone gives the whole check's failed names and reason: MATCH.

The same record replayed with the current code (commit 9fbe06e) gives a different whole-check answer: the view check now fails first, at pedestal 0.071 with the beaker's corner at 9.8 % (limit 10 %). The IK failure is still there (IK run alone reproduces it). That is the expected effect of item 2: the view failure was hidden behind the IK failure before.

Note for the replay: a group run alone starts from a fresh generator, so a place window run alone matches the whole check only when the IK before it drew no random numbers. This is unchanged by these items and was not needed for this proof.

## Item 2: all-50 before and after

Both runs with the failure re-runs off (the item 1 setting). "Before" is commit 7e14bf3, "after" is 9fbe06e. Same sampler seed, same draws; the full-check seed of each candidate comes from the sampler seed and candidate number (FULLCHECK_CFG seed_from_sampler), so the comparison is exact. Script: `/home/vboxuser/scratch/4d5f/speedup/compare_all50.py`.

| | PLAN4 811929025 | Clock seed 3007079506 |
|---|---|---|
| candidates | 50 | 50 |
| same stances | yes | yes |
| full-check pass/fail identical | 50 of 50 (12 passes) | 50 of 50 (13 passes) |
| trial verdict and subtask ticks identical | 50 of 50 | 50 of 50 |
| first failing group identical | 47 of 50 | 45 of 50 |
| differing first groups | cand 5, 26, 40: IK to view | cand 6, 8, 29, 41: IK to view; cand 26: IK to occlusion |
| all-50 search, before | 1052.6 s | 1417.1 s |
| all-50 search, after | 981.7 s (-6.7 %) | 1123.9 s (-20.7 %) |
| full-check seconds, sum over 50, before | 817.0 s | 1082.7 s |
| full-check seconds, sum over 50, after | 676.5 s (-17 %) | 842.5 s (-22 %) |
| first failing group counts, before | PASS 12, view 1, IK 11, home_clearance 13, occlusion 2, place 7, placed_beaker 2, body 2 | PASS 13, IK 11, view 3, place 10, occlusion 2, home_clearance 7, placed_beaker 2, body 2 |
| first failing group counts, after | PASS 12, view 4, IK 8, home_clearance 13, occlusion 2, place 7, placed_beaker 2, body 2 | PASS 13, IK 6, view 7, place 10, occlusion 3, home_clearance 7, placed_beaker 2, body 2 |

The place window still runs for the candidates that reach it; it is skipped for the candidates the view or occlusion rejects (their place-window time is saved, which is where the seconds fall).

Time to first pass (production run, stops at the first passing candidate; draw 1 passes on both seeds, so the same single candidate is checked with all groups in both orders):

| | before | after |
|---|---|---|
| PLAN4 811929025 | 80.2 s | 97.8 s |
| clock 3007079506 | 89.9 s | 72.4 s |

These differences are run-to-run variation on the VM (the work is the same for a passing candidate). No first-pass saving is claimed.

## Item 3: decision notes (no code)

- The chained kinematic screen is dropped (report 20261203_1448): it would not catch the trial stalls, which happen between points along the tracked path, and a path margin rule would wrongly reject many good candidates. The trial run stays as the check between the full check and the choice.
- Place-window search changes and the pedestal-height choice are deferred until the 30-layout measurement shows whether they matter.

## Tests (check counts)

- `experiments/path_in_test.py`: 5 of 5 PASS (exit 0).
- `experiments/full_check_test.py`: 31 of 31 checks passed (exit 0). This includes the IK and occlusion tests with the camera box and the placed-beaker rejection (M390), which still pass under the new order.
- All-50 runs: 2 before, 2 after, each 50 candidates evaluated; verdicts identical 50 of 50 on both seeds (see above).
- Replay proof: 5 of 5 saved fields reproduced at 7e14bf3.
- Not run: the full suite (not requested).

## Not done / for David

- Not run: the 30-layout measurement (needed before the place-window and pedestal decisions).
- Logging difference (not a verdict change): for candidates that the view or occlusion now rejects, the sampler's tries rows carry no place window or task lists (those are computed only after the IK and place now). Records of IK-rejected candidates now also include the view and occlusion numbers.
- Scratch-only observations: in the drain driver's sampler record, the `chosen` field is the last passing candidate in check order, not the first (the driver returns the first). Production stops at the first pass, which is draw 1 on both seeds, so the chosen stance is unaffected.
- The `docs/design_plan.md` speed-up entry gets a one-line status update in the report commit.

## Files

- `src/task_config.py`: `STANCE_LOG_CFG["independent_checks"]` False (analysis mode True) (7e14bf3).
- `experiments/stance_failure_replay.py`: `--analysis` flag, runs each group alone and checks the first failing group (7e14bf3).
- `src/full_check.py`: `GROUPS` order, `check()` block order, module docstring (9fbe06e).
- `docs/mpvi_decisions.md`: M397, M398 (7e14bf3, 9fbe06e), M399 (report commit).
- `docs/design_plan.md`: status line for the speed-up entry (report commit).
- Scratch (not in repo): `/home/vboxuser/scratch/4d5f/speedup/` (all50_run.py, compare_all50.py, chain_before.sh, chain_after.sh, src_7e14bf3/ extract used for the replay proof, before/after JSON summaries).
- Logs: `data/logs/t4d5f9_before_*_20261203_1527.log`, `data/logs/t4d5f9_after_*_20261203_1640.log`, `data/logs/t4d5f9_replay_7e14bf3_retry_20261203_1700.log`, `data/logs/t4d5f9_replay_current_20261203_1640.log`.
