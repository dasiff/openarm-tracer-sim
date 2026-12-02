# Determinism fixes, the transit abort, retired comp scripts (Dec 2 follow-up)

Date 2026-12-02. Commit locally only; nothing pushed. Background: docs/reports/20261202_0530_cleanup_determinism.md.

## Item 1a: the full check's random-start seed is derived from the sampler seed (M376)

- `src/full_check.py`: `derived_check_seed(sampler_seed, candidate_number)` = `SeedSequence([sampler seed, candidate number]).generate_state(1)[0]`.
- `src/stance_select.py`: `apply_stance_selection` fixes the run's sampler seed (given, or drawn once and recorded) and passes it to the candidate draw; each candidate's full check is given `derived_check_seed(seed, number)`.
- `src/task_config.py`: `FULLCHECK_CFG["seed_from_sampler"] = True`, with a comment (False = the old clock seed).
- Check: the derived seeds are stable for a given candidate and differ between candidates (checked by calling the function twice).

## Item 1b: a check starts from rest (M377)

- `src/stance_checks.py` `StanceChecks.place` and `src/full_check.py` `PathClearance.place` now zero the joint velocities, the accelerations and the acceleration warm start, not only the positions. The full check and the trial run (dry run) both go through these.

## Item 1c: the held-mass records keyed by id(model) (finding, no fix)

- `src/held_mass_ramp.py` keeps ramp records in `RAMP`, keyed by `id(model)`; `src/gravity_ff.py` (line 34) reads them through `held_mass_ramp.RAMP.get(id(model), {})`.
- The sampler's checks (`full_check`, `stance_checks`, `trajectory_dryrun`, `mink_arm`, `stance_select`) do not use `gravity_ff`, so the records cannot change the sampler's results. No fix.
- Episodes do use the feedforward. A record left by an earlier episode stays in `RAMP`, and a later model that gets the same `id` in the same process could read it. Not verified; not fixed. Candidate for David.

## Item 1d: proof that the same seed gives identical results

Runs (seed 811929025, PLAN4, normal full check, one at a time): R1, then an unrelated run (`experiments/sag_layer_test.py`), then R2, then R3. Records: `data/logs/sampler_records/sampler_det_run_811929025_20261202_132210_722067.json` (R1), `..._135744_424139.json` (R2), `..._143645_440575.json` (R3). Comparison: `scratch/4d5f/det/compare_records.py`, exact values, wall-clock timings excluded.

| Candidate | Pedestal | Full check (R1, R2, R3) | Dry run (R1, R2, R3, hash of exact values) |
|---|---|---|---|
| 1 | 0.0829209071176977 | PASS, PASS, PASS | FAIL pick OVER 3.1 mm, `2cd1cc2217` ×3 |
| 9 | 0.11928919852061902 | PASS, PASS, PASS | FAIL pick OVER 8.8 mm, `568efe3f26` ×3 |
| 28 | 0.12413491729671244 | PASS, PASS, PASS | FAIL pick IN 3.6 mm, `d2d84023cd` ×3 |
| 48 | 0.1020029533948528 | PASS, PASS, PASS | FAIL pick IN 8.2 mm, `0e5384128c` ×3 |

- All 50 candidates: the full-check results, reasons, check seeds and dry-run values are identical in R1, R2 and R3, to full float precision (exact dry-run distances: cand 9 `final_mm` 8.772937244716298; cand 48 `final_mm` 8.214982150832274).
- Check seeds are identical candidate by candidate across the three runs.
- Earlier runs (before items 1a and 1b, 0530 report): the same seed gave candidate 48's dry run 8.3 mm in one run and 8.2 mm in others, and candidate 9's dry run flipped between sessions. Those are the nondeterminism that items 1a and 1b removed.

Caution: the records written before the fix are not comparable with these (different check seeds). Candidate results with the fix differ from the 0530 runs (a different sampler outcome: no candidate passes in any of R1 to R3).

## Item 2: why the transit run aborted

Source: the existing log `data/logs/d2_transit_20261202_0452.log` (the 0452 run), which says what happened.

- The episode's loop ended with an exception at **frame 7265**, during the pick's OVER move, which began at **t = 49.83 s** (`[manipulation] OVER (move) at t=49.83 s`).
- Step: `src/mpvi_modules.py`, the scripted routine's step (the `step` function), line 641: `v = (arm.q_cmd - q_before) / dt`.
- Component: the scripted manipulation module (`mpvi_modules.py`), reached through `src/orchestrator.py` (`run_segment`, `mod_step`) and `src/control_loop.py` (`run_loop`).
- Message: `NameError: name 'dt' is not defined`, printed as `EXCEPTION in loop at frame 7265: name 'dt' is not defined`.
- The episode runner recorded the loop as ABORTED (its label for a loop that ends without a stop reason).
- Cause: my item-1 change (commit `1da9f05`). I removed the reading-buffer block of `step()`, which also held the line `dt = obs["timestep"] * obs["steps_per_frame"]`; the line at 641 still uses `dt`. Every episode that reaches a scripted move since that commit raises the same error.
- Correction: the 21.3 s in the transit check is the time of the closest approach to the post, not the time of the abort.
- Repair: the dropped line is restored in `src/mpvi_modules.py` (commit `aa2ce12`, labelled as a regression of item 1, not a fix of the abort's design). After the repair the transit episode runs to SUCCESS (see item 5).

## Item 3: retired scripts

- `experiments/comp_episode.py` and `experiments/comp_measure.py` deleted (commit `d162227`); they referred to the removed `held_gravity_comp` key. Git history keeps them.

## Tests (after the fixes)

| Test | Result |
|---|---|
| `experiments/held_mass_ramp_test.py` (first run ever; sections 14 removed and 18 rewritten with target ramps) | 64 PASS, 0 FAIL, exit 0, "RESULT: PASS" |
| `experiments/sag_layer_test.py` | 13 PASS, 0 FAIL, exit 0 |
| `experiments/path_in_test.py` | 5 PASS, exit 0 |
| `experiments/transit_clearance_test.py` | 15 of 16. The behaviour check FAILS: outcome SUCCESS, but the closest approach of the watched arm and beaker geoms to the post was 2.46 mm, under the 10 mm margin. The run completed; the margin rule fails it. |
| `experiments/mpvi_text_test.py`, refresh (seed pinned 811929025) | 0 of 1: NO STANCE FOUND, exit 1, no live calls (log `data/logs/d2t_mpvi_refresh_20261202_1251.log`) |
| `experiments/mpvi_text_test.py`, run b | 0 of 1: NO STANCE FOUND, exit 1, no live calls. Not a replay that passes: the sampler finds no stance with the derived check seeds. |

The `mpvi_text_test` refresh could not run: with the derived seeds, none of the 50 candidates passes the full check and the dry run for the LLM plan. So there were no live calls, and nothing was stored or replayed. The "refresh once, then replay" steps of the brief could not be done. The pinned seed (811929025) would need to change to one that yields a stance; that is a choice for David.

Transit margin breach: the closest approach was 2.46 mm. The test does not record which arm or beaker geom came that close, so the contact location is unknown. The rule fails the check; the cause is not investigated.

## What was NOT done

- Changing the mpvi test's pinned seed to one that yields a stance (needs David's choice).
- Identifying the geom at 2.46 mm from the post in the transit run.
- The id(model) fix for held-mass records (finding only).
- The full suite and the baseline re-checks.
- Nothing pushed.

## Decisions needed from David

1. A new pinned sampler seed for `mpvi_text_test` (811929025 now finds no stance), or accept NO STANCE FOUND as the test's result.
2. Whether the transit episode's 2.46 mm approach to the post is acceptable (the check fails) or the carry plan needs a change.
3. Whether to make held-mass records per model (not keyed by `id(model)`).

## Commits

- `fb2d55a`: items 1a and 1b (derived seed, rest at check start), decision rows M376 and M377.
- `6dac9ed`: remove the function-local import that broke item 1a.
- `d162227`: item 3, retire the two comp scripts.
- `aa2ce12`: regression fix from item 1 (restore `dt`).
- Plus this report and the progress entry.
