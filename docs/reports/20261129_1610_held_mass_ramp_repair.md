# held_mass_ramp_test repair, freeze rules amended to match the code, retired scripts (SF-140 open item (e), 2026-11-29)

Branch `main` (local, from merge `642fe45`; not pushed). No behaviour change in `src/`. No MuJoCo simulation was run: the test loads a recorded model and steps no simulation.

Written for: David (decision record and the test repair).

## Plain-language summary

**The freeze rules today.** A "freeze" is a period in which the sag correction keeps its value and does not learn. ("Sag" is the arm's droop under gravity; the correction learns it.) The reason for a freeze: while the held beaker's mass is changing, the gravity model changes too, so learning then would learn the model change. Two rules freeze the correction, and both apply to the "measure" rule and to the "nudge" rule:

1. **Held-mass ramp.** Any ramp of the mass the arm carries freezes the correction while it runs. A ramp is a smooth change of the carried mass in the gravity model (src/held_mass_ramp.py). This covers the ramp-in to the weighed mass, the ramp-out to zero at place, and the weigh helper's cap and cancel ramps to zero (src/weigh_helper.py). The check is `hmr.ramp_running` in src/sag_layer.py and src/sag_nudge.py.
2. **Open-catch hold (the release freeze).** When the open-catch helper catches an open (src/open_catch.py), the loop sets `open_hold` for that hand. The correction then stays frozen until the gripper opens or the open is cancelled.

**What the decision log said, and what changed.** The release-freeze row M346 and SF-138 said that a ramp to zero from the weigh helper's cap or cancel branch does not freeze. The code never did that: it freezes on any ramp. David's decision of 2026-11-29 withdraws that exception, because it came from a perturbed held run whose cap fired only because of the harness bug (no held-mass compensation). The decision log now says what the code does. M346 and SF-138 keep the struck sentence visible and carry a dated amendment. M226(b) and M238 get cross-references; no row was renumbered.

**What changed in the test.** `experiments/held_mass_ramp_test.py` imported `_sag_trim_step`, a function removed on 2026-11-24 (commit 6de6b4c), so the test could not run at all. The import is gone. The three cases that tested the removed trim function (13, 18 and 19) now test the freeze through the sag layer's own interface (`SagLayer.correct`, `observe`, `set_applied_offset`, and the `open_hold` flag), with the held-mass ramp's public functions. Each case runs once with the "measure" rule and once with "nudge". The check: on every tick where a freeze rule is active, the hand-space correction does not change; before the freeze it does change (a control, so the check could fail); and after the freeze ends it changes on every tick for 30 ticks. The source-text check is gone: no test reads source code as text. The weighing cases (1 to 12 and 14 to 17) are unchanged, and the case numbers are kept.

**The result.** 75 of 75 checks pass, exit code 0. The 40 new freeze checks are in cases 13 (ramp-in and ramp-out), 18 (cap and cancel) and 19 (open_hold), for both rules. A throwaway mutation check (outside the repo) switched the held-mass freeze off: nine freeze checks then failed, so the new cases do catch a layer that does not freeze. The open_hold case did not fail in that mutant because the mutant touched only the held-mass check.

**Scripts removed.** `experiments/gap_split.py` and `experiments/trim_zero_run.py`, with `git rm`. Nothing imports or calls them, and `run_tests.sh` does not mention them. Their history stays in git. Two other scripts are kept because other scripts read their output files: `experiments/lag_measure.py` (read by `lag_analyze.py`) and `experiments/gap_split_instrument.py` (read by `arms_stall_trace.py`).

**The 41/41 claim.** The claim that `held_mass_ramp_test` passed 41 of 41 on 2026-11-25 (the release-freeze work, commit e92c3f2, report `docs/reports/20261125_1631_m226_scope_and_weighing.md`) is unsupported. At that commit the test imports the removed `_sag_trim_step`, and `6de6b4c`, which removed it, is an ancestor of e92c3f2. So the committed code could not have produced 41 passing checks. No run log exists for that run. M346 and SF-138 now carry that caveat.

## The freeze rules, as the code has them (read on 2026-11-29)

| rule | where | triggers | applies to measure | applies to nudge |
|---|---|---|---|---|
| held-mass ramp | `src/held_mass_ramp.py` `ramp_running`; `src/sag_layer.py` `correct` (skip `held_ramp`); `src/sag_nudge.py` (`frozen_ramp`) | any target ramp (ramp-in, ramp-out, cap, cancel) or rate ramp (lift-off) on that arm | yes | yes |
| open-catch hold | `src/control_loop.py` (sets `open_hold` from the catch state `ramp` or `opening`); `src/sag_layer.py` (skip `open_hold`); `src/sag_nudge.py` | the open catch is in its ramp or opening state; released when the gripper opens or the open is cancelled | yes | yes |
| changing flag (M226) | `src/held_mass_ramp.py` `changing`, `end_load_change` | kept for the trace and its tests; the sag correction does not read it | no | no |

Both rules share the freeze checks in the code; only the update of the correction differs.

## Files changed

- `experiments/held_mass_ramp_test.py`: header docstring; the `_sag_trim_step` import and the `inspect` import removed; cases 13, 18 and 19 replaced by behaviour checks (the helper functions `run_freeze`, `freeze_checks` and the event functions are defined before case 13); case 13 tests ramp-in and ramp-out, 18 the cap and cancel, 19 open_hold.
- `docs/mpvi_decisions.md`: M346 (struck exception, dated amendment, 41-of-41 caveat); M226 and M238 (cross-references).
- `docs/design_plan.md`: SF-138 (struck exception, amendment, 41-of-41 note, row number note); SF-140 open item (e) marked done.
- `src/open_catch.py`: comment only, lines 8 and 9, describing the current freeze rules.
- `experiments/gap_split.py`, `experiments/trim_zero_run.py`: removed (`git rm`).
- `docs/progress.md`: entry added.
- This report.

## Test output summary

`MUJOCO_GL=egl python experiments/held_mass_ramp_test.py`: PASS 75, FAIL 0, RESULT PASS, exit 0. The freeze checks in the output read, for example: `13a ramp-in to 1.0 kg [measure]: a freeze is active on 150 ticks`, then the three checks (unchanged on every frozen tick, changes before the freeze, changes for 30 ticks after it), and the same for `[nudge]`. Case 18a (cap) froze for 345 ticks and 18b (cancel) for 323 ticks, with both rules.

## What was NOT changed

- No behaviour in `src/`. The only `src/` edit is the comment in `src/open_catch.py`.
- No weighing case in `held_mass_ramp_test` (cases 1 to 12 and 14 to 17), and no case number.
- No row renumbered in either decision file.
- Nothing pushed. Nothing merged.
- `scratch/` untouched.
