# Target-mode read point, M121 amendment, moved-layout test, far-apart SKIP (2026-11-29)

Branch `main`, local (not pushed). Commits: `1e9dcab` (item 2), `fcb44a1` WIP and then the run's result (item 3), `8fca7af` (item 4), and this report's commit (item 5).

Written for: David (decision record for the test and config items of the 2026-11-29 brief).

## Plain-language summary

- **Item 1 (target_mode_test read point): stopped. No commit, no test change.** The ramp is read where the interpolation is produced (before the bridge, sag and gravity steps). The first tick follows the straight line, then the ramp restarts and reaches the target too early. The three ramp-shape checks would fail at this layer. Details below.
- **Item 2 (M121 amendment and the comment on `src/control_loop.py` line 133): done.** The decision log now records David's decision: `target_mode` = "interpolate" is the working default, decided for now (see the correction below). The comment points to that amendment. No value changed.
- **Item 3 (stance_select_moved_test reads the pipeline's stance): done, and the test still fails.** The selection now reads the chosen stance, its full check and its dry run, and all three of those checks pass. The episode fails: the beaker is dropped during the place. Run time 332 s, under the 10-minute flag.
- **Item 4 (far-apart check SKIPPED): done, not run.** The check is reported as SKIPPED with the reason "needs multi-stance travel, not built" and is not counted.
- **Item 5 (decision row and progress): done** (decision row M352, progress entry).

## Item 1: the ramp at the layer before the bridge, sag and gravity

The recorder stores the interpolation output, so I read it there. The run used the test's own first ramp (command at tick 20, 30 Hz source, 5 physics steps per tick), with the sag layer off and the bridge off (the test sets it off itself). Joint 3 of the left arm, recorded `ctrl`, expected = straight line from the value before the command to the target over 25 steps.

| step | actual | expected | diff |
|---|---|---|---|
| 1–5 | 0.020, 0.040, 0.060, 0.080, 0.100 | same | 0 |
| 6 | 0.180 | 0.120 | +0.060 |
| 7 | 0.260 | 0.140 | +0.120 |
| 8 | 0.340 | 0.160 | +0.180 |
| 9 | 0.420 | 0.180 | +0.240 |
| 10 | 0.500 | 0.200 | +0.300 |
| 11–30 | 0.500 (held) | 0.220 rising to 0.500 at step 25 | up to +0.300 |

From step 6 the ramp runs over 5 steps from 0.10, not over the rest of the 25-step line. `apply_cmd` (src/control_loop.py ~622) starts a new ramp of `period_steps` on each arms command, and the ramp length comes from `command_steps(src)` (5 steps for this source). I have not yet found which second command triggers the restart. Settling that needs a count of `apply_cmd` calls per tick, which is not done.

Open: whether the restart is a bug (diagnosis in the 2026-11-29 follow-up brief). Recorded in M121 as an open finding, not a decision. Nothing was changed in `src/` or `target_mode_test.py`.

## Item 2: M121 amendment and line 133 comment

- `docs/mpvi_decisions.md`, row M121: a dated amendment (2026-11-29) records David's decision (interpolate is the working default, decided for now, to be revisited with the real arm's controller) and the ramp restart as an open finding.
- `src/control_loop.py` line 133: the comment states the same decision. Comment only.

## Item 3: stance_select_moved_test

What changed in the test: the old check read `run["ranked"][0]`, which is always empty in the current sampler (an overlay-era key). It now reads:

- the chosen stance, `run["stance"]`;
- the full-check tries, `run["full_check"]`, whose last entry is the chosen stance;
- the dry run, `rep["dryrun"]`.

Run: `MUJOCO_GL=egl bash experiments/run_capped.sh data/logs/stance_select_moved_20261129_2301.log python experiments/stance_select_moved_test.py`, in tmux `stance_moved_2301`. Run time 332 s (selection 121 s).

Results (6 of 9 checks pass):

| check | result |
|---|---|
| the moved layout is in the full check's scene | PASS |
| the chosen stance passed the full check | PASS (candidate 3 of the sampler; candidates 1 and 2 failed the full check on the finger clearance, 37 mm and 38 mm against 40 mm) |
| the chosen stance passed the trajectory dry run | PASS |
| one run, the second navigation step is null | PASS |
| the episode outcome is SUCCESS | FAIL: PLAN_FAILED at segment 4/4 (place): the beaker was dropped (finger opening 33.9 mm, held 37.6 mm); no retry left |
| the plan finished, every segment done | FAIL: status done, done, done, failed |
| the staging arrived within 1 cm and 1 degree | PASS |
| the beaker stands on the hotplate | FAIL: all four sub-checks false |
| the replay is bit-identical | PASS (14,343 ticks, no mismatch) |

The wrapper in tmux printed `EXIT=0`, but that is the wrapper's own exit code; the test's log shows `Exit status: 1` from `run_capped.sh`, and the test exits 1 when any check fails. The first `[manipulation] FAILED: DOWN: not reached after 9.0 s` line (6.7 mm and 1.1 degrees short) came before the drop.

Not changed: the episode, the grip, the place or any setting. The brief said not to tune. The place failure is a real result for David to look at; I have not diagnosed the drop.

## Item 4: stance_select_test far-apart check

- The "two stances are far apart" check is now a SKIP line with the reason "needs multi-stance travel, not built". It is not passed, failed or counted.
- The two earlier SKIP lines are unchanged.
- The unused `import math` is removed (it was used only by that check).
- Commit `8fca7af`. This test was **not run** after the change (one MuJoCo process at a time; the moved-layout run was active until it finished, and item 4 was not part of the run). Its total count will change; the next full suite run will show it.

## Item 5: decision row and progress

- Decision row M352 (test changes for items 1, 3 and 4) in `docs/mpvi_decisions.md`.
- Progress entry in `docs/progress.md`.

## Not done

- Item 1 is stopped; no commit for it.
- The `apply_cmd` restart cause is not pinned.
- The place failure in the moved-layout episode is not diagnosed.
- Nothing pushed.
