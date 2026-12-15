# Replay tolerance for localizer recordings (NAV-30, PROVISIONAL)

Branch replay-tolerance (from nav-nopeeking), worktree ot-replay-tol. Not pushed.
Status: step 1 (measurement) DONE; step 2 (tolerance mode, config, records) BUILT; step 3: all three targeted tests PASS (14/14 each; the exact replays are bit-identical). See "Test results" below.

## 1. What was asked

Localizer runs are compared within a tolerance, not byte for byte. Truth-pose runs stay byte-identical. Measure the run-to-run spread, propose PROVISIONAL tolerances, and keep the mismatch report naming what differed and by how much.

## 2. Measurement (step 1)

Script: `experiments/replay_spread.py` (commits 6ce6273, 74f9880). Run: one localizer pipeline episode (the seed of nav_pipeline_follow_localizer_test, follow on), 22889 control ticks, 152.6 s of sim time, outcome SUCCESS. Output: `data/replay_spread/20261213_0656/` (`compare.json`); logs `data/logs/replay_spread_20261213_0656.*`.

Quantities per control tick (row 0 = state after the settle): base position (max of x and y difference), heading (yaw difference, wrapped), the 14 arm joints (largest difference), object positions (largest component), event timing (ticks between the phase labels).

| Comparison (against live run A) | Base position (m) | Heading (rad) | Arm joints (rad) | Objects (m) | Events (ticks) |
|---|---|---|---|---|---|
| Live run B (same seed) | 0 | 0 | 0 | 0 | 0 (same 20 labels, same order) |
| Replay 1 | 1.28e-7 | 6.24e-7 | 2.32e-3 | 1.14e-3 | n/a (labels come from the recording) |
| Replay 2 | 1.28e-7 | 6.24e-7 | 2.32e-3 | 1.14e-3 | n/a |
| Replay 3 | 1.28e-7 | 6.24e-7 | 2.32e-3 | 1.14e-3 | n/a |

Reading the table:
- The run-to-run spread is zero. Two live runs with the same seed are identical, and the three replays are identical to each other.
- The non-zero numbers are a systematic gap between a replay and its live run, not random spread. It starts at roundoff (3.5e-19 at tick 1), is 2.6e-12 by tick 5000, and grows through the pick and place contacts to the values above (around ticks 19000 to 19980, the place step).
- The settle matches exactly (difference 0). So the localizer rebuild at the settle is right; the divergence comes from inside the loop.
- Cause of the gap: not isolated. Candidate: something the live loop does per tick in localizer mode (the belief update, the sensors) that a replay does not do, changing a bit of state that the recording does not hold. This is a hypothesis, not established.

Truth-pose check: the existing truth recording `openarm-tracer-sim/data/mpvi_run/recording` (2026-10-20, before the neck was removed) cannot be replayed by the current code: the model build fails with "Camera 'eagle_cam': parent body 'neck_wrist_camera' not found". So it is not a usable byte check. A fresh truth recording is needed; it comes from the truth test (step 3, pending).

## 3. Tolerance mode (step 2, built)

- `src/episode_runner.py`: a new recording records `base_pose_source` and `localizer_seed` in meta.json. Recordings without the key stay on the exact check.
- `src/replay.py`: for a recording whose source is the localizer, the replay rebuilds the localizer from the recorded seed, registers it for the replay only, and compares:
  - at the settle and at every recorded checkpoint (1 s), the four quantities above against their limits;
  - the per-tick hashes are counted, and the first tick where one differs is reported as information.
  A mismatch message names each quantity over its limit, with the tick, the size and the limit. Exact mode (truth recordings) is the same code path as before.
- `src/task_config.py`: `REPLAY_TOL` block with plain-word comments, PROVISIONAL, row NAV-30.
- `docs/mpvi_decisions.md`: row NAV-30 (after NAV-17).

Check of the tolerance path on the measured recording (a copy with the key added): queued (see section 5).

## 4. Proposed PROVISIONAL tolerances

Rule: limit = max(floor, 10 x measured gap). The measured gap is from one recording (replay versus live), so these are provisional.

| Quantity | Measured gap | 10 x gap | Floor | Limit (PROVISIONAL) |
|---|---|---|---|---|
| Base position | 1.28e-7 m | 1.3e-6 m | 1 mm | 1.0 mm |
| Heading | 6.24e-7 rad | 6.2e-6 rad | 0.001 rad (0.06 deg) | 0.001 rad |
| Arm joints | 2.32e-3 rad | 0.0232 rad | 0.001 rad | 0.0232 rad (1.3 deg) |
| Objects | 1.14e-3 m | 0.0114 m | 1 mm | 0.0114 m (11 mm) |
| Event timing | 0 ticks | 0 | 1 tick | 1 tick (6.7 ms) |

Event timing is not checked by replay (the phases come from the recording); the limit applies when comparing live reruns.

## 5. Test results

Run through run_capped at CAP_GB=6, one at a time, 150 s apart (driver log `data/logs/replay_tests_20261213_1547.driver.txt`). Four rows: the three targeted tests, plus the tolerance copy-check on the measured recording.

| Test | Exit | Key line |
|---|---|---|
| nav_pipeline_follow_localizer_test | 0 (16:08:58) | 14/14 checks passed (follow on, localizer). Replay check: "the replay is bit-identical  22889 ticks, mismatch None" (it ran in tolerance mode; the label text is now untrue for localizer runs) |
| nav_pipeline_follow_test (truth) | 0 (16:30:23) | 14/14 checks passed (follow on). Replay check, exact: "the replay is bit-identical  21566 ticks, mismatch None" |
| mpvi_pipeline_test (truth, exact) | 0 (21:51:25; admitted 21:39) | 14/14 checks passed. Replay check, exact: "the replay is bit-identical  15175 ticks, mismatch None" |

Before the tests: the tolerance copy-check on the measured recording (recording with the source key added) passed: exit 0, 22889 ticks, "every checked state within the localizer replay tolerance (NAV-30)", log `data/logs/replay_spread_tolcheck.log` (admitted 15:41, exit 0 at 15:42).

Byte check (reported by the coordinator): commit c85df69 is byte-identical to main 62698ad on the manual CSV, ssp and edge outputs. The later comment-only commit 30747ee changes no value.

## 6. Needs David's decision

1. The safety factor: 10 x was applied to one measured gap. A factor of 3 or 30 is equally arguable.
2. The object limit (11 mm) is looser than the 6 mm placing check. Keep it, or tighten it, or make the factor smaller for objects?
3. The gap itself: make the replay bit-exact for localizer runs (find what the live loop does per tick and do it in the replay; then the tolerance would be zero), or keep the tolerance. The second is what was built.
4. Velocities and the rest of the state are not compared in tolerance mode. Add a limit, or leave them out?
5. The check text "the replay is bit-identical" in mpvi_pipeline_test.py is now not true for localizer runs. The test file is unchanged (rules: do not change what a test checks); the text needs a decision.
6. The truth recording from 2026-10-20 cannot be replayed (neck camera). Regenerate or retire it. DROPPED 2026-12-15 (David, Dec 14 evening, item 11; M778): ignored, not used.
7. The check label "the replay is bit-identical" in the pipeline tests now prints for a tolerance-mode replay too. Decide the label text (the test files stay unchanged).

## 7. Commits

- 6ce6273: replay spread script and progress entry
- 74f9880: arm joint names fix in the script
- 88b2075: WIP progress (queued step 1)
- WIP commit with the src changes, NAV-30, the design plan and this report: see docs/progress.md
