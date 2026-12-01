# Landing follow-ups: held-load flag, blocked-cue test, shorter ramp-out, full suite

Written for: David (decisions and review). Nothing pushed. Commits are local on main.

## In plain language

**1. Stop tolerances (committed, 1f64f8d).** The pick's OVER move is now a transit move with the 15 mm tolerance. Pick DOWN and pick IN keep the 5 mm pick tolerance. The accepted stops at about 3 mm stay, as you asked. Decision row M361 has a dated note.

**2. Held-load validity flag (committed, e136904, M362).** The flag is recording only; nothing in the control or the landing reads it. Its thresholds are proposals: a joint moving above 0.1 rad/s, or accelerating above 1 rad/s², makes the flag false for that arm.

The flag does **not** meet your requirement in one case. In the default held run (seed 4071112586, full-check seed 1, recording kept), the flag is false for the arm holding the beaker during the carry and during the slow creep. The arm that holds nothing is valid throughout. Cause: the holding arm's joints jitter against the beaker, so the speed and acceleration tests trip even though the load reading is usable. The thresholds may need to be looser, or the test may need a different signal. This is your decision; I have not changed the thresholds.

**Creep load reading (read-only).** In the same run the live load reads about 65% of the weighed load in the last 0.6 s before landing (median 1.36 N against 2.09 N weighed). The earlier analysis of a different run gave 0.92 N against 1.59 N (58%). Jitter and the joint damping term were ruled out. The likely cause is the load-estimate's model, which assumes the beaker's weight acts through the pad centre with no moment, and a sag correction of about 2 mm of hand height that is not in the trace. Neither is confirmed; both would need a logged run to settle.

**3. Blocked-cue test (committed, c1ada3a).** A test-only switch turns off each landing cue in turn. `experiments/landing_cue_test.py` runs four cases (default and forced-failing stance, each with only the blocked cue, then only the load cue). Each case must succeed, land by the cue it was left with, end upright (under 3°), and rest on the plate. Result: 4 of 4 PASS. The production settings are unchanged.

**4. Shorter ramp-out after landing (committed, 2e6d70a, M363). Adopted at 0.3 s.** The ramp-out that starts at landing now takes 0.3 s instead of 1.0 s. The other held-mass ramps keep 1.0 s. Numbers from six runs at each length (same seeds, full-check seed 1; table below): hand motion inside the ramp window is at most 0.6 mm at either length (your limit was 1 mm); the beaker stays upright in all six (the worst tilt is 2.33° in the contrast run, identical at both lengths); tracking error is the same at both lengths.

The one judgement call for you: the hand drops 6 to 11 mm when the gripper opens. That drop happens at the release, not during the ramp, and it is the same at 1.0 s. I read "no jolt" as referring to the ramp, so I adopted 0.3 s. If you read it as including the release drop, set `landing_ramp_out_s` back to 1.0 in `src/task_config.py`; nothing else changes.

**5. Full suite.** See the section at the end (filled in when the run finished).

## Item 4 numbers

Window = landing to landing + ramp length. Hand = `hand_tcp_z` range in the window. Tracking error = largest |track_err_j1..7| (commanded minus measured, after the feedforward is removed). Tilt = largest `beaker_tilt_deg` in the window. Source: `scratchpad/landing/runs5/r10` (1.0 s) and `r03` (0.3 s), six runs each, all SUCCESS.

| Run | Landed (s) | Hand range 1.0 s / 0.3 s (mm) | Peak track error 1.0 s / 0.3 s (rad) | Max tilt 1.0 s / 0.3 s (deg) |
|---|---|---|---|---|
| default (seed 4071112586) | 68.77 | 0.4 / 0.3 | 0.0236 / 0.0236 | 0.71 / 0.71 |
| moved, seed 4071112586 | 68.62 | 0.3 / 0.3 | 0.0220 / 0.0219 | 0.42 / 0.41 |
| moved, seed 3450283791 | 71.77 | 0.6 / 0.6 | 0.0149 / 0.0149 | 0.70 / 0.71 |
| moved, seed 650575485 | 73.43 | 0.4 / 0.4 | 0.0188 / 0.0187 | 0.72 / 0.72 |
| forced failing stance (pedestal 0.0775) | 73.43 | 0.4 / 0.4 | 0.0188 / 0.0187 | 0.72 / 0.72 |
| contrast (pedestal 0.1334) | 73.10 | 0.5 / 0.3 | 0.0228 / 0.0228 | **2.33 / 2.33** |

Notes:
- The forced-failing run and moved seed 650575485 are identical (same stance, same landing time), so they count as one case.
- An earlier quick pass gave the hand range as 0.3–0.4 mm. The recomputed value, from the same traces, is 0.3–0.6 mm. The 0.6 mm figure is in the moved seed 3450283791 run and is below the 1 mm limit.
- The 2.33° contrast tilt is inside the ramp window and is not caused by the ramp length (identical at both). Its tilt is 2.42° over the whole run and ends at 0.02°. It is below the 3° upright limit.
- The release drop (the hand falls 6.3 to 11.0 mm when the gripper opens, measured in the earlier pass) is outside the windows above and is the same at both lengths.

## Item 2 numbers (held-load validity, default held run)

Source: `scratchpad/valid/default_held` (recording kept). The beaker is held by the left arm; the right arm holds nothing.

| Window | Left arm (holds beaker) valid | Right arm valid |
|---|---|---|
| Carry, UP start to landing (62.77–68.77 s, 900 ticks) | 20% | 100% |
| DOWN move (67.34–68.77 s, 215 ticks) | 8% | 100% |
| Last 0.6 s before landing (68.17–68.77 s, 90 ticks) | 4% | 100% |
| Whole run (11924 ticks) | 40% | 62% |

Creep requirement (validity true during the slow creep): **not met** for the holding arm. The earlier analysis measured the same joint behaviour: left-arm joint speed median about 0.26 rad/s with peaks near 5 rad/s, acceleration median about 1 rad/s². Proposed thresholds 0.1 rad/s and 1 rad/s² are therefore below the normal motion while holding. Decision for David: loosen the thresholds (for example, gate on a larger speed), or drop the flag as a creep test and keep it as a carry-only signal.

Creep-load causes already ruled out (earlier pass): arm jitter inertia (median 0.02 N, from M·qddot) and the servo velocity term (about −0.1 N). Not yet checked: the sag correction (about 0.2–0.3 N, estimated) and the no-moment assumption in the estimate.

## Item 3 (blocked-cue test)

`experiments/landing_cue_test.py`: 4 of 4 PASS (run before the suite; the suite also runs it). Test added to `experiments/run_tests.sh`.

## Item 1 (stop tolerances)

Committed 1f64f8d. Classes: pick OVER is a transit move (15 mm); pick DOWN and pick IN stay pick approach (5 mm). M361 dated 2026-11-30 note records the decision and that the accepted stops of about 3 mm are wanted.

## Technical block

- Commits (local, not pushed): 1f64f8d (item 1), e136904 (item 2, M362), c1ada3a (item 3), 2e6d70a (item 4, M363), 83d0d4d (progress entry: suite started).
- Files changed in item 4 (2e6d70a): `src/task_config.py` (`landing_ramp_out_s` 0.3, PROPOSAL, adopted), `src/held_mass_ramp.py` (`set_target(..., dur=None)`), `src/mpvi_modules.py` (landing hook uses `landing_ramp_out_s`), `experiments/drop_trace.py` (`--landing-ramp-out-s`, `track_err_j1..7` columns), `docs/mpvi_decisions.md` (M363).
- Default unchanged for other ramps: `held_mass_ramp_s` 1.0 s.
- Proposal values (for David): `held_load_valid_speed_rad_s` 0.1, `held_load_valid_acc_rad_s2` 1.0, `landing_ramp_out_s` 0.3, plus the item 1 tolerances (15 mm transit, 5 mm pick) and the landing values listed in M357–M361.
- Not changed: gripper stop keys, the sag cap, the load estimate, the landing cue settings.
- Nothing pushed.

## Item 5: full suite (on 2e6d70a)

- Command (detached tmux session `suite_main`): `SKIP="face_test" bash experiments/run_tests.sh main_2e6d70a_20261130_2130`. Wrapper log `data/logs/suite_main_2e6d70a_20261130_2130.log`; summary `data/logs/suite_main_2e6d70a_20261130_2130_summary.txt` (ALL_DONE at the end). Started 21:30, ended about 00:09 (2 h 39 min, longer than the one-hour estimate).
- Result: 72 tests run, 69 passed, 3 failed. `face_test` is not in `run_tests.sh`, so nothing was skipped by name.
- Compared with report 20261129_1920 (7 failures, all pre-existing):

| Test | Result now | Category | Note |
|---|---|---|---|
| stance_select_test | exit 1, 10 of 12 checks | (b) | Two checks fail: "with the obstacle the algorithm picks a higher pedestal" (obstacle) and "the creep-in sweep" (creep-in). Both are the overlay-deletion cases. The reference's OpenGL EGL error no longer happens; the test now runs to the end. |
| transit_clearance_test | exit 1, 26 of 27 checks | (b) | Same check as the reference run: "the chosen spot's own carry is clear and it is one of the ranked spots of the baseline". |
| mpvi_text_test | exit 1, 6 of 12 checks | (c) | `LLMCacheMiss`: the stored VLM replies do not match the current scene (the reference run had 11 checks; the new twelfth check, "the stored replies match the current scene", fails). Cached replies not yet re-recorded. |

- No new failures (category d).
- Back to passing since the reference run: target_mode_test (16/16, was 9/16), full_check_test (31/31, was 30/31), stance_select_moved_test (9/9, was an IndexError), and cc_mode_tests (39/39).
- Not in this run: `elbow_guard_test` was in the reference report's failure list but is not in `run_tests.sh` now, so it did not run. Whether it should be back in the list is a question for you.
- `landing_cue_test` (new) passed 4/4 in the suite. `held_mass_ramp_test` passed.
- Suite run on 2e6d70a. The only later code change is the comment in `src/task_config.py` (0.4 mm to 0.6 mm); it does not change behaviour.
