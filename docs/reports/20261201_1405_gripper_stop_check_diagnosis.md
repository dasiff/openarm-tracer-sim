# Gripper stop check: diagnosis of Case 1 (e4dbd5b held run) and Case 2 (gripper_force_test with the relax)

Date 2026-12-01. Read-only: no code or config changed; the only commit is this report and the progress note. Nothing pushed. Scratch harnesses, traces and logs are in /home/vboxuser/scratch/4d5f/ (outside the repo). The scratch worktree at e4dbd5b was removed after use.

## Summary

- The shared stop test is `stall_done` (src/open_catch.py). It says a finger has stopped when its speed is below 2 mm/s for 0.3 s; for an open it also needs the fingers within 3 mm of fully open.
- The scripted routine's close and open steps (src/mpvi_modules.py) use that test with a timeout (5.0 s closing, 4.0 s opening). The timeout is measured from the step's start, so time the routine is paused counts against it.
- **Case 1 reproduces at e4dbd5b** (PLAN_FAILED, "did not stop within 20.5 s"). It does not reproduce on current main (both the perturbed and the ablation runs succeed). The mechanism: the weighing helper paused the routine for about 20 s, because its lift-off search ran to its 1 kg cap without finding a lift-off. The fingers were still moving when the pause began, so the first check after the pause had no still window and the elapsed time was already past 5 s. The ablation's fingers were still when the pause began, so it passed. The first differing input is at tick 61.4067 s.
- **Case 2 is a different mechanism.** `gripper_force_test` has no stop check or timeout of its own; its timeline is time-based and it counts closings. With the relax on, the relax starts at the first release (57.93 s) and never ends in that episode. The closing counter stays at 1 for the free-beaker episode, while with the relax off it reaches 3. The gripper's own closings (2 N at 58.55 s) happen at the same ticks in both runs. The cause of the counter stall is not established by these traces.
- **Shared?** Case 1 and Case 2 share the `stall_done` function, not the timeout branch nor the mechanism. Case 1's failure is a timeout branch that counts paused time. Case 2 has no timeout branch involved.
- **VLA:** the scripted timeout is only in the scripted routine. The control loop's own stop waits (the open catch and the sag reset) have no timeout, so a VLA would hang rather than fail there. The weighing pause applies to any source.

## Part 1: the check, its timeouts, and its users

| # | Where (file, function) | Reads | Thresholds (config) | Timeout | Who uses the answer | Scope |
|---|---|---|---|---|---|---|
| 1 | src/open_catch.py `stall_done(travel, speed, still, t, closing, cfg, open_g)` | finger joint 1 position (travel) and speed `|qvel|`; the still time from the previous call | `stall_speed_m_s` 0.002 m/s and `stall_dwell_s` 0.3 s (PICK_PLACE_CFG); for an open also `open_reached_margin_m` 0.003 m against `open_g` 0.044 m | none (returns done or not) | (a) scripted close and open steps; (b) OpenCatch 'opening' state (src/open_catch.py `OpenCatch.step`); (c) SagLayer.track_open (src/sag_layer.py) | the function is shared; its callers (b) and (c) run in the control loop for every source |
| 2 | src/mpvi_modules.py, step_inner, kind "close"/"open" (lines ~574–598 at main) | the result of #1; elapsed time `el = t − S["t0"]` (S["t0"] set at the step's first tick) | `close_min_s` 1.0 s; `held_travel_range_m` (0.003, 0.040) m on close; `close_timeout_s` 5.0 s; `open_timeout_s` 4.0 s | fails with "<STEP>: the gripper did not stop within X s" when `el > close_timeout_s` (closing) or `> open_timeout_s` (opening) and the stop test has not passed | the scripted pick and place (the routine's next step) | scripted routine only |
| 3 | src/mpvi_modules.py, close branch, message "CLOSE: the gripper did not close (finger travel ...)" | finger travel at the stop | `held_travel_range_m` | fails at once | scripted routine | scripted routine only |
| 4 | src/mock_policy.py (lines ~224–236) | its own copy of the close and open checks | `close_timeout_s`, `open_timeout_s`, `stall_speed_m_s` | same messages | mock policy used in tests | test stand-in only |
| 5 | src/weigh_helper.py (`on_trigger`, `_weighing`) via src/control_loop.py (weigh pause) | the holding verdict, the pad's still verdict, the pad's rise | lift-off rate 0.5 N/s, rise 0.3 mm, cap 1.00 kg (PICK_PLACE_CFG liftoff_*); the pause lasts until the lift-off or the cap | pauses the source (the scripted routine is not stepped) until lift-off or cap | every source (the gate holds it) | control loop; it freezes the scripted routine's clock but not its timeouts |
| 6 | experiments/episode_test_sources.py `make_grasp_force_stage` (used by experiments/gripper_force_test.py) | nothing from the gripper; a fixed timeline (move 6 s, settle 1 s, closing 3 s, opening 2 s per force) | none | the episode ends at `timeout_after_handoff` 25 s (test setting) | the test only | test only; no stop check |

Scope of the timeouts: #2 and #3 are the scripted routine only. A VLA's open goes through #1 in the open catch (no timeout) and #1 in the sag reset (no timeout).

## Part 2: Case 1, the held run at e4dbd5b

Runs (both at commit e4dbd5b in a scratch worktree, removed afterwards; the scene and the seeds are those of docs/reports/20261124_2300_stage2_final_rerun_stopped.md):
- Perturbed (deliberate model error, `climb_perturb_diag.py run --perturb --correction on`): PLAN_FAILED, "CLOSE: the gripper did not stop within 20.5 s" at 81.78 s (CLOSE at 61.32 s). Reproduced.
- Ablation (`held_offset_ablation.py`): SUCCESS.

Current main, same runs and shim: perturbed SUCCESS and ablation SUCCESS. Case 1 does not reproduce on main.

Stop-check calls per tick (the instrumented shim logs every call of `stall_done`; speed in mm/s; "still in/out" = the still-since time before and after the call):

| t (s) | Perturbed (fails) speed, still, done | Ablation (passes) speed, still, done | Note |
|---|---|---|---|
| 61.3733 | 1.74, still out 61.3733 | 1.73, still out 61.3733 | same |
| 61.3800 | 38.02, still reset | 12.15, still reset | both reset |
| 61.4000 | 3.72 | 3.07 | both moving |
| **61.4067** | **3.51, no still** | **0.96, still starts (61.4067)** | **first differing stop-test input** |
| 61.4133 | 12.73 (rebound), no still | 0.34, still in 61.4067 | pert fingers rebound |
| 61.42 | pause starts (routine not stepped; trace label blank) | pause starts (same) | both pauses |
| 81.7467 | not called | speed 0.06, still in 61.4067 kept, **done True**, advance | ablation passes on resume |
| 81.78 | speed 0.13, still starts (81.78), **done False**; elapsed 20.46 s > 5.0 s, so **FAIL** | not reached | perturbed fails on resume |

Why the outcomes differ. Both runs paused at the same moment (61.42 s), for the same reason: the weighing helper found no lift-off up to its 1 kg cap ("[weigh] left: no lift-off up to the cap 1.00 kg: the held mass is set to 0", in both logs). The pause lasted from 61.42 s to 81.75 s in both. The step's clock was never paused, so its elapsed time at resume was 20.4 s in both. What differed was the still window at the start of the pause: the ablation's fingers were still (0.34 mm/s, still since 61.4067 s), so the dwell was already satisfied at resume and the step advanced; the perturbed fingers had rebounded to 12.7 mm/s (at 61.4133 s), so no still window was open, and the first check after resume found the dwell not yet reached while the elapsed time was already past the 5.0 s timeout.

Control runs on main (same shim, both succeed): the weighing helper found the lift-off at tick 9490 (63.3 s, pad rise 0.31 mm at 0.127 kg), so the pause was short (61.48 s to 64.67 s, 3.2 s). The fingers had been still since 61.44 s before the pause, so the first call after the pause passed the dwell and the timeout did not apply.

The branch that fires: src/mpvi_modules.py `elif el > close_timeout_s` is reached only when the first branch (`el >= close_min_s and done_stalled`) is false, so the timeout fires on the first evaluation after the pause if the dwell has not yet been met.

## Part 3: Case 2, gripper_force_test with the relax on and off

What the test does (experiments/gripper_force_test.py, using `make_grasp_force_stage`): two episodes. Episode 1 (the beaker welded to the bench) measures three closings. Episode 2 (the free beaker) is the one that fails. In each episode the stage runs a fixed timeline: move to the grasp pose, settle 1 s, then for each force a closing (3 s) and an opening (2 s). A closing's contact forces are summarised when the next opening starts (the results counter goes up by one). The stage does not wait on finger state; the test's episode ends at 25 s after handoff. The test expects three results ("three closings measured").

Harness (scratch, src untouched): `gf_instr.py` runs the unchanged test file, with `RELEASE_RELAX_CFG["enabled"]` set to off for the off run only, and logs each tick's timeline position, finger travel and grip command, the relax state, and every `stall_done` call.

Free-beaker episode, relax on vs off (time s; the timeline labels are the stage's clock):

| t (s) | Relax off | Relax on |
|---|---|---|
| 53.54 | closing 1.0 N starts | same |
| 56.54 | opening segment; grip command 0 (still closed on the beaker) | same |
| 57.93 | gripper opens (grip command 0.044) | same; **relax starts (0 to 1)** |
| 58.55 | closing 2.0 N: grip command 0, fingers 38.2 mm by 58.6 s | same |
| 61.54 | opening segment starts (results counter goes to 2) | opening segment label at 62.01 s; results counter **stays at 1** |
| 62.93 / 63.40 | gripper opens (grip command 0.044) | gripper opens at 63.40 s |
| 63.54 | closing (no force) | same |
| 66.54 | opening segment (results 3) | results still 1 |
| 71.53 | episode ends (results 3) | episode ends at the 25 s timeout, results 1; **relax still on, never ends** |

Stop-test calls in the relax-on episode: caught openings at 63.39 s and 68.26 s (done True after the fingers had stopped open for 0.3 s). Relax transitions: one, 0 to 1 at 57.93 s; none back to 0 (no different arm command from the stage ended it). The stage's output was a command on every tick in both runs (the stage was never paused).

Where it stalls. The stop test does not time out in Case 2 and produces no timeout message: the open catch's stop waits both pass (63.39 s and 68.26 s). The visible difference is the results counter: with the relax on it stays at 1 after the second opening. What the counter needs (the stage's opening segment's first tick after a closing) is not logged per tick by the harness, so I cannot say from these traces why the second opening's sampling is lost. The first measured difference is the timing of that opening (relax on 62.01 s segment label and 63.40 s gripper open; relax off 61.54 s and 62.93 s).

## Part 4: same cause?

- Case 1 and Case 2 share the function `stall_done`, and both involve the open catch and the weighing pause in the loop. They do not share the failing mechanism: Case 1 is the scripted close step's timeout counting paused time (the failure message is that timeout's); Case 2 has no timeout and its failing count is the stage's closing counter.
- brkX (Nov 16): the log shows `CLOSE` at 61.41 s and "did not stop within 5.0 s" at 66.41 s, exactly 5.0 s later, with no pause recorded in the log. The tick data is not in data/braking_episode (there is no brkX folder; only brkF, brkG, brkH, brkI, brkJ and the others), so it cannot be compared tick by tick. It shows the same timeout branch and the same message, so it may be the same branch as Case 1, but its cause is not established here (a pause would have inflated the elapsed time, and the log shows none). It is not the same as Case 2.

## PROPOSALS (not applied)

- P1 (scripted routine only, src/mpvi_modules.py): do not count paused time against the close and open timeouts; restart `S["t0"]` (or the stop test's still state) when the routine resumes after a pause. Effect: Case 1 would not fail at resume. Decision for David.
- P2 (scripted routine only): after a pause, require the stop dwell to be met from resume before any timeout check. Same effect, smaller change. Decision for David.
- P3 (control loop, every source): give the open catch's 'opening' wait a bounded time with a clear failure message, so a source whose open never stops fails instead of hanging (VLA case). Decision for David.
- P4 (Case 2, the relax): end the relax when the gripper's opening completes, or when a source's next command arrives, whichever is first; the free-beaker episode shows the relax can stay on for the rest of an episode. Decision for David, together with the test.
  Amendment (2026-12-12, David's overnight brief): P4 is BUILT and is the gripper close end only, not 'when the opening completes'. Code checked 2026-12-13: src/release_relax.py and src/control_loop.py:1276 to 1286 match M364 as amended 2026-12-01 (item 4). See the P4 row (o) in docs/design_plan.md section 15 and the M364 note.
- P5 (Case 2, diagnosis): log the stage's results counter and its opening-segment entry per tick in the test harness before deciding anything further.

## What was not done

- No code or config change; no fix for Case 1 or Case 2.
- gripper_force_test was not changed (the brief forbids it).
- brkX could not be reproduced (no tick data).
- Case 2's counter stall is not explained by the traces collected.
- Nothing pushed.

## Commit

This report and the progress note only.
