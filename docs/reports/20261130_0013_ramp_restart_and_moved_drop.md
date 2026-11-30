# Ramp restart in the target-mode test, and the moved-layout drop (2026-11-30)

Branch `main`, local. Nothing pushed. Read-only work: the only repo changes are this report and the earlier M121 wording commit `a941c13`. Throwaway wrappers, traces and logs are in the scratchpad (outside the repo). The test's own output files were backed up and restored, so the failing run's report is the one on disk.

Written for: David (diagnosis of the ramp restart, and the status of the moved-layout drop).

## Plain-language summary

**A. The ramp restart is in the loop, not in the test.** When the source sends no new arm command on a tick, the loop re-sends the last arm target on that tick with a ramp length of one tick (5 physics steps). The loop starts a new ramp on every arm command, even when the target has not changed. So with the command bridge **off**, every interpolated ramp is cut to its first 5 steps (20% of a 25-step ramp), on every tick. With the command bridge **on** (the default since 2026-10-29, M193), the bridge sends its own 15-step commands and each ramp finishes before the next command. Recorded demonstrations made with the bridge on are not affected. Demonstrations made with the bridge off would be, and I have not checked whether any saved recordings used it.

**B. The moved-layout drop did not reproduce in three later runs.** The failing run and the later runs chose different stances: the failing run chose one at pedestal height 0.078, and the later runs at about 0.133. The sampler's random seed differs from run to run, but pinning the failing run's seed did not reproduce its stance, so the seed is not the whole story. The one difference I can see in the failing run is in its first candidate's full check: 0.10 s, against 27–33 s for every other candidate in the other runs. I have not explained that. The cause of the drop is not established.

## A. The ramp restart

### What the loop does

- `src/control_loop.py` line 1233 (`apply_cmd(hcmd)`) is the **hold re-send**. It runs on any tick where `arms_now` is false and `sag_held` is set. It re-sends the last source target with `period_steps` set to `steps_per_frame` (5).
- `apply_cmd` (src/control_loop.py ~622) sets `ramp_from`, `ramp_k = 0` and `ramp_len = period_steps` for every actuator in any arms command, whether or not the target changed.
- Result: the source's ramp (25 steps for a 30 Hz source) is replaced by a 5-step ramp on the next tick, to the same target. The ramp reaches the target after 5 steps and then holds.

### Evidence

Traced with a profiler hook outside the repo, `apply_cmd` calls logged per tick:

| run | bridge | source calls | hold re-sends | source ramps cut | delivered before the cut |
|---|---|---|---|---|---|
| target_mode_test ramp (one command, 30 Hz) | off, sag off | 2 | 82 | 1 | 20% (5 of 25 steps) |
| scripted held run, 30 Hz, alternating targets, sag on | off | 87 | 377 | 87 of 87 | 20%, every time |
| scripted held run, same source | on (default) | 0 | 0 | 0 | the bridge's 15-step commands complete in 154 of 154 cases (100%) |
| policy stream (`policy_stream_test`, variant A, 3 s, sag on) | on (default) | 0 | 0 | 0 | the bridge's 15-step commands complete in 157 of 157 cases (100%) |

The policy stream's commands come through the bridge (`bridge_update` line 774), not the hold branch, so with the default setting nothing is cut in normal running.

### Conclusion

- **Bug or design gap in the loop, not an extra command from the test.** The test sends one command per 30 Hz tick, as intended. The loop's hold re-send restarts the ramp, and `apply_cmd` treats an unchanged target as a new ramp.
- **Affected:** any run with the bridge off and a source slower than the 150 Hz tick, which includes the target_mode_test ramp cases. The test's own ramp checks fail for this reason (the earlier 9 of 16).
- **Not affected:** runs with the bridge on, which is the default.
- **Recorded demonstrations:** those made with the bridge on are not affected. Those made with the bridge off would have ramps cut to one tick. I have not checked which saved recordings used the bridge off.

### Proposed fixes (not applied; need David's decision)

1. In `apply_cmd`, do not restart a ramp for an actuator whose target did not change (the hold re-send then keeps the source's ramp). This changes the behaviour of every bridge-off run. **Needs David's decision.**
2. Or keep the hold re-send and have it continue the running ramp rather than restart it. Same scope. **Needs David's decision.**
3. Whichever is chosen, re-check the target_mode_test ramp checks, and check whether any bridge-off demonstrations need re-recording.

## B. The moved-layout drop

### What the failing run showed (log `data/logs/stance_select_moved_20261129_2301.log`, outcome PLAN_FAILED)

- Chosen stance: candidate 3 of the sampler, (0.974, 1.079), pedestal 0.078, 209 mm from the default stance in x. Sampler seed 4071112586.
- Segment 4 (place), attempt 1: the DOWN move did not reach its waypoint within 9.0 s (6.7 mm and 1.1° short). The orchestrator then sent the arm to its zombie pose and retried.
- Segment 4, attempt 2: the DOWN move started at 96.74 s. At 97.01 s the drop monitor saw finger opening 33.9 mm, against 37.6 mm held, and reported the beaker not held. The OPEN step comes after DOWN, so the opening narrowed before any open command was sent: the beaker slipped during the lowering, or the grip changed for another reason.
- The failing log does not record the gripper command or the fingertip forces, so slip against a command cannot be separated with this log.

### What the later runs showed

| run | sampler seed | chosen stance (pedestal) | outcome | ticks |
|---|---|---|---|---|
| failing test run (23:01) | 4071112586 | (0.974, 1.079) (0.078) | PLAN_FAILED at place | 14,343 |
| trace rerun (my runner, no test steps) | 650575485 | (0.719, 1.148) (0.133) | SUCCESS | 11,899 |
| `stance_select_moved_test` rerun (00:08) | 650575485 | (0.719, 1.148) (0.133) | 9 of 9 checks pass, exit 0 | 11,840 |
| trace with the failing run's sampler seed pinned | 4071112586 | the same candidates as the rerun (1: x 0.790, 2: x 0.719) | SUCCESS | 11,840 |
| default layout trace (my runner) | — | default stance | SUCCESS | 11,947 |

The default-layout trace and the moved-layout trace have the same grip timing, and the same carry: total beaker contact force about 17 N while held, beaker lifted to about 1.065 m, tilt at most about 2.5°, and the arm tracking error (largest joint error) about 0.13 rad at the place. There is no sign of slip in either.

### What I could and could not establish

- **The sampler seed is not the whole cause.** The seeded trace printed the failing run's seed, yet picked the rerun's candidates. Something else differs between processes. The failing run's first candidate failed its full check in 0.10 s, against 27–33 s for the same kind of check in every other run. That fast failure could be a different early check failing first, or a cached state in that process. I have not established which.
- **The place failure is real in that run**, and the evidence points to the lowering at the place (the DOWN move falling short, then the beaker narrowing in the grip during the second DOWN). It is not established what made the grip narrow.
- **Not reproduced**: three later runs with the same code and layout passed. So the test's pass rate on this layout is not known from one failure.

### Proposed next steps (need David's decision where marked)

1. **Decision:** whether to pin the stance-search seeds for this test (`FULLCHECK_CFG["seed_pin"]` and the sampler seed), so that runs are reproducible. Pinning hides the variation rather than explaining it.
2. Run `stance_select_moved_test` a few times (each about 5–6 minutes) to estimate how often the drop happens, with the drop monitor also logging the gripper command and the fingertip forces.
3. Add the gripper command and the fingertip contact forces to the drop monitor's log line, so that a slip can be told apart from a command.

## What was NOT changed

- No file in `src/`, `experiments/` or the tests was changed in this round, apart from the M121 wording (commit `a941c13`).
- The test's output files (`data/stance_select_moved_report.json` and the elbow log) were restored to the failing run's versions; the rerun's copies are in the scratchpad.
- Nothing was pushed.
- The throwaway wrappers, traces and logs are in the scratchpad, outside the repo.
- The moved-layout test was run twice more (one trace, one test rerun) and once with a pinned sampler seed; each run is listed in the table above.

## Technical block

- Hold re-send: `src/control_loop.py` line 1233, `apply_cmd(hcmd)`, under `if not arms_now and sag_held:`; `hcmd["period_steps"] = steps_per_frame` (5).
- Ramp start: `src/control_loop.py` ~622, `ramp_from[moved], ramp_k[moved], ramp_len[moved] = last_ctrl[moved], 0.0, cmd.get("period_steps", steps_per_frame)`. It runs for any arms command.
- Bridge command: `src/control_loop.py` line 774, `period_steps = bridge_every * steps_per_frame` (15).
- Sampler seed: `src/edge_sampling.py` lines 298 and 410, `seed = time.time_ns() % 2**32` when no seed is given. Full-check seed: `src/full_check.py` line 681, `cfg["seed_pin"]` if set, otherwise the clock. `FULLCHECK_CFG["seed_pin"]` is `None`.
- Traces: `scratchpad/ramp/apply_trace.py`, `scratchpad/ramp/runner.py` (logs `scratchpad/ramp/*_calls.json`); `scratchpad/drop/drop_trace.py`, `drop_trace_seeded.py` (CSVs `scratchpad/drop/moved.csv`, `default.csv`, `seeded.csv`).
- Logs: `data/logs/stance_select_moved_20261129_2301.log` (failing run), `scratchpad/drop/moved_test_rerun.log` (rerun). The first trace attempt was killed by my 580 s timeout at 33 s sim time (`scratchpad/drop/moved_run_killed_at_580s.log`); it was rerun without the timeout.
