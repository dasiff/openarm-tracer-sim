# Handoff: safety filter stall in seed 3 (sweeps do not clear the 0.5 mm line)

Written 2026-12-17 13:32 for: the next session that takes up this fix.
Status: diagnosis only. The only code change in this line of work is logging (sweep_log). The M864 wrist exemption is committed locally (0501d51a) and not pushed. Design questions are open for David (section 7).

## 1. The problem in one paragraph

Seed 3, true base (M863), `experiments/pipeline_pick_place_run.py --seed 3 --perception`. During the DOWN move the left forearm (links 5 and 6) is pressed onto the bench top. From t = 81.11 s the filter's sweeps (the resolver's push loop, capped at 10) do not get the forearm off the bench top below the 0.5 mm line. The shape re-check (SF-35) then fails and the filter sends HOLD (the last accepted pose) from 81.113 s to at least 83.6 s. The run ends in TIMEOUT. Seeds 1 and 2 succeed with the same code.

The remaining question is whether the sweeps should converge (more rounds, or one solve for all active pairs) or whether the forearm needs to be allowed closer to the bench top. The second question is a design question, so it belongs to David.

## 2. Current state

- Commits (local, not pushed; the push rule is in CLAUDE.md and memory `push-origin-only`):
  - 0501d51a: M864 (wrist, link 7, exempt from its own target object) with code, test and the decision row; progress entry.
  - WIP chain for the report and logs: 1b847631, a0c1eef8, 1b2b61aa, 96f811f9, 9416b0f2, c280bf29, fb65e914 (sweep_log, logging only), c0780abd, e591fd9a. Then this handoff's commit.
- Results with M864 (report `docs/reports/20261217_0048_wrist_target_exemption.md`, section 6):
  - seed 1: SUCCESS, place error 1.65 mm (was 4.8 mm)
  - seed 2: SUCCESS, place error 5.75 mm (was TIMEOUT at IN)
  - seed 3: TIMEOUT, DOWN stalls with the forearm on the bench top
- Step 5 (baselines `experiments/baselines/`, `data/cc_baseline/`) is not done. Pick outputs change by design (M864), so the byte check needs a decision on which outputs must stay byte-identical.
- Background capture run (in progress when this was written):
  - tmux session `seed3_capture2`, pid 1434949 at 13:32, no `.exit` file yet
  - log: `data/logs/pick_end_20261215/seed3_capture_20261217_1420.log` (exit file: same name + `.exit`)
  - output: `data/safety_filter/stall_views/sweep_capture.pkl` (5 bytes until the run finishes)
  - next: `render_series.py` writes `series_00_start.png`, `series_01_after_push_1.png` ... `series_10_after_push_10.png`, and `series_too_close_pairs.csv` in the same folder. Not yet run.

## 3. Scene and geometry

- Scene file: `chemistry_lab_combined.xml` (under `models/`), loaded by `experiments/experiments_loader.load()` (returns model, data).
- Bench top geom `bench_top`: centre (0, 0, 0.9) m, half size (2.2, 0.8, 0.06) m, so the top face is at z = 0.96 m. Read the geom only after `set_pose` and `mj_forward`; an earlier read before forward gave a wrong 0.06 m height.
- Beaker: free joint; start (1.0, 0.66, 0.96) m from the episode log. At 81.5 s: beaker_x 0.9999, beaker_y 0.66, beaker_z 0.9598.
- Base: rests 0.1527 m above the floor (memory `base-height-settled`), not the XML's 0.22 m.
- Left arm joints: `openarm_left_joint1` ... `openarm_left_joint7`.
- Shape IDs in `data/safety_filter/robot_shapes.json`: `left_link1_2`, `left_link5_1`, `left_link5_2`, `left_link6`, `left_link7_1`, `left_palm_1`, and so on. World objects: `bench_top`, `beaker`, `head_tilt_bracket`, `head_bracket_plate`, `eagle_cam_body_box`. Recorded pair names are "a|b".

## 4. Timeline of the stall (run `run_20261217_123040`, seed 3)

From `data/safety_filter/stall_views/sweep_trace_seed3.txt` (one line per tick; the second line lists sweep_log entries `sweeps_done:pair:shortfall_mm`, with the entry after the last sweep last). Pre-push shortfall is `worst_shortfall` (kong_style.py:288 sets it before any push).

| t (s) | status | sweeps | pre-push worst (mm) | after last sweep (mm) |
|---|---|---|---|---|
| 81.000 | KONG_PUSH | 1 | 34.54 bench_top\|left_link5_2 | 0.493 bench_top\|left_link5_2 (pass) |
| 81.007-81.047 | KONG_PUSH | 1 | 34.2 -> 32.4 | 0.49-0.50, same pair (pass) |
| 81.053 | KONG_PUSH | 2 | 32.11 | 0.492 (pass) |
| 81.060 | KONG_PUSH | 4 | 31.81 | 0.496 (pass) |
| 81.067 | KONG_PUSH | 7 | 31.52 | 0.490 (pass) |
| 81.073 | KONG_PUSH | 10 (cap) | 31.23 | 0.492 head_tilt_bracket\|left_link1_2 (pass) |
| 81.080-81.107 | KONG_PUSH | 10 | 31.15 -> 30.87 | 0.454-0.485, pairs change (pass) |
| 81.113 | HOLD | 10 | 30.80 | 0.503 beaker\|left_link5_2 (fails the 0.5 mm line) |
| 81.120-81.160 | HOLD | 10 | 30.74 -> 30.44 | 0.515-0.686 beaker\|left_link5_2 and bench_top\|left_link6 |
| 81.167 | KONG_PUSH | 10 | 30.40 | 0.442 head_bracket_plate\|left_link1_2 (pass) |
| 81.173 onward | HOLD | 10 | 30.35 -> 30.2 | 0.669-0.679 bench_top\|left_link6, then frozen at 0.669 from about 81.22 s to 83.6 s |

What the table shows:

- The sweeps reduce the pre-push shortfall (about 39 mm at 80.9 s to about 30 mm at 81.2 s) but leave a residual that stays at or near the line. The 10-sweep cap is reached from 81.073 s.
- Status flips between KONG_PUSH and HOLD on successive ticks because the residual sits on the 0.5 mm line. The re-check (SF-35) is the only gate that changes.
- After 81.22 s the filter sends HOLD, which sends the last accepted pose, so the residual is constant (0.669 mm, bench_top|left_link6). Nothing changes until the run ends.
- The sweep entries at 81.073 s, in order (entry k = state before sweep k+1; the last entry = after the 10th sweep): bench_top|left_link5_2 31.2 mm; bench_top|left_link6 5.4 mm; then beaker|left_link5_2 12.8, 8.8, 6.4, 4.5, 2.2, 1.0 mm over sweeps 3 to 8 (the beaker pair is pushed repeatedly); bench_top|left_link5_1 0.535 at sweep 9, and head_tilt_bracket|left_link1_2 0.492 after the 10th sweep (the last entry).

Answer to "what are the too-close pairs at the end", as far as the existing data allows:

- The sweep log stores only the single worst pair at each step, not all pairs. So the full list of pairs at or over 0.5 mm is not in the existing data. The capture run (section 2) records every candidate pair with shortfall >= stop_m for each pose, and render_series.py writes them to the CSV.
- End of the 81.0 s push (the image `push_end_sent_t81.0_side.png`, one sweep, the tick that passes): the worst pair after the push is bench_top|left_link5_2 at 0.493 mm, just under 0.5 mm. No pair is at or over the line on that tick. This is a clean pass on that tick. It is not the stuck tick, so it does not show what fails at 81.11 s.
- End of the stuck sweeps (81.113 s, HOLD): the worst after 10 sweeps is beaker|left_link5_2 at 0.503 mm. Later HOLD ticks show bench_top|left_link6 at 0.669 mm, the constant value that stays for the rest of the run.

## 5. Mechanisms and code

Gap rule (`src/safety_filter/gap_rule.py`):
- `allowed_approach_speed = approach_per_s (30/s) x (gap - margin)` above the margin; `required_grow_speed` below it, capped at `max_grow_speed`.
- `required_gap_next(gap_last, margin, dt)` = gap_last - allowed x dt above the margin.
- `shortfall = max(0, required - gap_now)`.
- The reference gap is the gap at `self.last`, the last SENT (filtered) command (`tick.py` `_LazyGaps`; `shortfall` near tick.py:463). So shortfall is measured against the last sent pose, not the raw command.

Resolver tick (`src/safety_filter/kong_style.py`, docstring is the authority):
1. Pass-through if no pair needs action.
2. Jump guard: straight joint-space path from last to raw, sampled; shorten the step if a sample is under `tunnel_guard_min_gap_m`.
3. Sweeps, up to `RESOLVER["rounds"]` = 10 (M293/SF-31). Pairs with shortfall >= `stop_m` (0.5 mm, M293/SF-31), deepest first (`pair_order`). Each pair is re-measured at the current pose (skipped if under stop_m), then `_push_pair`: the push is shared between elbow and wrist for forearm contacts (`forearm_displacement`, SF-43), the hand moves for hand contacts, link lengths are restored (`restore_lengths`, SF-45), joints come from the Kong solver plus one Jacobian step. A pair that cannot be pushed (shoulder contact, or upper-arm contact below `min_lever_fraction`) goes to `_shorten` (12 halvings, fraction resolution 1/4096, SHORTEN_ZERO below 0.001).
4. Four checks on the final pose (SF-35): BRANCH_GUARD (a pushed arm's joint moves > 0.25 rad from last), SHAPE_RECHECK (`t.worst_value_discover(q) >= stop_m`), JOINT_LIMITS, ACCURACY (hand within 2 mm and 0.5 deg). Any failure -> HOLD (send `last`).
5. Status: KONG_PUSH, STEP_SHORTENED or PASS.

Important detail: SHAPE_RECHECK uses the same 0.5 mm line that the sweeps are trying to reach. The sweeps stop when no pair is at or over 0.5 mm (or at the cap), so a residual of 0.50 mm fails the re-check by 3 um. That is why the status flips.

Other modules:
- `src/safety_filter/touch.py`: `TARGET_PARTS = ("palm", "finger", "link7")` (M864 added link7). `pair_rule` gives Exempt when `robot.part in TARGET_PARTS and robot.arm in own.exempt_arms`.
- `src/safety_filter/braking.py`: `pairs(q, state)` builds the candidate list; `HAND_SHAPE_PARTS = ("palm","finger","link7","held")`; `_rule_of` goes through `pair_rule`, so TARGET_PARTS changes reach it.
- `src/safety_filter/link_rules.py`: categories shoulder (links 1, 2, shoulder mount), upper_arm (3, 4), forearm (5, 6), hand (7, palm, finger, held).
- `src/safety_filter/config.py`: RESOLVER (rounds 10, stop_m 0.0005, trigger_m 1e-6, closing_eps_m 1e-9), MARGINS (arm_world_m 0.01), GAP_RULE, GEOMETRY, BRAKING. PUSH_START_BEYOND_M 0.01, PUSH_STOP_BEYOND_M 0.02 (M288), PUSH_STOP_BEYOND_M_WORK 0.005 (Phase D fix 1, work surfaces).
- `src/safety_filter/resolver.py`: `FilterStatus` dataclass; `sweep_log` field added in fb65e914.
- `src/safety_filter_plugin.py`: `SafetyFilterPlugin.process(arm_targets, holding, current_targets, t, manip, held_names, target_objects)` -> `filter_step` -> `kong_style.step`. The recorder is in `__init__` (keys around lines 63-68) and `_record` writes `.npz` with t, raw, filtered, sent, status, reason, rounds, worst_pair, worst_gap, worst_shortfall, checked_gap, checked_pair, fraction, pairs_pushed/skipped/shortened, base, pedestal, q_meas, fingers, sweep_log.
- `src/task_config.py:937`: `SAFETY_FILTER_PLUGIN_CFG`.
- `src/geo_kin_self_collision_filter.py`: `SafetyFilter` class (exists; not reviewed in this session, so do not assume it is the one in use).

Hypotheses not yet tested:
- The sweeps move the pose along the push direction without converging, because each sweep re-measures pairs at the new pose and the push for one contact changes another (the beaker pair and bench_top|left_link6 alternate). A single joint solve over all active pairs would test this.
- The forearm pushes are UP for bench_top contacts (`push_directions_output.txt`), which is the expected escape direction. The beaker pair's push direction (back and toward the robot) is unreliable because the intermediate pose is unknown. The capture run should give it.
- The residual is at the re-check line, so a small change in the sweep stop criterion (for example, stopping at 0.5 mm minus a margin) would change the status. That changes a decided value (stop_m, M293/SF-31), so it needs David's decision.

## 6. Tools and data

Scripts (all in `data/safety_filter/stall_views/`, git-ignored by `data/safety_filter/*`):
- `stall_view.py`: renders the stuck pose (sent) and the raw command at 81.5 s, beaker from the episode log. Outputs `stall_sent_{side,close}.png`, `raw_command_{side,close}.png`.
- `push_before_after.py` (T_STALL = 81.0): `push_begin_raw_t81.0_{side,close}.png` (raw command) and `push_end_sent_t81.0_{side,close}.png` (after the one accepted push).
- `forearm_fk.py`: forward kinematics of the forearm height. The raw command would sink the forearm about 12 mm into the bench (geometry approximation). The filtered pose is about 38 mm higher at 81.5 s. No joint at a limit.
- `push_directions.py` (+ `push_directions_output.txt`): MuJoCo closest-point directions.
- `capture_sweeps.py`: observation wrapper. Monkeypatches `SafetyFilterPlugin.process` (signature `process(self, arm_targets, holding, current_targets, t=0.0, *a, **k)`; the call must pass t once) and `kong_style._sweep`. Snapshots the start and after each sweep (q for both arms, the candidate pairs with shortfall >= stop_m, base pose, pedestal) for 81.0-81.2 s. Output: `sweep_capture.pkl`. Run 1 crashed with `TypeError ... multiple values for argument 't'`; fixed.
- `render_series.py`: not yet run. One close view per pose (fixed camera on the start pose's forearm, dist 0.45, azim 120, elev -20). Writes `series_too_close_pairs.csv` with pair names (bench top, beaker, left link 5 capsule N (forearm), left link 6 (forearm, wrist end), left link 1 capsule 2 (upper arm), head_tilt_bracket, head_bracket_plate, eagle_cam_body_box).
- `sweep_trace_seed3.txt`: per-tick sweep_log lines 80.9-83.6 s.

Data:
- Recordings: `data/safety_filter/plugin_runs/run_20261217_123040.npz` (the stall run, status and sent identical to `run_20261217_003438.npz`, checked) and `run_20261217_003438.npz` (earlier run, before the sweep log).
- Episode logs: `data/pick_end_20261215/<run>/episode_log.csv` (sim_time, phase, base_x/y/yaw, pedestal_m, left_joint1..7, beaker_x/y/z, cmd_*). Perception: `perception_log.csv` (beaker estimate within 4 mm of sim truth).
- Logs: `data/logs/pick_end_20261215/` (capture run log above).

Experiments:
- `experiments/pipeline_pick_place_run.py --seed N --out DIR --perception` (true base is the default, M863).
- `experiments/pick_contact_debug.py`: read-only debug wrapper.
- `experiments/safety_filter_kong_style_test.py`: 35 of 35 checks pass (after logging changes).
- `experiments/safety_filter_touch_test.py`: includes `target_exemption()` (five checks for M864): exit 0.
- `experiments/run_capped.sh`: wrapper for heavy jobs (peak RSS to the log).

Docs:
- `docs/reports/20261217_0048_wrist_target_exemption.md`: the full report on M864, seeds, FK check (section 8), sweep trace (section 9), camera views (section 10).
- `docs/progress.md`: task entry for 2026-12-17.
- `docs/mpvi_decisions.md`: M293/SF-31 (rounds and stop_m), M384 (target exemption, amended by M864), M860 (success check), M862 (re-pick after drop), M863 (true base), M864 (wrist exemption), SF-26, SF-30, SF-35, SF-43, SF-45, SF-90, SF-93, M288. Read the rows before changing any value.
- `docs/design_plan.md` section 0: working rules (design decisions are David's).
- Paper facts only from `docs/mpvi_paper_excerpts.md` or the Appendix D prompts. Anything else is "not in excerpts, ask David".
- Memory: `feedback_config_not_hardcoded` (read speed limits from config), `feedback_neck_always_on` (never switch the neck off in tests), `feedback_memory_half_budget` (CAP_GB = measured peak RSS x 1.25 + 0.5 GB, never above 4 GB unless necessary), `base-height-settled`, `transit-baseline-65353d6`.

## 7. Decisions needed from David (do not decide these)

1. Sweeps should converge: raise the round count, or solve all active pairs in one step? This changes the resolver's behaviour and RESOLVER["rounds"] (SF-31). Design decision.
2. Whether the forearm may come closer than the 0.5 mm line to the bench top or to the target beaker. M864 covers the wrist only. This changes the exemption rules (M384, M864). Design decision.
3. The seed 3 DOWN stall itself: posture or stance change, a bench-top stop for the forearm, or a DOWN waypoint change (options listed in report section 4). Design decision.
4. Baselines: which pipeline outputs must stay byte-identical after M864 (bench `manual`, `teleop`, `policy` cannot reach M864 by grep; pick outputs change by design).
5. Pending from before: the `mpvi_pipeline_test` expectation update (needs David's OK); the "four doors" to "no-peeking rule" docstring rename.

Nothing in this list has been decided. Implementation details inside an agreed design are ours.

## 8. Next steps for the new session

1. Read `docs/progress.md`, `git status`, `git log --oneline -5`, check tmux (`dec14_A`, `dec14_B`, `dec14_prio` belong to others; do not touch them).
2. Check the capture run: `data/logs/pick_end_20261215/seed3_capture_20261217_1420.log.exit` exists, the log says `captured N poses`, and there is no Traceback. Then run `.venv/bin/python data/safety_filter/stall_views/render_series.py` with `MUJOCO_GL=egl` from the repo root (after `source .venv/bin/activate`).
3. Check that the capture run's status and sent match `run_20261217_123040` (no behaviour change from capture).
4. Read the series CSV: the list of too-close pairs at the start and after each of the 10 pushes, in mm. Report it to David with the image list ("original command" = `push_begin_raw_t81.0_*` and `raw_command_*`; "command with pushback" = `series_01`...`series_10`; "sent result" = `push_end_sent_t81.0_*` and `stall_sent_*`; "lengths corrected" has no separate image, it happens inside each push).
5. Wait for David's answers in section 7 before changing any design value. Work that does not depend on them can proceed (the capture analysis; a test that reproduces the 0.5 mm residual with a fixed pose; a read-only check of whether a single joint solve over all active pairs converges in the captured poses).
6. Use the standing rules: explicit `git add <paths>` (never `-A` or `.`), WIP commits for unfinished work, commits not pushes (push only when the fix is complete and reviewed), runs longer than a couple of minutes in tmux with a log under `data/logs/`, CAP_GB per memory `feedback_memory_half_budget`, no "Code generated by Claude" lines.

## 9. Things the next session should not assume

- The image `push_end_sent_t81.0_side.png` is the 81.0 s tick (one sweep), not the stuck tick. Its end residual is 0.493 mm, a pass. The stall is at 81.11 s and later.
- The sweep log holds only the worst pair per step. "Too-close pairs" need the capture run or the CSV.
- The earlier figure of 30 mm as a "residual" is the pre-push shortfall. The residual after the sweeps is 0.45 to 0.69 mm (section 4). Report section 9 says 0.58-0.67 for the HOLD period; the trace shows 0.50-0.69 across the HOLD ticks, with the constant 0.669 from 81.22 s.
- `run_20261217_123040` and `run_20261217_003438` have identical status and sent arrays (checked).
- Earlier analysis errors: the forearm hold was first called a work-surface push-stop, and the 30 mm was first called persistent after the push. Both were wrong (see report section 2 and 8).
