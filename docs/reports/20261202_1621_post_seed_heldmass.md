# The post at 2.46 mm, seed 811929025 finds no stance, held-mass records cleared per episode

Date 2026-12-02 (runs 16:10 to 16:19). Commits local only; nothing pushed.
Commits: `8afdbaf` (Part 1, transit test logging only), `d1b0283` (Part 3, M378), and this report with its progress entry (next commit).

Part 1 and Part 2 are read-only: no source change, no new seed, no change to any config value. Part 1 used one re-run of `experiments/transit_clearance_test.py` with extra logging, as allowed.

## Part 1. The post (transit_clearance_test): why the arm came within 2.46 mm

**Verdict: the safety filter was off.** Nothing braked, and no filter rule let the arm through. The scripted routine has no run-time check of the carry path against obstacles, so the post was never avoided.

Evidence:
- `src/control_loop.py:177`: `"safety_filter_mode": "off"` is the default. `src/control_loop.py:660` skips the filter when the mode is `"off"`. `experiments/transit_clearance_test.py`, `experiments/sampler_scene.py` and `src/episode_runner.py` do not set the mode (grep). The episode log `data/logs/transit_episode_20261202_161808.log` has no filter lines.
- The post is in the episode's MuJoCo model (`post_hook`), so the watched distance is real. Post: cylinder `carry_post`, radius 30 mm, height 240 mm, 60 mm off the straight carry line, inside the carry slice.
- Whether the post was in the filter's world model: not applicable, the filter was off.
- Braking timing and stopping numbers: not applicable, no braking happened.

Timeline (run log `data/logs/transit_episode_20261202_161808.log`; test output `data/logs/post_transit_20261202_1610.log`):

| t (s) | Event |
|---|---|
| 49.83 | Pick OVER (transit, 4.3 s planned) |
| 54.11 | Pick DOWN (3.7 s) |
| 57.78 | Pick IN (3.0 s) |
| 60.99 | Pick CLOSE |
| 62.00 | Pick UP (transit) starts (2.7 s planned); later it stops 4.4 mm short and is accepted under the 15 mm stop tolerance |
| 67.38 | Place OVER starts (2.7 s planned, joint arc 0.69 rad). Segment 4/4 of the plan is running |
| **68.75** | **Closest approach: 2.46 mm (margin 10 mm). Geom `task_beaker_wall_35`, body `task_beaker` (the held beaker). Orchestrator: segments 1 to 3 done, 4 running** |
| 70.13 | Carry slice monitor warns: forearm 158 mm outside the carry slice, margin 120 mm. **Logged only** |
| 70.13 | Place DOWN starts |
| 71.45 | Place DOWN: LANDED (load cue). Release (open) |
| 72.46 | LIFT, 2.5 s |
| 74.93 | BACK |
| 76.31 | HOME, 4.2 s |
| 82.00 | Plan finished, arms at home |

The closest approach (68.75 s) is 1.37 s into the place OVER move, before the carry slice warning (70.13 s). The warning is logged only.

Test result: outcome SUCCESS, but the closest approach (2.46 mm) is under the margin (10 mm), so the behaviour check FAILS (15 of 16 pass, exit 1). The earlier 0452 run had aborted on the `dt` NameError (fixed in `aa2ce12`), so it did not reach the place; this is the first complete run with the post, and the geom is now identified. In the 0452 run, 21.3 s was the time of its closest approach (51.5 mm), not an abort time (see `docs/reports/20261202_1600_determinism_fixes_transit_abort.md`).

## Part 2. Seed 811929025 finds no stance

Record: `data/logs/sampler_records/sampler_det_run_811929025_20261202_143645_440575.json` (R3, PLAN4, normal full check). Candidate numbers below are draw numbers in that record; they match the "candidate N" lines of the dry run.

### Rejections by check

Draws: 54. Body and path-in gate: 4 rejected, 50 reach the full check.

| Stage | Check | Count | Detail |
|---|---|---|---|
| Gate | finger vs hotplate top plate | 1 | draw 1, −6.5 mm (collision) |
| Gate | body_link0 vs bench_top | 2 | draws 2 and 3, −4.0 and −1.5 mm |
| Gate | path-in (`path_in_clear_at`) | 1 | margins 1 cm, heading 1° |
| Full check | passes | 4 | draws 1, 9, 28, 48 |
| Full check | `home_clearance` (arms at home < 40 mm) | 16 | beaker walls 10 (`task_beaker_wall_15` ×3, `_7` ×2, `_11`, `_14`, `_16`, `_20`, `_47`), hotplate base 3, hotplate top plate 2, bench_top 1 |
| Full check | `ik` (task 1 pick: no collision-free solution) | 10 | grasp point 2 ×9, standoff point 1 ×1 |
| Full check | `place_angle_window` (task 3 place) | 8 | no hand turn reaches every place stop within tolerance and passes collision |
| Full check | `occlusion` (eagle view hides a target) | 7 | 5.8 to 47.3 % of the beaker hidden |
| Full check | `placed_beaker` (arms at home vs beaker on hotplate) | 2 | −7 and 5 mm |
| Full check | `body` (body_link0 vs bench_top at stance y−1) | 2 | |
| Full check | `view` (beaker corner 3.2 % from image edge, limit 10 %) | 1 | |
| Dry run | `pick OVER`, `pick IN` (not reached) | 4 | see per-candidate table |

Full check: 4 pass + 46 fail = 50. Dry run: 4 run, 0 pass. Stop: "no candidate passed both the full check and the dry-run (50 candidates)".

### Trial-run (dry-run) tolerances vs real-run stop tolerances

Dry run: `src/trajectory_dryrun.py:116` accepts a waypoint only within `PICK_PLACE_CFG` `tol_m` 3 mm and `tol_rad` 2°, settled. It has no stop acceptance and no blend. Its timeout is `timeout_factor` 3.0 × T + `timeout_extra_s` 6.0 (line 83), the same as the real run.

Real run: `src/mpvi_modules.py` arrival at line 565 (same 3 mm, 2°, settle), blend just above it, stop acceptance from line 576 (tolerance chosen at line 579). The class is set by `move_class` (`src/mpvi_modules.py:350`):

| Move kind | Dry run | Real run: arrival | Real run: stop acceptance (hand stopped) | Config (`src/task_config.py`) |
|---|---|---|---|---|
| Pick OVER (transit) | 3 mm | 3 mm, 2°, settle | within **15 mm**, angle < 2° | `stop_tol_transit_m` 0.015 (line 449) |
| Pick DOWN, IN ("pick") | 3 mm | 3 mm | within **5 mm** | `stop_tol_pick_m` 0.005 (line 450) |
| Transit: LIFT, BACK, HOME, UP (both skills), place OVER | 3 mm | 3 mm | within 15 mm | `stop_tol_transit_m` |
| Place DOWN | 3 mm | landing cues (load drops 70 % for 0.2 s, or hand blocked), no distance | none | `place_down_tol_m` 5 mm is **read by no code** (grep) |
| Any move followed by another move | 3 mm, no blend | advances at the end of its time law if within **20 mm** (`blend_radius_m` 0.020, line 447) | | |

Stop acceptance also needs the hand stopped for `stop_dwell_s` 0.5 s, below `hand_stall_speed_m_s` 0.002 m/s (lines 451, 455). Those values, and the stop tolerances themselves, are marked PROPOSAL (M360) with the decision open for David. The real-run numbers depend on that decision.

So the dry run is stricter than the real run in three ways: no stop acceptance, no blend, and 3 mm everywhere.

### Per-candidate verdicts (1, 9, 28, 48): would they pass under real-run tolerances?

All four pass the full check. Only the dry run is in question. The dry run stops at the first failing move, so moves after it were never run.

| Draw | Pedestal (m) | Dry run (recorded) | Under real-run rules | Verdict |
|---|---|---|---|---|
| 1 | 0.0829 | pick OVER not reached, 3.14 mm (19.4 s) | OVER is transit: 3.14 mm is within the 20 mm blend, so it advances at the end of its time law; also within 15 mm if stopped | OVER passes. Rest of trial not evaluated |
| 9 | 0.1193 | pick OVER not reached, 8.77 mm (10.2 s) | 8.77 mm within the 20 mm blend (and within 15 mm if stopped) | OVER passes. Rest not evaluated |
| 28 | 0.1241 | OVER 0.83 mm ok, DOWN 1.15 mm ok, IN not reached, 3.60 mm (15.0 s) | IN is "pick" class: 3.60 mm is within 5 mm only if the hand stopped for 0.5 s at angle < 2°. The record does not show whether it stopped. IN is followed by CLOSE (not a move), so no blend | **Would pass the approach if the hand stopped; not determinable from the record** |
| 48 | 0.1020 | OVER 0.49 mm ok, DOWN 0.87 mm ok, IN not reached, 8.21 mm (15.7 s) | 8.21 mm is over 5 mm, so it fails even if stopped | **Fails under real-run rules** |

### The other 46 full-check failures: common reasons, and checks stricter than the real run

Most common reasons (counts from the table above):
1. `home_clearance` 16. Requirement: arms at home at least 40 mm from every object (`STANCE_REQUIREMENTS["home_min_clearance"]` 0.040, `src/task_config.py:260`; checked at `src/full_check.py:730` and `src/stance_checks.py:329`). **The real run has no 40 mm home-pose gate.** Grep: the value is read only by the sampler's checks and `src/home_clearance_map.py`. The real run's arm-versus-world margin is `arm_world_m` 10 mm (`src/safety_filter/config.py:35`), and that applies only with the filter on (off by default).
2. `place_angle_window` 8, and the place IK. The place stops are tested to 3 mm (`src/full_check.py:443` takes `PICK_PLACE_CFG["tol_m"]`; `:456` is `err <= tol_m`). **Stricter than the real run**: the real run accepts transit stops to 15 mm and has no distance rule for place DOWN.
3. `occlusion` 7. Rule: any pixel occlusion of a target counts (`src/full_check.py:13`). **The real run does not check occlusion**; the VLM uses the eagle camera, so a visibility need exists but its threshold is not in the real run. Question for David.
4. `view` 1 and the view part of the check: 10 % image margin (`STANCE_REQUIREMENTS["view_min_margin"]` 0.10, `src/task_config.py:263`, `src/eagle_view.py:50`). **The real run does not check it.** Question for David.
5. `ik` 10 (task 1 pick, grasp point 2 at [1.0, 0.66, 1.005] in 9 cases, standoff point 1 in 1): "no collision-free solution in any approach direction". This is a collision search, not a tolerance. Not checked against the real run's IK.
6. `placed_beaker` 2 and `body` 2. The first is the 40 mm home rule against a beaker on the hotplate (same as 1). The second is body_link0 vs bench_top with clearance 0.0, the same as the real run (not stricter).

Gate failures (4): finger vs top plate and body vs bench are collisions the real run would also hit. Path-in is not examined further.

## Proposals (PROPOSAL; none implemented; each is David's decision)

- **P1. Trial run uses the real run's move rules.** Stop acceptance by class (transit 15 mm, pick 5 mm, `stop_dwell_s`, `hand_stall_speed_m_s`), and the blend radius. Files: `src/trajectory_dryrun.py` `_move` (around line 116). Keys: `stop_tol_transit_m`, `stop_tol_pick_m`, `stop_dwell_s`, `hand_stall_speed_m_s`, `blend_radius_m`. Effect: draws 1 and 9 pass OVER, and draw 28 may pass.
- **P2. Full check IK and place window use the class tolerances** instead of the 3 mm `tol_m` (`src/full_check.py:443`–`:456`).
- **P3. Review `home_min_clearance` 40 mm** against the real run's 10 mm `arm_world_m`. Is 40 mm a sampler requirement the real run does not need? (A robot/physical parameter: David's call.) This is the largest single cause (16 of 46).
- **P4. Review the view margin (10 %) and the occlusion rule** against what the VLM actually needs.
- **P5. Seed 811929025 yields no stance.** `experiments/mpvi_text_test.py` pins it (M372). Pick another seed that yields a stance, or accept NO STANCE FOUND. David's choice.
- **P6. Confirm the stop tolerances** (M360 PROPOSALs: `stop_tol_transit_m`, `stop_tol_pick_m`, `stop_dwell_s`, `hand_stall_speed_m_s`, `hand_stall_dwell_s`). Both P1 and the real run depend on them.
- **P7. `place_down_tol_m`** (`src/task_config.py:468`) says it is the place DOWN settle distance, but no code reads it. Remove it or wire it. Not changed here.

## Part 3. Held-mass records cleared at the start of every episode (M378, DECIDED)

Change:
- `src/held_mass_ramp.py`: `clear_records()` calls `RAMP.clear()`.
- `src/episode_runner.py` `run_episode`: calls `clear_records()` before the task's reset (so the reset sees an empty `RAMP`).
- `experiments/held_mass_clear_test.py` (new): two episodes in one process on one model. Episode 1's reset writes a record and stops the episode with a marker exception (no simulation step). Episode 2's reset must see zero records at its start and write none.
- `experiments/run_tests.sh`: added after `held_mass_ramp_test`.
- `docs/mpvi_decisions.md`: row M378 (open for David: per-model keys instead of `id(model)`).

Checks for other users of the records: the held-mass setters (`set_target`, `set_replay_mass`) are used inside episodes (`src/mpvi_modules.py`, `src/control_loop.py`, `src/open_catch.py`, `src/mink_arm.py`) and in tests that do not call `run_episode` (`sag_layer_test`, `held_mass_ramp_test`, `bounce_diag_extract`, `pedestal_sweep_measure`, `open_catch_test`). No caller sets a record before `run_episode` for the episode it runs, so no existing caller loses a record. `moved_place_split_diag.py` calls the mink frame's `set_target`, which is a different function.

Results:

| Test | Result | Log |
|---|---|---|
| `experiments/held_mass_ramp_test.py` | RESULT: PASS, exit 0. 63 PASS lines, 0 FAIL (the 1600 report says 64; the count now is 63 PASS lines, the RESULT line says PASS) | `data/logs/p3_held_mass_20261202_1618.log` |
| `experiments/held_mass_clear_test.py` | PASS ALL, exit 0 (3 checks) | `data/logs/p3_clear_20261202_1618.log` |

## Test counts this session

| Test | Result |
|---|---|
| `transit_clearance_test` (re-run with logging, 16:10) | 15 of 16. The behaviour check FAILS: SUCCESS, closest 2.46 mm < 10 mm. Exit 1 |
| `held_mass_ramp_test` | RESULT: PASS, exit 0 |
| `held_mass_clear_test` | PASS ALL, exit 0 |

## Not done

- The full suite (not run, per the request). The baselines were not re-checked.
- Nothing pushed.
- The `id(model)` key fix beyond the per-episode clear (decision for David).
- Whether the post contact is acceptable or the carry plan changes (David's decision; the check still fails).
- P1 to P7 (proposals only).
- The sampler has no carry-path check (M371).

## David's decisions

1. Seed for `mpvi_text_test` (P5).
2. Whether the trial run should use the real run's move rules (P1), and whether the stop tolerances (P6) are confirmed.
3. The home-pose clearance of 40 mm (P3), the view margin and occlusion rule (P4).
4. Post contact: the 2.46 mm approach fails the check; accept, or change the carry plan or add a carry check to the sampler.
5. Per-model keys for the held-mass records (M378).
6. What to do with `place_down_tol_m` (P7).
