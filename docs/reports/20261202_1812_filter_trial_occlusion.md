# Filter on by default, trial run on the real run's rules, home clearance 20 mm, occlusion at 60 % visible, seed 811929025 re-checked (task 4d5f)

Date 2026-12-02 (runs 16:31 to 18:08). Commits local only; nothing pushed. No full suite run. One simulation at a time.
Previous report: docs/reports/20261202_1621_post_seed_heldmass.md.

## Plain-language summary

- **The safety filter is on by default now** (`safety_filter_mode` "on" in the control loop's defaults, decision M379). The filter is the layer that pushes arm parts away from obstacles, or stops the arm, before a command reaches the robot.
- **The stop rules are decided** (M360): a move that stops close to its target counts as arrived: 15 mm for open-air moves, 5 mm for the precise pick moves (DOWN, IN); a hand that stays still for 0.5 s is "stopped"; a stop outside tolerance for 2.0 s is a stall; blend radius 20 mm.
- **The trial run and the full check now use the real run's rules** (M380). They read the same config keys through one module, `src/move_rules.py`, so they cannot drift apart. Before this change the trial run used a flat 3 mm test with no stop acceptance, which was stricter than the real run.
- **Home clearance** (how far the arms at rest must stay from objects) is computed from two settings: the safety filter's 10 mm arm-to-world margin plus the 10 mm stopping error of the base, so 20 mm, down from 40 mm (M381).
- **Occlusion**: an object counts as visible when at least 60 % of it is visible in the eagle camera image (M382, provisional). Before, the robot could hide at most 5 % of the beaker and 20 % of the hotplate.
- **`place_down_tol_m` is removed** (M383): nothing read it.
- **Seed 811929025 now finds a stance.** The sampler's first candidate that passes both the full check and the trial run is candidate 1 (draw 1, pedestal 0.0829). Before this change no candidate passed. Across all 50 candidates, 12 pass the full check and 11 pass the trial run.
- **Filter behaviour near the post** (transit test): the filter was on and did not stop or brake the arm. It pushed the arm away from other objects (982 of 6474 calls), but the test post is not in the filter's world: the filter never looked at it. The held beaker's wall came 0.6 mm into the post at t = 70.39 s during the place OVER move. The check fails.
- **Test results:** transit 13 of 16 (fails: the post check, and two checks that still assume 40 mm); path_in 5 of 5; the two stance runs both SUCCESS; gripper_force 19 of 34 with the filter on, 34 of 34 with it off (the filter blocks the palm grasp, see below); the mpvi test could not refresh (Gemini returned 503 "high demand"), and the cache-only replay stops on a missing VLM reply for the new scene (zero live calls).

Terms: "filter" = the safety filter (src/safety_filter_plugin.py); "KONG_PUSH" = the filter's push-away response on an arm part near an obstacle; "HOLD" = the filter's stop response; "trial run" = the dry run of a stance (src/trajectory_dryrun.py); "full check" = the sampler's per-candidate check (src/full_check.py); "blend" = the next move starts before the previous one has fully settled, within 20 mm of its target.

## 1. What changed (commits, in order)

| Commit | Item | Content |
|---|---|---|
| 4736998 | 1 | `src/control_loop.py` LOOP_CFG `safety_filter_mode` "on" (M379) |
| f964703 | 2 | M360 DECIDED (stop tolerances, dwell, stall, blend); config comments updated; M360 row amended |
| 6fd9357 | 3 | `src/move_rules.py` (new); `src/mpvi_modules.py` imports `move_class`; `src/trajectory_dryrun.py` `_move` rewritten to the real run's rules; `src/full_check.py` `_solve_pose_point` uses the class bound (M380) |
| 3156ee5 | 4, 5, 6 | `src/task_config.py`: home clearance computed (M381), occlusion 60 % visible (M382), `place_down_tol_m` removed (M383) |
| c7d293e, a89efed, ba2abda, eaae439 | docs | progress entries |

## 2. Config values (after the change)

| Name (src/task_config.py unless noted) | Value | Note |
|---|---|---|
| LOOP_CFG `safety_filter_mode` (src/control_loop.py:177) | "on" | was "off" (M379) |
| PICK_PLACE_CFG `stop_tol_transit_m` | 0.015 m | DECIDED (M360) |
| PICK_PLACE_CFG `stop_tol_pick_m` | 0.005 m | DECIDED (M360) |
| PICK_PLACE_CFG `stop_dwell_s` | 0.5 s | DECIDED (M360) |
| PICK_PLACE_CFG `hand_stall_dwell_s` | 2.0 s | DECIDED (M360) |
| PICK_PLACE_CFG `blend_radius_m` | 0.020 m | confirmed (M360) |
| PICK_PLACE_CFG `hand_stall_speed_m_s` | 0.002 m/s | still PROPOSAL (M358); David did not decide it |
| PICK_PLACE_CFG `tol_m`, `tol_rad`, `settle_*` | 0.003 m, 2 deg, 0.02 rad/s, 0.2 s | unchanged (arrival test) |
| STANCE_REQUIREMENTS `home_min_clearance` | MARGINS["arm_world_m"] + BENCH_STANCE_CFG["path_in_margin_m"] = 0.010 + 0.010 = **0.020 m** | computed (M381); was 0.040 |
| STANCE_REQUIREMENTS `placed_beaker_min_clearance` | 0.040 m | unchanged (not in the decision) |
| STANCE_REQUIREMENTS `occlusion_min_visible` | **0.60** | PROVISIONAL (M382) |
| STANCE_REQUIREMENTS `occlusion_max_hidden` | 1 - 0.60 = **0.40** for beaker and hotplate (computed) | was 0.05 / 0.20 |
| STANCE_REQUIREMENTS `view_min_margin` | 0.10 | unchanged |
| PICK_PLACE_CFG `place_down_tol_m` | removed | no reader (M383) |
| `SAFETY_FILTER_PLUGIN_CFG["mode"]`, `--safety-filter` argparse defaults (demo_video.py, combined_controller.py) | "off" | not changed (M379 note) |

## 3. Stop rules: real run, trial run, full check (after the change)

Shared through `src/move_rules.py` (`move_class`, `arrival_bound`). Classes: transit (pick OVER, UP; place OVER, BACK; the recovery's BACK and HOME) 15 mm; pick (DOWN, IN) 5 mm; place DOWN has no distance rule in the real run (the landing decides).

Order of checks in each move (trial run `_move`, mirrored from `src/mpvi_modules.py`):
1. blend: at the end of the time law, within 20 mm, and the next step is a move: the move is done;
2. arrival: at the end, within 3 mm and 2 deg, and settled;
3. timeout: 3.0 x planned time + 6.0 s;
4. stop acceptance: the hand has been still (pad speed below 2 mm/s) for 0.5 s, at the end, within the class bound and 2 deg;
5. STALL: still for 2.0 s outside the bound: failure.

Placeholder: place DOWN in the trial run and in the full check uses the transit bound (15 mm) because the trial has no load to see the landing. Full check: `_solve_pose_point` accepts a place stop (OVER, DOWN, BACK) within its class bound. The pick's grasp-band IK still uses the 0.5 mm voxel tolerance (`ik_pos_tol`, `src/grasp_rules.make_constraint`): NOT changed (not in David's named range).

## 4. Seed 811929025 (PLAN4): before and after

Gate (before the full check): 54 draws; 4 rejected: finger vs hotplate top plate 1, body_link0 vs bench_top 2, path-in 1. 50 reach the full check. The same in both runs.

| Check (full check unless stated) | Before (R3, 20261202_1621: record sampler_det_run_811929025_20261202_143645_440575.json) | After, all 50 evaluated (record sampler_filter_seed_all_811929025_20261202_170509_683197.json) |
|---|---|---|
| Passed full check | 4 (draws 1, 9, 28, 48) | **12** (draws 1, 2, 4, 7, 9, 10, 12, 17, 20, 21, 28, 48) |
| `home_clearance` (arms at home) | 16 | 13 |
| `ik` (task 1 pick, grasp band) | 10 | 11 |
| `place_angle_window` (task 3 place) | 8 | 7 |
| `occlusion` | 7 | 2 |
| `placed_beaker` | 2 | 2 |
| `body` | 2 | 2 |
| `view` | 1 | 1 |
| Trial run (dry run) run | 4 | 12 |
| Trial run passed | **0** | **11** |
| Trial run failed | 4 (pick OVER 3.1 and 8.8 mm, pick IN 3.6 and 8.2 mm; old rules) | 1 (draw 48: pick IN STALL, stopped 2.0 s at 8.2 mm, bound 5 mm) |

Per candidate (trial run result under the new rules; old result in brackets):
- draw 1: **PASS** (old: pick OVER not reached, 3.14 mm)
- draw 9: **PASS** (old: pick OVER 8.77 mm)
- draw 28: **PASS** (old: pick IN 3.60 mm)
- draw 48: **FAIL** pick IN STALL, 8.2 mm, bound 5 mm (old: pick IN 8.21 mm)

Stance found: **yes**. The official run (driver `scratch/4d5f/filter/filter_seed_run.py`, the pipeline's own generator, which stops at the first candidate that passes both) returns draw 1: pedestal 0.0829, x 1.1017, y 1.0915, heading -2.292 rad. Its record: `data/logs/sampler_records/sampler_filter_seed_run_811929025_20261202_163239_626630.json` (1 draw).

The full-table run uses a scratch shim (`scratch/4d5f/filter/filter_seed_all.py`) that replaces the generator's stop with a drain, so every candidate is checked. The returned stance is still the first pass (draw 1); the record's `chosen` field shows the last pass (draw 28), which is an artefact of the drain, not the answer. No change to `src/`.

Trial run detail for draw 1 (official record): pick OVER blend 3.14 mm (bound 15), pick DOWN blend 1.17 mm (bound 5), pick IN arrival 1.28 mm (bound 5), pick CLOSE, pick UP arrival 0.87 mm (bound 15), place OVER blend 1.42 mm (bound 15), place DOWN arrival 1.70 mm (bound 15, placeholder), place OPEN, place BACK arrival 0.99 mm, place HOME ok. Pass in 19.6 s.

## 5. Visible fractions, every candidate of seed 811929025

Measured with `FullCheck.check(..., only="occlusion")` at each candidate's three heights (q0 plus the configured height offsets), the same scene as the sampler; visible = 1 - hidden share (`src/stance_checks.OcclusionMeter`). Raw: `scratch/4d5f/filter/visible_811929025.json`. Rule: an object is visible when at least 60 % is visible (M382). The table lists the minimum over the three heights, and each height for the beaker.

Summary: the 12 full-check passes all have beaker and hotplate visible at or above 0.60 at every height (lowest: draw 4 at 0.606, draw 20 at 0.643, draw 17 at 0.679). The two occlusion failures are draw 8 (beaker 0.458) and draw 13 (beaker 0.531). Draws with view failures (draw 3) are not affected by the occlusion rule.

| Draw | Pedestal (m) | Beaker visible, 3 heights (min) | Hotplate visible, 3 heights (min) | Beaker visible at each height | Full check (new rules) |
|---|---|---|---|---|---|
| 1 | 0.0829 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | PASS |
| 2 | 0.1263 | 0.869 | 0.998 | 0.909 / 0.869 / 0.915 | PASS |
| 3 | 0.2371 | 0.998 | 0.934 | 1.000 / 1.000 / 0.998 | view |
| 4 | 0.1747 | 0.606 | 0.960 | 0.662 / 0.737 / 0.606 | PASS |
| 5 | 0.0709 | 0.617 | 0.955 | 0.677 / 0.617 / 0.752 | ik |
| 6 | 0.1239 | 0.621 | 0.990 | 0.643 / 0.621 / 0.672 | home_clearance |
| 7 | 0.0808 | 0.928 | 0.938 | 0.950 / 0.928 / 0.980 | PASS |
| 8 | 0.1754 | 0.458 | 0.982 | 0.527 / 0.458 / 0.604 | occlusion |
| 9 | 0.1193 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | PASS |
| 10 | 0.1099 | 0.943 | 1.000 | 0.970 / 0.943 / 0.991 | PASS |
| 11 | 0.0743 | 0.616 | 1.000 | 0.696 / 0.616 / 0.802 | home_clearance |
| 12 | 0.2086 | 0.861 | 0.993 | 0.932 / 0.861 / 0.969 | PASS |
| 13 | 0.1513 | 0.531 | 0.998 | 0.550 / 0.531 / 0.599 | occlusion |
| 14 | 0.1478 | 0.996 | 1.000 | 1.000 / 0.996 / 1.000 | place_angle_window |
| 15 | 0.0672 | 0.577 | 1.000 | 0.635 / 0.577 / 0.736 | home_clearance |
| 16 | 0.0599 | 0.937 | 0.983 | 0.944 / 0.937 / 0.960 | home_clearance |
| 17 | 0.2196 | 0.679 | 0.996 | 0.743 / 0.679 / 0.838 | PASS |
| 18 | 0.1030 | 0.588 | 0.992 | 0.588 / 0.598 / 0.606 | home_clearance |
| 19 | 0.0646 | 0.964 | 0.911 | 0.993 / 0.964 / 0.998 | home_clearance |
| 20 | 0.1999 | 0.643 | 0.942 | 0.730 / 0.643 / 0.808 | PASS |
| 21 | 0.0798 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | PASS |
| 22 | 0.0900 | 1.000 | 0.921 | 1.000 / 1.000 / 1.000 | home_clearance |
| 23 | 0.0817 | 0.990 | 0.827 | 0.997 / 0.990 / 0.997 | home_clearance |
| 24 | 0.0990 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | place_angle_window |
| 25 | 0.1374 | 1.000 | 0.476 | 1.000 / 1.000 / 1.000 | placed_beaker |
| 26 | 0.1990 | 0.553 | 0.936 | 0.630 / 0.703 / 0.553 | ik |
| 27 | 0.2328 | 0.805 | 1.000 | 0.890 / 0.805 / 0.971 | ik |
| 28 | 0.1241 | 1.000 | 0.994 | 1.000 / 1.000 / 1.000 | PASS |
| 29 | 0.1585 | 0.997 | 1.000 | 1.000 / 0.997 / 1.000 | ik |
| 30 | 0.1250 | 1.000 | 0.943 | 1.000 / 1.000 / 1.000 | ik |
| 31 | 0.1503 | 0.316 | 0.960 | 0.360 / 0.316 / 0.381 | placed_beaker |
| 32 | 0.0575 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | home_clearance |
| 33 | 0.2032 | 0.987 | 1.000 | 0.988 / 0.987 / 0.989 | place_angle_window |
| 34 | 0.1300 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | place_angle_window |
| 35 | 0.1781 | 0.870 | 0.960 | 0.905 / 0.870 / 0.951 | ik |
| 36 | 0.1287 | 0.963 | 0.964 | 0.967 / 0.973 / 0.963 | home_clearance |
| 37 | 0.1655 | 0.998 | 0.904 | 1.000 / 0.998 / 1.000 | ik |
| 38 | 0.0559 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | ik |
| 39 | 0.0713 | 1.000 | 0.923 | 1.000 / 1.000 / 1.000 | home_clearance |
| 40 | 0.1483 | 1.000 | 0.902 | 1.000 / 1.000 / 1.000 | ik |
| 41 | 0.0942 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | ik |
| 42 | 0.1323 | 1.000 | 0.993 | 1.000 / 1.000 / 1.000 | body |
| 43 | 0.1793 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | ik |
| 44 | 0.1356 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | place_angle_window |
| 45 | 0.1772 | 0.767 | 0.994 | 0.877 / 0.767 / 0.968 | place_angle_window |
| 46 | 0.0733 | 1.000 | 0.934 | 1.000 / 1.000 / 1.000 | home_clearance |
| 47 | 0.0970 | 0.553 | 0.904 | 0.571 / 0.553 / 0.627 | home_clearance |
| 48 | 0.1020 | 1.000 | 0.935 | 1.000 / 1.000 / 1.000 | PASS |
| 49 | 0.2121 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | body |
| 50 | 0.1194 | 1.000 | 1.000 | 1.000 / 1.000 / 1.000 | place_angle_window |

## 6. Filter on: what it did (transit test, stance runs, gripper test)

Filter counts per run (the recordings under `data/safety_filter/plugin_runs/`): 

| Run | Calls | PASS | KONG_PUSH (push-away) | HOLD (stop) | Worst pairs (ticks) |
|---|---|---|---|---|---|
| transit test, 17:09 (run_20261202_170943) | 6474 | 5492 | 982 | 0 | bench_top\|left_link6 390, left_link5_1\|right_finger_right 257, hotplate\|left_held 180 |
| forced stance (run_20261202_171515) | 6198 | 5364 | 834 | 0 | bench_top\|left_link6 468, hotplate\|left_held 221 |
| default stance (run_20261202_172036) | 5438 | 4941 | 497 | 0 | hotplate\|left_held 246, bench_top\|left_link6 164 |
| gripper test, episode 1 (run_20261202_174653) | 2446 | 2107 | 309 | 30 | bench_top\|left_palm_2 278, beaker\|left_palm_2 62 |

Transit test, the post (`data/logs/transit_episode_20261202_171351.log`, test output `data/logs/t4d5f_c_transit_20261202_1706.log`):
- The post (`carry_post`, cylinder 3 cm radius, 24 cm high, 6 cm off the carry line) is in the episode's model only. The filter's looked-at pairs (732 in the recording, `run_20261202_170943.looks.json`) contain no `carry_post`. The post is not among the filter's world objects. From the code: `src/world_model.SimGroundTruthSource` reads the beaker, the hotplate and the bench, and the plugin takes its objects from `view.objects()` (`src/safety_filter_plugin.py` inputs_fn); the recording's looked-at pairs name the beaker, the hotplate, the bench and fixture geoms such as `faucet_post`, never the test post. So the filter could not see the post.
- Timeline: pick OVER 49.83 s; DOWN 54.11 s; IN 57.77 s, stopped 3.8 mm short, accepted (bound 5 mm); CLOSE 61.64 s; UP 62.65 s, stopped 3.7 mm short, accepted (bound 15 mm); place OVER starts 68.43 s (3.4 s planned); **filter's first push 70.27 s** (forearm and hand; KONG_PUSH); **closest approach 70.39 s: -0.60 mm (penetration), geom `task_beaker_wall_34` of body `task_beaker` (the held beaker's wall), orchestrator segments 1 to 3 done, 4 running**; carry-slice warning 70.70 s (forearm 172 mm outside the slice, margin 120 mm, logged only); place DOWN starts 71.86 s; landed 73.41 s (blocked cue); open 73.42 s; LIFT 74.43 s; BACK 76.81 s; HOME move 78.17 s; HOME joints 82.93 s; SUCCESS.
- Verdict: **the filter was on, it did not brake or stop the arm (no HOLD), it pushed the left arm for other pairs from 70.27 s, and the held beaker still reached the post (-0.6 mm). The post was not in its world.**

Stance runs (filter on; drop computed from the trace as in the 2203 report: landing to the lowest point after the open):
- Forced stance (`--force-stance 0.9738 1.0785 -2.3152 0.0775`, full-check seed 1): SUCCESS. Weight 0.2228 kg (zero -0.12 N, mean load 2.07 N), error +11.4 % against 0.200 kg. Pause 0.75 s. Landing 72.50 s (blocked cue). Release drop **1.10 mm** (landing z 1.0289, lowest 1.0278 at 72.84 s). Max tilt after open 1.43 deg. Stalls: none. Warnings: carry slice 172 mm (logged only).
- Default layout (sampler clock seed, as in the 2203 report): SUCCESS. Stance (1.0119, 1.0910), pedestal 0.1887, yaw -2.131 (a different stance from the 2203 run). Weight 0.2329 kg (zero -0.11 N, mean load 2.18 N), error +16.5 %. Pause 0.78 s. Landing 67.51 s (blocked cue). Release drop **0.40 mm**. Max tilt 0.5 deg. Stalls: none.
- Compared with the 2203 report (filter off): forced 0.2256 kg, drop 1.60 mm; default 0.2348 kg, drop 2.50 mm (a different stance). The filter and the stance changed together, so the effect of the filter alone is not isolated.

Gripper test (`experiments/gripper_force_test.py`, welded beaker closings):
- Filter on (the default now): **19 PASS, 15 FAIL, exit 1** (log `data/logs/t4d5f_e_gripper_20261202_1706.log`). Every failure is in the welded-beaker and free-beaker closings: "both fingers touch the beaker" fails, and the force checks follow from it (mean contact force 0 N).
- Filter off (`scratch/4d5f/filter/gripper_filter_off.py`: the test file unchanged, `LOOP_CFG["safety_filter_mode"]` set to "off" before it runs): **34 PASS, 0 FAIL, exit 0** (log `data/logs/t4d5f_e_gripper_filteroff2_20261202_1756.log`).
- Cause: the filter's recording (run_20261202_174653) shows HOLD for 30 ticks (50.28 s to 52.53 s) and push-away on `left_palm_2` against `beaker` (62 ticks) and `bench_top` (278 ticks). The palm is pushed away from the beaker and the bench top, so the fingers never reach the beaker. The filter has no exemption for palm contact in the grasp. Changing that is a design decision for David (not built).

## 7. Path-in and mpvi

- `experiments/path_in_test.py`: **5 of 5 PASS, exit 0** (log `data/logs/t4d5f_e_pathin_20261202_1706.log`).
- `experiments/mpvi_text_test.py`, pinned seed 811929025: this seed now finds a stance (candidate 1, the same stance as the official run), so the test gets past the sampler.
  - Refresh (`--mode cache_or_live`, log `data/logs/t4d5f_b_refresh_20261202_1706.log`): **BLOCKED by Gemini**. The planner reply came from the cache (key d4d9caeda5a5). The VLM check of segment 2 (`gripper_closed`, t 63.70 s) went to the live API: 503 UNAVAILABLE ("high demand"), three 60 s retries, then failure. 1 live call attempted, 1 failed. Outcome PLAN_FAILED. Checks 7 PASS, 6 FAIL, exit 1. Per the rule, no further live calls.
  - My replay step was run with the test's code default, which is `cache_or_live` (the docstring says the default is `cache_only`; this is a mismatch in the test, not fixed). It made the same live call again (503), so it is not a replay (log `data/logs/t4d5f_b_replay_20261202_1706.log`, 7 PASS 6 FAIL). This was my mistake: I should have passed `--mode cache_only`.
  - Cache-only replay (`--mode cache_only`, log `data/logs/t4d5f_b_replay_cacheonly_20261202_1756.log`): **0 live calls**. The planner reply is found; the VLM reply for the new scene's image (key edc7739e81af, image 4426cdcabf02) is not stored, so the replay stops with `LLMCacheMiss` at segment 2. Checks 6 PASS, 6 FAIL, exit 1. The line "no live call: every reply was stored" printed by the test is wrong in this case (a reply was missing); the "stored replies match the current scene" check passes because it only looks at the planner reply.
  - So the replay does not yet confirm the run. It needs the VLM reply for this scene stored, which needs live Gemini calls once the API is available again.

## 8. Transit test, check counts

`experiments/transit_clearance_test.py` with the filter on: **13 PASS, 3 FAIL, exit 1** (log `data/logs/t4d5f_c_transit_20261202_1706.log`; earlier with the filter off: 15 of 16).
- FAIL, post check: SUCCESS, closest -0.60 mm (margin 10 mm), no stall (see section 6).
- FAIL, section 4 "a pedestal height where the arms alone are clear but the held beaker is not is caught": no such height now (the threshold moved from 40 mm to 20 mm, so the held beaker no longer binds at this stance). The check is not changed.
- FAIL, section 4 "the 40 mm threshold is the home clearance's": the check still asserts 0.04 literally, so it fails after M381. Not changed (David's call what the check should assert).

## 9. Counts for every test asked

| Test | Result | Exit | Log |
|---|---|---|---|
| a. Sampler seed 811929025, PLAN4 (official) | stance found: draw 1 | 0 | data/logs/t4d5f_sampler_811929025_20261202_1631.log |
| a. Sampler, all 50 evaluated (diagnostic) | 12 full PASS, 11 trial PASS | 0 | data/logs/t4d5f_sampler_all_811929025_20261202_1633.log |
| b. mpvi_text_test (pinned seed) | refresh BLOCKED by Gemini 503 (7 PASS, 6 FAIL); cache-only replay 6 PASS, 6 FAIL (VLM reply missing, 0 live calls) | 1, 1 | t4d5f_b_*_20261202_1706 / 1756 |
| c. transit_clearance_test, filter on | 13 of 16 | 1 | data/logs/t4d5f_c_transit_20261202_1706.log |
| d. forced stance (filter on) | SUCCESS, 0.2228 kg, drop 1.10 mm, no stall | 0 | data/logs/t4d5f_d_forced_20261202_1706.log |
| d. default stance (filter on) | SUCCESS, 0.2329 kg, drop 0.40 mm, no stall | 0 | data/logs/t4d5f_d_default_20261202_1706.log |
| e. path_in_test | 5 of 5 | 0 | data/logs/t4d5f_e_pathin_20261202_1706.log |
| e. gripper_force_test, filter on | 19 PASS, 15 FAIL of 34 | 1 | data/logs/t4d5f_e_gripper_20261202_1706.log |
| e. gripper_force_test, filter off (scratch wrapper) | 34 of 34 | 0 | data/logs/t4d5f_e_gripper_filteroff2_20261202_1756.log |

## 10. Not built, not done

- Full suite: not run (by instruction). Baselines: not re-checked (the filter default changes pipeline output; it is decided, but byte-identical baselines are no longer expected).
- Gemini: the mpvi refresh is blocked (503). The replay stays incomplete until the VLM reply is stored.
- Pick grasp-band IK (`ik_pos_tol` 0.5 mm, `src/grasp_rules.make_constraint`) still uses the voxel tolerance, not the stop classes (11 `ik` failures remain in the full table).
- Trial run: the place sequence lacks the post-release LIFT and the Cartesian HOME move (joint HOME only). At a blend the next move starts at rest (the real run carries the pad's speed). Place DOWN uses the transit bound until the landing can be evaluated.
- `placed_beaker_min_clearance` stays 0.040 m (not in the decision).
- `hand_stall_speed_m_s` (2 mm/s) stays PROPOSAL (M358).
- The filter does not know the post (the world list is the beaker, the hotplate, the bench and the named fixtures). Whether obstacles added by a test or a scene should join the filter's world is a design question.
- The palm-contact conflict (gripper_force_test, 15 failures with the filter on).
- Test fixes not made: transit section 4 (two checks, above); mpvi test default-mode docstring vs code; the "no live call: every reply was stored" message in cache-only failures; the "stored replies match" check only looks at the planner reply.
- The filter's own default `SAFETY_FILTER_PLUGIN_CFG["mode"]` and the two argparse defaults remain "off" (M379 note).
- Nothing pushed.

## 11. Decisions needed from David

1. Palm contact under the filter: exempt palm-to-beaker and palm-to-bench contact in a grasp, or keep the filter strict and accept the gripper_force failures (15 of 34)?
2. Should the post (or any scene obstacle a test adds) be part of the filter's world? Without it, the transit check cannot pass with the post in the carry path.
3. The place DOWN bound in the trial run and the full check: the transit 15 mm placeholder, until a landing can be evaluated.
4. Grasp-band IK: move the pick's IK acceptance to the stop classes too (currently 0.5 mm)?
5. Home clearance 20 mm: confirm (its two parts are 10 mm and 10 mm). `placed_beaker_min_clearance` (40 mm): keep or change?
6. Occlusion 60 % visible (PROVISIONAL): revisit after the data.
7. Transit section 4 checks: what should they assert under 20 mm?
8. `hand_stall_speed_m_s` (2 mm/s) confirm or change.
9. Gemini: when to retry the refresh (live calls need the API to be available).
