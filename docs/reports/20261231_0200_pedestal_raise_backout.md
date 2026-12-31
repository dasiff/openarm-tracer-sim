# Back-out of a failed place lowering: full margin, pedestal raise, lag-aware route check (trial)

Written for: David (decision-maker on the safety and recovery rules). Times are EST (Eastern, VM clock minus 5 h). Branch `backout-lift` (not merged, not pushed). Rows M1103 (decision) and M1104 (results) in `docs/mpvi_decisions.md`.

## What David asked

After a failed or timed-out place lowering with the beaker held and not touching:

1. keep the full margin (10 mm + 3 standard deviations of the object's position estimate) for every object, the hotplate included;
2. if the home pose is too low for that, first raise the torso (pedestal) straight up by the computed amount, check the whole route at that height, then go home;
3. the check must use the path the arm will really take, lag included, not straight lines between poses;
4. if no height within the pedestal's range passes: lift where it is, hold and report;
5. no new numbers; test lightly with the forced failure on seed 2: does the beaker reach home without touching anything, the smallest true clearance on the way, the time taken.

## What was built

| Piece | Where | What |
|---|---|---|
| Full margin for every object | `src/backout_clearance.py` (`margin_of` and the functions that call it) | `surface_margin_m=None` means every object, the allowed-contact hotplate too, gets `0.010 m + 3 x sd`. A number keeps the old behaviour. |
| Home shortfall | `plan_backout` | no longer stops at the first object whose home height is too low: it returns the largest shortfall `home_shortfall_m` and the lift the other checks need. |
| Lag-aware route check | `lagged_route_clearance` | for each segment, every joint-space chord between two of its 21 IK solutions is sampled at 21 points; the pad position at each point comes from forward kinematics. Smallest beaker clearance over all chords. |
| IK joints | `MinkArm.path_reach_errors(..., return_joints=True)` | the dry run also returns the arm's joints at each pose. |
| Pedestal search | `plan_backout_route` in `src/mpvi_modules.py` | raise by the home shortfall, then re-check straight route, arm reach and all chords at that height; a chord that is too close raises the pedestal by its shortfall; repeat until it passes or the raise would pass the top of the range. |
| RAISE step | `step_inner`, kind `pedestal` | plain pedestal command at the lift's own jog speed (0.10 m/s), ends when the pedestal is within 6 mm of the command and still. Command = planned raise + 6 mm (existing `pedestal_tol`). |
| Fallback | `lift_in_place_steps`, kind `hold_report` | no height passes: straight up where the hand is (if the arm can reach that), then HOLD reports the failure and the routine gives up; the hand keeps holding. |

Only two constants were added: `NUMERIC_TOLERANCE_M = 1e-9` (rounding allowance on heights, already used as `1e-9` before) and `BACKOUT_SEARCH_MAX_ITERATIONS = 50` (loop guard, PROVISIONAL, not a physical value). Every other value is an existing config number (`arc_points` 20, `pedestal_speed`, `pedestal_tol`, settle values, `held_world_margin_m`, `MARGIN_SD_FACTOR`, the pedestal range).

## Results (forced failed lowering, seed 2, tag m23)

Same forcing as m20 and m21 (`OBS_NO_FOREARM=1`, a throwaway observer switch outside the repo). The overall run is a FAILURE by construction (the lowering is forced to fail every time).

**First recovery (stall declared at 88.55 s, hand 51.6 mm above its waypoint):**

| Step | Time (s) | Note |
|---|---|---|
| RAISE | 88.55 to 90.00 | plan: raise 84.3 mm (command 0.1915 m); measured 0.1910 m, 89.7 mm above the 0.1013 m before |
| UP | none | no arm lift needed |
| BACK | 90.00 to 92.39 | 50 mm retreat, 2.4 s planned |
| HOME move | 92.39 to 103.17 | 4.3 s planned; 10.8 s real (the filter's creep, unchanged) |
| HOME joints | 103.17 to about 104.2 | next step started 104.47 s |

Time from the recovery start to the start of the HOME joints step: 14.6 s (m21 with the old rule: 13.7 s), 0.9 s longer.

**Did the beaker reach home without touching anything?** Yes. The observer's contact list for the whole run holds only the beaker on the bench before the pick (1.4 to 71.9 s, at most 2.68 N). The hotplate moved 2e-11 m over the whole run.

**Smallest true clearance (simulator distances):**

| Phase | Held beaker to hotplate (mm) | Other minimum |
|---|---|---|
| before the raise (end state of the failed lowering) | 46.3 | finger 76.7, hand 77.3 |
| RAISE | rises from 46.3 to 138 | |
| BACK | 126.4 | finger 158.1 |
| HOME move | **74.0** at 101.21 s (near the end) | beaker to bench 141.7; every robot part at least 131.6 |
| HOME joints | 102.2 | |

From the filter's own record of the beaker's axis (script `docs/reports/20261231_raise_data/true_clearance.py`): the lowest point of the beaker's rim is at least 80.1 mm above the true plate top (1.0278 m), at 101.2 s while over the plate. Against the believed plate (top 1.028 m, margin 74.5 mm) the beaker bottom is at least +5.4 mm above top plus margin whenever the rim is within reach of it. The search plans to exactly 0.0 mm of slack beyond the margin (it raises by the shortfall), so the real path stayed inside the worst case it planned for.

The simulator's own closest-surface distance (74.0 mm) is 6 mm smaller than the vertical figure (80.1 mm) computed from the beaker's axis end and the world model's plate top. I did not resolve this: the distance covers all geometry of both bodies (glass wall and rim, plate edge or fittings), the vertical figure covers only the axis end and the plate top. The 74.0 mm figure is the one to rely on.

The beaker is over the plate from the failure until 102.2 s: the 50 mm retreat does not clear a 180 mm plate, so the pedestal raise is what carries it over. At home the rim is 40 mm beyond the plate's true edge.

**Second recovery (not asked, but it happened):** after the first recovery the routine re-attempted the place with the pedestal still raised. The 48 s step limit ran out at 123.82 s and the look routine sent the arm to its safe pose with the beaker held. The route check found no route: the IK dry run at the raised pedestal leaves 4.0 mm of position error (tolerance 3 mm) on some pose. The fallback ran as designed: UP at 124.15 s (lift where it is), HOLD at 126.45 s, the routine gave up with the report. The beaker was left held in the air.

## Tests

| Test | Result |
|---|---|
| `backout_clearance_test` (new checks T1 to T6) | exit 0, 39 of 39 checks pass |
| `orchestrator_retry_test`, `mpvi_monitor_test`, `forced_failed_pick_rule_test`, `plan_failed_pick_test`, `pedestal_lift_test` | exit 0 |
| `mpvi_pipeline_test` | NOT COMPLETED: first try killed at the 5 GB cap (exit 143); the rerun at 6 GB ran 31 minutes and I stopped it (this is one of the suite's 8 GB tests, `BIG6` in `run_tests.sh`; it needs the 8 GB cap alone, which CLAUDE.md allows only if absolutely necessary). It is a successful pipeline run that never reaches the back-out code; the nightly suite runs it. |
| Seed 2 forced failure (m23) | results above |

No full suite. No test was deleted or rewritten; `backout_clearance_test.py` only gained checks and one import name.

## Taste and design decisions I made (options I considered)

1. **How "full margin for every object" is expressed.** Done as `surface_margin_m=None` in the geometry functions. Other options: set `HELD_SURFACE_MARGIN_M` to the full value (but that value is the filter's own, used elsewhere); a new config switch.
2. **Pedestal range.** I used the joint range, 0 to 0.418 m (`PEDESTAL_SPECS`), less the 6 mm tolerance. Other option: the stance search range 0.05 to 0.25 m (row M170).
3. **Lag model.** The worst case: any chord between two poses of one segment. Options: a measured lag bound (needs a number); a rollout of the arm under the filter on a scratch copy (a larger build); gating the reference so the command cannot run ahead (changes the motion).
4. **Which segments get the chord check.** The retreat and the way home; not the lift (its start is inside the margin by definition, the lift is a straight vertical line).
5. **Planned slack.** The raise is exactly the shortfall (plus 1e-9 m), so the planned clearance is 0.0 mm beyond the margin. Option: add a slack (a new number).
6. **Pedestal command.** Planned raise plus the existing 6 mm tolerance, so the pedestal never stops short. The measured raise was 5.4 mm above the plan. Option: re-plan from the real pedestal height after the raise (the route would then be exact, at the cost of a second plan step).
7. **Reach failure.** It ends the search, with no other height tried. Options: try heights up to the top of the range in steps (a new step size), or try lowering back.
8. **Lift where it is.** Straight up to the height the route needs at the current pedestal, when the arm can reach it. Options: hold without lifting; lift to a fixed height (a number).
9. **The pedestal stays raised** after the recovery. Option: lower it back after home (the place retry then starts at the old height; the first place retry here ran with the raised torso).
10. **HOLD** is a step kind that calls the routine's failure handler with no retry. Option: fail immediately and skip the lift.
11. **Loop guard 50** (PROVISIONAL, see above).

## Not built

- A rollout of the arm under the safety filter (the exact lag) instead of the worst-case chords.
- Lowering the pedestal back after the recovery; trying other pedestal heights after a reach failure.
- The blend radius (20 mm corner cutting between BACK and HOME) is not modelled in the chord check.
- The beaker is assumed upright and the clearance is taken at the pad's xy with the swept disc, as in M1098.

## Needs a decision

- The tolerance question on the second recovery: should a reach failure at a raised height end the search (as built), or should other heights be tried, and in what step?
- Whether the pedestal should be lowered back to its old height after the recovery, and when.
- Whether the worst-case chord bound is acceptable as "the path the arm will really take", or a measured bound (a new number) or a rollout is wanted.
- Whether the 74 mm figure should be reconciled with the 80 mm vertical figure (6 mm unexplained, above).

## Noticed, not changed

- The HOME move still creeps (10.8 s against 4.3 s planned): shoulder link against the head bracket plate inside its 30 mm margin plus the far-ahead command, as in the study report `20261230_1625`. Raising the pedestal does not change that pair.
- The statement in row M1100 and the older design-plan status that HOME is blocked by the wrist-torso pair is superseded by the study report; those texts were not edited.
- The seed run's log file is written only when the run ends (the output is block-buffered under the launcher).
